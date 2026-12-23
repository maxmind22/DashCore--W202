#include "regulator.h"
#include "globals.h"
#include <Adafruit_ADS1X15.h>
#include <Wire.h>
#include <esp_task_wdt.h>

void recoverI2CBus(int sdaPin, int sclPin) {
  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT);
  digitalWrite(sclPin, HIGH);
  delay(1);

  // Toggle SCL if SDA is held low by a stuck slave device
  if (digitalRead(sdaPin) == LOW) {
    for (int i = 0; i < 9; i++) {
      digitalWrite(sclPin, LOW);
      delayMicroseconds(5);
      digitalWrite(sclPin, HIGH);
      delayMicroseconds(5);
      if (digitalRead(sdaPin) == HIGH) {
        break; // Device released the bus
      }
    }
  }

  // Generate standard I2C STOP condition so all slaves reset state machine
  digitalWrite(sclPin, LOW);
  delayMicroseconds(5);
  pinMode(sdaPin, OUTPUT);
  digitalWrite(sdaPin, LOW);
  delayMicroseconds(5);
  digitalWrite(sclPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(sdaPin, HIGH);
  delayMicroseconds(5);
  pinMode(sdaPin, INPUT);
}

static volatile bool regulatorTaskExiting = false;

void stopRegulatorTask() {
  if (regulatorTaskHandle != NULL) {
    regulatorTaskRunning = false;
    for (int timeout = 0; timeout < 300; timeout++) {
      esp_task_wdt_reset();
      taskYIELD();
      vTaskDelay(pdMS_TO_TICKS(5));
      if (regulatorTaskHandle == NULL)
        break;
    }
    portENTER_CRITICAL(&dataMux);
    TaskHandle_t h = regulatorTaskHandle;
    bool exiting = regulatorTaskExiting;
    regulatorTaskHandle = NULL;
    portEXIT_CRITICAL(&dataMux);
    if (h != NULL && !exiting) {
      esp_task_wdt_delete(h);
      vTaskDelete(h);
    }
  }
  // Guarantee safe hardware state upon task stop
  ledcWrite(0, 0);
  digitalWrite(field_relay_pin, LOW);
}

static bool adsWriteRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(ADS1X15_ADDRESS);
  Wire.write(reg);
  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)(value & 0xFF));
  return (Wire.endTransmission(true) == 0);
}

static bool adsReadRegister(uint8_t reg, uint16_t &out_val) {
  Wire.beginTransmission(ADS1X15_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) {
    return false;
  }
  if (Wire.requestFrom((uint8_t)ADS1X15_ADDRESS, (uint8_t)2, (uint8_t)true) != 2) {
    return false;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  out_val = ((uint16_t)hi << 8) | (uint16_t)lo;
  return true;
}

static bool readADC_Timeout(uint8_t channel, uint16_t dataRate, int16_t &out_raw,
                            uint32_t timeout_ms = 25, uint8_t *out_err = nullptr,
                            bool busyWait = false) {
  if (out_err) *out_err = ADC_ERR_NONE;
  if (channel > 3) {
    if (out_err) *out_err = ADC_ERR_I2C_WR;
    return false;
  }
  uint16_t config = ADS1X15_REG_CONFIG_OS_SINGLE |
                    MUX_BY_CHANNEL[channel] |
                    GAIN_ONE |
                    ADS1X15_REG_CONFIG_MODE_SINGLE |
                    dataRate |
                    ADS1X15_REG_CONFIG_CQUE_NONE;

  bool written = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (adsWriteRegister(ADS1X15_REG_POINTER_CONFIG, config)) {
      written = true;
      break;
    }
    delayMicroseconds(100);
  }
  if (!written) {
    if (out_err) *out_err = ADC_ERR_I2C_WR;
    return false;
  }

  // Wait for conversion to finish before polling I2C: keeps bus quiet during delta-sigma
  // integration and guarantees OS bit has cleared (1 -> 0) and completed the new MUX channel.
  uint32_t start = millis();
  if (dataRate == RATE_ADS1115_860SPS) {
    if (busyWait) {
      delayMicroseconds(1300); // > 1.16ms conversion + 25us wake-up (high-rate crank capture)
    } else {
      vTaskDelay(pdMS_TO_TICKS(2)); // Yield Core 0 cleanly while 1.16ms 860 SPS conversion completes
    }
  } else {
    vTaskDelay(pdMS_TO_TICKS(5)); // > 4.0ms conversion at 250 SPS
  }

  const uint16_t expected_cfg = config & ~ADS1X15_REG_CONFIG_OS_MASK;
  for (;;) {
    uint16_t cfg = 0;
    if (adsReadRegister(ADS1X15_REG_POINTER_CONFIG, cfg)) {
      // Verify MUX/PGA/MODE/DR match the requested conversion (prevents cross-channel reads)
      if ((cfg & ~ADS1X15_REG_CONFIG_OS_MASK) != expected_cfg) {
        if (out_err) *out_err = ADC_ERR_CFG_MUX;
        return false;
      }
      if ((cfg & ADS1X15_REG_CONFIG_OS_MASK) != 0) {
        break;
      }
    }
    if (millis() - start >= timeout_ms) {
      if (out_err) *out_err = ADC_ERR_TIMEOUT;
      return false;
    }
    vTaskDelay(1);
  }

  uint16_t raw_u16 = 0;
  bool read_ok = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (adsReadRegister(ADS1X15_REG_POINTER_CONVERT, raw_u16)) {
      read_ok = true;
      break;
    }
    delayMicroseconds(100);
  }
  if (!read_ok) {
    if (out_err) *out_err = ADC_ERR_I2C_RD;
    return false;
  }
  out_raw = (int16_t)raw_u16;
  return true;
}

static inline float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void regulatorTask(void *pvParameters) {
  esp_task_wdt_add(NULL);
  regulatorTaskExiting = false;
  int consecutive_failures = 0;
  unsigned long sensor_fail_start_ms = 0;
  unsigned long last_i2c_recovery_ms = 0;
  unsigned long ov_start_ms = 0;
  unsigned long ov_hard_start_ms = 0;
  unsigned long oc_start_ms = 0;
  uint8_t ov_samples = 0;
  uint8_t ov_hard_samples = 0;
  uint8_t oc_samples = 0;
  uint8_t last_adc_v_err = ADC_ERR_NONE;
  uint8_t last_adc_c_err = ADC_ERR_NONE;
  uint8_t latched_trip_cause = CHARGE_DIAG_NONE;
  uint8_t latched_trip_v_err = ADC_ERR_NONE;
  uint8_t latched_trip_c_err = ADC_ERR_NONE;
  uint8_t latched_trip_fails = 0;
  float latched_trip_v = 0.0f;
  float latched_trip_c = 0.0f;
  uint16_t latched_trip_pwm = 0;
  uint8_t prev_diag_cause = CHARGE_DIAG_NONE;
  uint32_t charge_diag_seq = 0;
  uint16_t trip_count = 0;
  uint16_t i2c_recovery_count = 0;

  const float voltage_alpha = VOLTAGE_EMA_ALPHA;
  const float current_sensor_offset_mv = CURRENT_SENSOR_OFFSET_MV;
  const float current_sensor_mV_per_A = CURRENT_SENSOR_MV_PER_A;
  const float current_alpha = CURRENT_EMA_ALPHA;

  // Baseline Inner Current PI Gains (Tuned for physical plant: ~20 PWM counts per Amp)
  const float base_Kp_i = PID_KP_CURRENT;
  const float base_Ki_i = PID_KI_CURRENT;

  // Controller State Variables
  static float cv_i_integral = 0.0f;
  static float integral_i = 0.0f;
  static float active_pwm = 0.0f;
  static unsigned long last_regulator_time = 0;
  static uint32_t last_fuel_time = 0;
  static unsigned long relay_trip_time = 0;
  static bool relay_trip_active = false;
  float prev_v_med = 0.0f;
  bool prev_v_med_init = false;
  float dv_dt_filt = 0.0f;
  bool soft_recovering = false;

  // Dedicated charging filter states (persist across hard_reset so filters stay warm)
  float v_win[3] = {0.0f, 0.0f, 0.0f};
  uint8_t v_win_idx = 0;
  bool v_med_init = false;
  float c_win[3] = {0.0f, 0.0f, 0.0f};
  uint8_t c_win_idx = 0;
  bool c_med_init = false;
  float v_fast_med = voltage_filtered;
  float v_chg_slow = voltage_filtered;
  float i_ctrl = current_A_filtered;

  unsigned long runningStartTime = 0;
  bool running_timer_active = false;
  const unsigned long CHARGE_DELAY_MS = 2000; // 2 seconds delay before charging starts
  unsigned long last_severe_time = 0;
  bool severe_hold_active = false;
  unsigned long overvoltage_start_time = 0;
  bool overvoltage_latched = false;
  uint32_t undercharging_accum_ms = 0;
  uint32_t charging_ok_ms = 0;
  bool unresponsiveness_fault = false;
  unsigned long battery_low_start_time = 0;
  unsigned long last_diag_time = 0;

  float pre_crank_discharge_a = 0.0f;
  bool pre_crank_i_init = false;
  bool crank_cap_active = false;
  unsigned long cap_relay_on_ms = 0;
  unsigned long cap_engage_ms = 0;
  float cap_base_discharge_a = 0.0f;
  float cap_peak_total_a = 0.0f;
  float cap_peak_starter_a = 0.0f;
  float cap_min_v = 99.0f;
  float cap_steady_v_sum = 0.0f;
  float cap_steady_i_sum = 0.0f;
  uint16_t cap_steady_samples = 0;
  uint16_t cap_engage_latency_ms = 0;
  bool cap_engaged = false;
  bool cap_steady_closed = false;
  bool cap_in_dropout = false;
  bool cap_had_sensor_err = false;
  uint8_t cap_dropout_count = 0;
  uint32_t cap_seq = 0;

  unsigned long fail_event_ms[REGULATOR_FAIL_LOCKOUT_COUNT] = {0};
  uint8_t fail_event_count = 0;
  bool lockout_latched = false;

  auto registerProtectionFailure = [&](unsigned long now_ms) {
    for (int i = REGULATOR_FAIL_LOCKOUT_COUNT - 1; i > 0; --i) {
      fail_event_ms[i] = fail_event_ms[i - 1];
    }
    fail_event_ms[0] = now_ms;
    if (fail_event_count < REGULATOR_FAIL_LOCKOUT_COUNT) {
      fail_event_count++;
    }
  };

  for (;;) {
    if (!regulatorTaskRunning) {
      portENTER_CRITICAL(&dataMux);
      regulatorTaskExiting = true;
      regulatorTaskHandle = NULL;
      portEXIT_CRITICAL(&dataMux);
      esp_task_wdt_delete(NULL);
      ledcWrite(0, 0); // Ensure field coil off before deleting
      vTaskDelete(NULL); // Delete self safely
    }

    // --- 1. ADC Voltage and Current Measurement (Continuous 860 SPS) ---
    portENTER_CRITICAL(&dataMux);
    bool fast_adc = (currentState == STATE_CRANKING || starterRelayActive);
    portEXIT_CRITICAL(&dataMux);

    int16_t voltage_raw = 0;
    int16_t current_raw_t = 0;
    uint8_t v_err = ADC_ERR_NONE;
    uint8_t c_err = ADC_ERR_NONE;
    bool adc_fail_edge = false;
    bool v_ok = readADC_Timeout(0, RATE_ADS1115_860SPS, voltage_raw, 25, &v_err, fast_adc);
    bool c_ok = regulatorTaskRunning
                    ? readADC_Timeout(1, RATE_ADS1115_860SPS, current_raw_t, 25, &c_err, fast_adc)
                    : false;

    esp_task_wdt_reset(); // Reset WDT after potentially blocking I2C reads

    float new_v = voltage_filtered;
    float new_c = current_A_filtered;
    float raw_v = new_v;
    float raw_c = new_c;
    bool raw_sample_valid = false;

    if (v_ok && c_ok && voltage_raw > 0 && current_raw_t > 0) {
      consecutive_failures = 0;
      sensor_fail_start_ms = 0;
      last_i2c_recovery_ms = 0;
      last_adc_v_err = ADC_ERR_NONE;
      last_adc_c_err = ADC_ERR_NONE;
      // GAIN_ONE is 0.125mV per bit (0.000125V)
      // Voltage divider multiplier: 0.000125f * 4.337667187f = 0.0005422084f
      float voltage = voltage_raw * 0.0005422084f;
      new_v = voltage_alpha * voltage + (1.0f - voltage_alpha) * voltage_filtered;

      // Current conversion: 0.125mV per bit
      float current_mv = current_raw_t * 0.125f;
      float current_raw =
          (current_mv - current_sensor_offset_mv) / current_sensor_mV_per_A;
      new_c = current_alpha * current_raw +
              (1.0f - current_alpha) * current_A_filtered;
      raw_v = voltage;
      raw_c = current_raw;
      raw_sample_valid = true;
    } else {
      last_adc_v_err = !v_ok ? v_err : ((voltage_raw <= 0) ? ADC_ERR_NONPOS : ADC_ERR_NONE);
      last_adc_c_err = !c_ok ? c_err : ((current_raw_t <= 0) ? ADC_ERR_NONPOS : ADC_ERR_NONE);
      if (sensor_fail_start_ms == 0) {
        unsigned long fail_now = millis();
        sensor_fail_start_ms = (fail_now != 0) ? fail_now : 1;
      }
      consecutive_failures++;
      if (consecutive_failures == 1) {
        adc_fail_edge = true;
      }
      unsigned long rec_now = millis();
      bool time_for_recovery = (sensor_fail_start_ms != 0) &&
                               ((uint32_t)(rec_now - sensor_fail_start_ms) >= 1500UL) &&
                               (last_i2c_recovery_ms == 0 || (uint32_t)(rec_now - last_i2c_recovery_ms) >= 1500UL);
      if (consecutive_failures > 50 || time_for_recovery) {
        if (i2c_recovery_count < 65535U) {
          i2c_recovery_count++;
        }
        // I2C Bus Recovery
        Wire.end();
        vTaskDelay(pdMS_TO_TICKS(10)); // Yield CPU properly instead of blocking delay()
        recoverI2CBus(PIN_I2C_SDA, PIN_I2C_SCL); // Toggle SCL to release any stuck I2C slave
        Wire.begin();
        Wire.setClock(100000);
        Wire.setTimeOut(20); // Ensure I2C transaction timeout is set in recovery
        last_i2c_recovery_ms = millis();
        consecutive_failures = REGULATOR_SENSOR_ERROR_SAMPLES + 1; // Keep sensor_error asserted until a valid read succeeds
      }
    }

    unsigned long prot_now = millis();
    unsigned long prot_stamp = (prot_now != 0) ? prot_now : 1;
    if (adc_fail_edge) {
      registerProtectionFailure(prot_stamp);
    }
    bool sensor_error = (sensor_fail_start_ms != 0) &&
                        (((consecutive_failures >= 2) &&
                          ((uint32_t)(prot_now - sensor_fail_start_ms) >= REGULATOR_SENSOR_ERROR_MS)) ||
                         (consecutive_failures > REGULATOR_SENSOR_ERROR_SAMPLES));

    // --- 2. Emergency Protection & Relay Anti-Chatter Hysteresis (Time-Based) ---
    if (raw_sample_valid) {
      if (new_v >= REGULATOR_V_EMERGENCY) {
        if (ov_start_ms == 0) {
          ov_start_ms = prot_stamp;
        }
        if (ov_samples < 255) {
          ov_samples++;
        }
      } else {
        ov_start_ms = 0;
        ov_samples = 0;
      }

      if (new_v >= REGULATOR_V_EMERGENCY_HARD) {
        if (ov_hard_start_ms == 0) {
          ov_hard_start_ms = prot_stamp;
        }
        if (ov_hard_samples < 255) {
          ov_hard_samples++;
        }
      } else {
        ov_hard_start_ms = 0;
        ov_hard_samples = 0;
      }

      if (new_c > EMERGENCY_OVERCURRENT_A) {
        if (oc_start_ms == 0) {
          oc_start_ms = prot_stamp;
        }
        if (oc_samples < 255) {
          oc_samples++;
        }
      } else {
        oc_start_ms = 0;
        oc_samples = 0;
      }
    }
    bool trip_ov_soft = (ov_start_ms != 0 &&
                         ov_samples >= REGULATOR_EMERGENCY_OV_MIN_SAMPLES &&
                         (uint32_t)(prot_now - ov_start_ms) >= REGULATOR_EMERGENCY_OV_MS);
    bool trip_ov_hard = (ov_hard_start_ms != 0 &&
                         ov_hard_samples >= REGULATOR_EMERGENCY_OV_HARD_MIN_SAMPLES &&
                         (uint32_t)(prot_now - ov_hard_start_ms) >= REGULATOR_EMERGENCY_OV_HARD_MS);
    bool trip_ov = (trip_ov_soft || trip_ov_hard);
    bool trip_oc = (oc_start_ms != 0 &&
                    oc_samples >= REGULATOR_EMERGENCY_OC_MIN_SAMPLES &&
                    (uint32_t)(prot_now - oc_start_ms) >= REGULATOR_EMERGENCY_OC_MS);
    bool ov_oc_trip = (trip_ov || trip_oc);
    bool trip_condition = (ov_oc_trip || sensor_error);
    bool new_trip_edge = (trip_condition && !relay_trip_active);

    if (new_trip_edge) {
      if (trip_count < 65535U) {
        trip_count++;
      }
      if (trip_ov || trip_oc) {
        registerProtectionFailure(prot_stamp);
      }
      if (trip_ov && trip_oc) {
        latched_trip_cause = CHARGE_DIAG_TRIP_OVOC;
      } else if (trip_ov) {
        latched_trip_cause = CHARGE_DIAG_TRIP_OV;
      } else if (trip_oc) {
        latched_trip_cause = CHARGE_DIAG_TRIP_OC;
      } else {
        latched_trip_cause = CHARGE_DIAG_TRIP_ADC;
      }
      latched_trip_v = new_v;
      latched_trip_c = new_c;
      latched_trip_v_err = last_adc_v_err;
      latched_trip_c_err = last_adc_c_err;
      latched_trip_fails = (consecutive_failures <= 255) ? (uint8_t)consecutive_failures : 255U;
      latched_trip_pwm = (uint16_t)constrain(active_pwm, 0.0f, 1023.0f);

      Serial.printf("[REG] Field relay TRIP: %s%s%s V=%.2f I=%.1f PWM=%u Verr=%u Cerr=%u\n",
                    trip_ov ? "OV " : "",
                    trip_oc ? "OC " : "",
                    sensor_error ? "ADC " : "",
                    new_v, new_c, (unsigned)latched_trip_pwm,
                    (unsigned)latched_trip_v_err, (unsigned)latched_trip_c_err);
    }

    if (!lockout_latched && fail_event_count >= REGULATOR_FAIL_LOCKOUT_COUNT &&
        fail_event_ms[REGULATOR_FAIL_LOCKOUT_COUNT - 1] != 0 &&
        (uint32_t)(prot_now -
                    fail_event_ms[REGULATOR_FAIL_LOCKOUT_COUNT - 1]) <=
            (uint32_t)REGULATOR_FAIL_LOCKOUT_WINDOW_MS) {
      lockout_latched = true;
      latched_trip_cause = CHARGE_DIAG_LOCKOUT;
      Serial.printf("[REG] LOCKOUT: %u protection failures within %lu ms - field latched off until restart\n",
                    (unsigned)REGULATOR_FAIL_LOCKOUT_COUNT,
                    (unsigned long)REGULATOR_FAIL_LOCKOUT_WINDOW_MS);
    }

    if (trip_condition) {
      relay_trip_time = millis();
      relay_trip_active = true;
    }
    if (lockout_latched) {
      relay_trip_active = true;
    }

    // Latch relay open for minimum cooldown and until voltage falls below safe limit
    bool relay_latched = false;
    if (relay_trip_active) {
      if (lockout_latched ||
          (int32_t)(millis() - relay_trip_time) < (int32_t)REGULATOR_RELAY_COOLDOWN_MS ||
          new_v >= REGULATOR_RELAY_RESET_V) {
        relay_latched = true;
      } else {
        relay_trip_active = false;
        relay_trip_time = 0;
      }
    }

    bool severe_failure = relay_latched;
    if (relay_latched) {
      digitalWrite(field_relay_pin, HIGH); // Open high-side safety relay
    } else {
      digitalWrite(field_relay_pin, LOW);  // Closed (normal operation)
    }

    // --- 3. Snapshot Shared Engine State (Fed directly on Core 0 by CanRxTask) ---
    portENTER_CRITICAL(&dataMux);
    uint16_t in_rpm = rpm;
    SystemState in_state = currentState;
    unsigned long in_last_packet = lastPacketTime;
    float in_vac = vacuum_psi;
    unsigned long in_last_vac = lastVacPacketTime;
    unsigned long in_last_env = lastEnvPacketTime;
    unsigned long in_last_fast = lastFastPacketTime;
    bool in_map_fault = map_sensor_fault;
    int in_temp = temp_out;
    uint8_t in_ac = ac_switch_state;
    uint8_t in_dfco = dfco_cut_state;
    bool in_relay_active = starterRelayActive;
    unsigned long in_relay_on_ms = starterRelayOnMs;
    unsigned long in_relay_off_ms = starterRelayOffMs;
    uint8_t in_crank_outcome = lastCrankOutcome;
    portEXIT_CRITICAL(&dataMux);

    unsigned long reg_now = millis();
    bool frontMcuConnected = isCanPacketFresh(reg_now, in_last_packet, FRONT_MCU_CAN_TIMEOUT_MS);

    // --- 3b. High-Speed Starter Waveform Capture (860 SPS unfiltered during crank) ---
    bool crank_fast_mode = (in_state == STATE_CRANKING || in_relay_active);

    if (!in_relay_active && in_state != STATE_RUNNING && raw_sample_valid) {
      float disch_a = -raw_c;
      if (disch_a < 0.0f) disch_a = 0.0f;
      if (disch_a > 40.0f) disch_a = 40.0f;
      if (!pre_crank_i_init) {
        pre_crank_discharge_a = disch_a;
        pre_crank_i_init = true;
      } else {
        pre_crank_discharge_a = 0.30f * disch_a + 0.70f * pre_crank_discharge_a;
      }
    }

    if (in_relay_active && !crank_cap_active) {
      crank_cap_active = true;
      cap_relay_on_ms = in_relay_on_ms;
      cap_engage_ms = 0;
      cap_base_discharge_a = pre_crank_i_init ? pre_crank_discharge_a : 0.0f;
      cap_peak_total_a = 0.0f;
      cap_peak_starter_a = 0.0f;
      cap_min_v = 99.0f;
      cap_steady_v_sum = 0.0f;
      cap_steady_i_sum = 0.0f;
      cap_steady_samples = 0;
      cap_engage_latency_ms = 0;
      cap_engaged = false;
      cap_steady_closed = false;
      cap_in_dropout = false;
      cap_had_sensor_err = false;
      cap_dropout_count = 0;
    }

    if (crank_cap_active && in_relay_active) {
      if (sensor_error || consecutive_failures >= 2) {
        cap_had_sensor_err = true;
      }
      if (raw_sample_valid) {
        float total_disch_a = (raw_c < 0.0f) ? -raw_c : 0.0f;
        float starter_a = total_disch_a - cap_base_discharge_a;
        if (starter_a < 0.0f) starter_a = 0.0f;

        if (total_disch_a > cap_peak_total_a) cap_peak_total_a = total_disch_a;
        if (starter_a > cap_peak_starter_a) cap_peak_starter_a = starter_a;
        if (raw_v < cap_min_v) cap_min_v = raw_v;

        uint32_t since_relay_on = ((int32_t)(reg_now - cap_relay_on_ms) > 0)
                                      ? (uint32_t)(reg_now - cap_relay_on_ms)
                                      : 0UL;
        if (!cap_engaged && starter_a >= STARTER_ENGAGE_CURRENT_A) {
          cap_engaged = true;
          cap_engage_ms = reg_now;
          cap_engage_latency_ms = (since_relay_on <= 65535UL) ? (uint16_t)since_relay_on : 65535U;
        }

        if (cap_engaged) {
          uint32_t since_engage = ((int32_t)(reg_now - cap_engage_ms) > 0)
                                      ? (uint32_t)(reg_now - cap_engage_ms)
                                      : 0UL;
          if (!cap_steady_closed &&
              since_engage >= STARTER_INRUSH_SKIP_MS &&
              since_engage <= STARTER_STEADY_END_MS) {
            if (cap_steady_samples >= 12) {
              float running_mean_i = cap_steady_i_sum / (float)cap_steady_samples;
              if (starter_a < 0.50f * running_mean_i) {
                cap_steady_closed = true;
              }
            }
            if (!cap_steady_closed && starter_a >= STARTER_STEADY_MIN_CURRENT_A) {
              cap_steady_v_sum += raw_v;
              cap_steady_i_sum += starter_a;
              cap_steady_samples++;
            }
          } else if (since_engage > STARTER_STEADY_END_MS) {
            cap_steady_closed = true;
          }

          if (since_engage >= STARTER_DROPOUT_ARM_MS) {
            if (!cap_in_dropout) {
              if (starter_a < STARTER_DROPOUT_LOW_A) {
                cap_in_dropout = true;
              }
            } else if (starter_a >= STARTER_DROPOUT_RECOVER_A) {
              cap_in_dropout = false;
              if (cap_dropout_count < 255) {
                cap_dropout_count++;
              }
            }
          }
        }
      }
    } else if (crank_cap_active && !in_relay_active) {
      crank_cap_active = false;
      StarterCrankResult res = {};
      res.peak_total_a = cap_peak_total_a;
      res.peak_starter_a = cap_peak_starter_a;
      res.min_crank_v = (cap_min_v < 90.0f) ? cap_min_v : raw_v;
      res.engage_latency_ms = cap_engage_latency_ms;
      int32_t dur_ms = (int32_t)(in_relay_off_ms - cap_relay_on_ms);
      res.crank_duration_ms = (dur_ms > 0)
                                  ? ((dur_ms <= 65535L) ? (uint16_t)dur_ms : 65535U)
                                  : 0U;
      res.dropout_count = cap_dropout_count;
      res.steady_samples = (cap_steady_samples <= 255) ? (uint8_t)cap_steady_samples : 255U;
      res.engaged = cap_engaged;
      res.sensor_err = cap_had_sensor_err || sensor_error || (consecutive_failures >= 2);
      res.outcome = in_crank_outcome;
      res.coolant_temp_c = (int16_t)in_temp;
      res.env_fresh = isCanPacketFresh(reg_now, in_last_env, FRONT_MCU_TIMEOUT_MS);

      if (cap_steady_samples >= STARTER_MIN_STEADY_SAMPLES && cap_steady_i_sum > 1.0f) {
        res.steady_v = cap_steady_v_sum / (float)cap_steady_samples;
        res.steady_i_a = cap_steady_i_sum / (float)cap_steady_samples;
        res.r_eff_mohm = (res.steady_v / res.steady_i_a) * 1000.0f;
        res.valid_r_eff = (res.r_eff_mohm >= STARTER_R_MIN_VALID_MOHM &&
                           res.r_eff_mohm <= STARTER_R_MAX_VALID_MOHM);
      } else {
        res.steady_v = 0.0f;
        res.steady_i_a = 0.0f;
        res.r_eff_mohm = 0.0f;
        res.valid_r_eff = false;
      }

      res.seq = ++cap_seq;
      portENTER_CRITICAL(&dataMux);
      lastStarterResult = res;
      portEXIT_CRITICAL(&dataMux);
    }

    // --- 4. Loop Timing dt Calculation ---
    uint32_t current_micros = micros();
    float dt = (current_micros - last_regulator_time) / 1000000.0f;
    if (last_regulator_time == 0 || dt > 0.1f || dt <= 0.0f) {
      dt = crank_fast_mode ? 0.005f : 0.007f; // Default nominal loop time
    }
    last_regulator_time = current_micros;

    // --- 4b. Dedicated Charging Filters (3-sample median + heavy LPF for charging voltage) ---
    if (raw_sample_valid) {
      if (!v_med_init) {
        v_win[0] = v_win[1] = v_win[2] = raw_v;
        v_win_idx = 0;
        v_med_init = true;
        v_fast_med = raw_v;
        v_chg_slow = raw_v;
      } else {
        v_win[v_win_idx] = raw_v;
        v_win_idx = (v_win_idx + 1U) % 3U;
        v_fast_med = median3(v_win[0], v_win[1], v_win[2]);
        float tau_chg = (v_fast_med > REGULATOR_V_TARGET || v_chg_slow > REGULATOR_V_TARGET)
                            ? REGULATOR_V_CHG_OV_TAU_S
                            : REGULATOR_V_CHG_TAU_S;
        float alpha_chg = dt / (tau_chg + dt);
        v_chg_slow += alpha_chg * (v_fast_med - v_chg_slow);
      }

      if (!c_med_init) {
        c_win[0] = c_win[1] = c_win[2] = raw_c;
        c_win_idx = 0;
        c_med_init = true;
        i_ctrl = raw_c;
      } else {
        c_win[c_win_idx] = raw_c;
        c_win_idx = (c_win_idx + 1U) % 3U;
        float c_med = median3(c_win[0], c_win[1], c_win[2]);
        i_ctrl = current_alpha * c_med + (1.0f - current_alpha) * i_ctrl;
      }
    }

    // --- 5. Charging Permission & Soft Start Delay ---
    bool engine_charging_allowed = (in_state == STATE_RUNNING);

    if (in_state != STATE_RUNNING) {
      running_timer_active = false;
      runningStartTime = 0;
    } else if (!running_timer_active) {
      runningStartTime = millis();
      running_timer_active = true;
    }

    bool delay_active = (running_timer_active &&
                         ((uint32_t)(millis() - runningStartTime) < CHARGE_DELAY_MS));

    // --- 6. Static Baseline Inner Current Gains (RPM dependence disabled for stabilization) ---
    float Kp_i = base_Kp_i;
    float Ki_i = base_Ki_i;

    // --- 7. Cascaded Charging Controller (Slow Outer CV -> Fast Inner CC + Fast OV Guard) ---
    bool hard_reset = (!engine_charging_allowed || delay_active || sensor_error || relay_latched);

    // --- Load-Aware Acceleration De-Excitation (Full Field Cutoff or 0A A/C Mode) ---
    static bool accel_load_active = false;

    bool vac_connected = isCanActiveState(in_state) &&
                         (in_last_vac != 0) &&
                         isCanPacketFresh(reg_now, in_last_vac, FRONT_MCU_CAN_TIMEOUT_MS) &&
                         !in_map_fault;
    bool fast_connected = isCanActiveState(in_state) &&
                          isCanPacketFresh(reg_now, in_last_fast, FRONT_MCU_CAN_TIMEOUT_MS);
    bool env_connected = isCanActiveState(in_state) &&
                         isCanPacketFresh(reg_now, in_last_env, FRONT_MCU_TIMEOUT_MS);
    bool ac_enabled = env_connected && (in_ac != 0);
    bool voltage_safe_for_cutoff = (v_fast_med >= REGULATOR_V_CUTOFF_FLOOR);
    bool voltage_ready_for_cutoff = (v_fast_med >= REGULATOR_V_CUTOFF_RESUME);
    bool engine_warm = env_connected && (in_temp >= REGULATOR_LOAD_MIN_TEMP_C);

    if (MAP_SENSOR_ENABLED && engine_charging_allowed && vac_connected && engine_warm && !delay_active) {
      if (!accel_load_active) {
        // Trigger load reduction whenever manifold vacuum drops below 3.0 psi and battery voltage has margin
        if (in_vac < REGULATOR_LOAD_CUTOFF_VAC_PSI && voltage_ready_for_cutoff) {
          accel_load_active = true;
        }
      } else {
        // Disengage load reduction if vacuum recovers above hysteresis threshold or voltage drops below safety floor
        bool vacuum_recovered = (in_vac >= REGULATOR_LOAD_REENGAGE_VAC_PSI);
        if (vacuum_recovered || !voltage_safe_for_cutoff) {
          accel_load_active = false;
        }
      }
    } else {
      accel_load_active = false;
    }

    bool field_cutoff_active = (accel_load_active && !ac_enabled);
    bool ac_zero_charge_active = (accel_load_active && ac_enabled);

    // --- DFCO Regenerative Deceleration Current Boost (Alternator-Safe) ---
    // During active DFCO overrun with A/C OFF and RPM >= 1400 (good alternator cooling),
    // raise the battery charge ceiling from 20A -> 28A to recover post-start / post-accel
    // draw on free braking energy without altering normal 13.60V / 20A cruise charging.
    bool dfco_regen_active = (engine_charging_allowed && !delay_active && !accel_load_active &&
                              fast_connected && env_connected &&
                              (in_dfco != 0) && !ac_enabled &&
                              (in_rpm >= REGULATOR_REGEN_MIN_RPM));

    // Filtered voltage rate of change (V/s) for gated rising overvoltage lead
    if (raw_sample_valid) {
      if (prev_v_med_init && dt >= 0.001f) {
        float dv_dt_raw = constrain((v_fast_med - prev_v_med) / dt, -50.0f, 50.0f);
        float alpha_dv = dt / (REGULATOR_DV_DT_TAU_S + dt);
        dv_dt_filt += alpha_dv * (dv_dt_raw - dv_dt_filt);
      }
      prev_v_med = v_fast_med;
      prev_v_med_init = true;
    } else {
      dv_dt_filt *= 0.5f;
    }

    // Layer 2: Slow Outer Voltage Loop (Target 13.60V -> commands 0A when full)
    float mode_i_max = ac_zero_charge_active
                           ? REGULATOR_I_LIMIT_AC_LOAD
                           : (dfco_regen_active ? REGULATOR_I_LIMIT_REGEN : REGULATOR_I_LIMIT);
    float err_v = REGULATOR_V_TARGET - v_chg_slow;
    float p_term_cv = REGULATOR_CV_KP_A_PER_V * err_v;
    float i_cmd_raw = p_term_cv + cv_i_integral;
    float i_cmd = constrain(i_cmd_raw, REGULATOR_CV_I_CMD_MIN, mode_i_max);

    // Layer 1: Fast Inner Current Loop (tracks I_cmd from Layer 2)
    float err_i = i_cmd - i_ctrl;
    if (raw_sample_valid && !hard_reset && !field_cutoff_active && soft_recovering &&
        (err_i <= 0.0f || v_fast_med >= REGULATOR_OV_GUARD_THRESHOLD_V) &&
        integral_i > active_pwm) {
      // Cap stale pre-cutoff integral_i immediately on target reach or OV guard entry
      integral_i = active_pwm;
      soft_recovering = false;
    }
    float oc_boost_thresh = dfco_regen_active ? REGULATOR_OC_BOOST_THRESHOLD_REGEN_A : REGULATOR_OC_BOOST_THRESHOLD_A;
    float oc_boost_span = dfco_regen_active
                              ? (EMERGENCY_OVERCURRENT_A - REGULATOR_OC_BOOST_THRESHOLD_REGEN_A)
                              : REGULATOR_OC_BOOST_SPAN_A;
    float oc_excess = i_ctrl - oc_boost_thresh;
    if (oc_excess < 0.0f) {
      oc_excess = 0.0f;
    }
    float oc_scale = constrain(oc_excess / oc_boost_span, 0.0f, 1.0f);
    float p_term_i = Kp_i * err_i - (REGULATOR_OC_KP_BOOST_MAX * oc_scale) * oc_excess;
    float eff_Ki_i = Ki_i + (REGULATOR_OC_KI_BOOST_MAX * oc_scale);
    float target_pwm_i = p_term_i + integral_i;

    // Layer 3: Fast OV Safety Guard on median-filtered voltage (> 13.72V, dV/dt armed > 13.66V)
    float ov_excess = v_fast_med - REGULATOR_OV_GUARD_THRESHOLD_V;
    if (ov_excess < 0.0f) {
      ov_excess = 0.0f;
    }
    bool ov_guard_active = (ov_excess > 0.0f);
    float ov_scale = constrain(ov_excess / REGULATOR_OV_GUARD_SPAN_V, 0.0f, 1.0f);
    bool ov_dv_armed = (v_fast_med >= REGULATOR_OV_DV_ARM_V);
    bool ov_dv_active = (ov_dv_armed && dv_dt_filt > REGULATOR_OV_DV_DEADBAND_V_S);
    float ov_dv_lead = 0.0f;
    float ov_dv_ramp_scale = 0.0f;
    if (ov_dv_active) {
      float dv_over = dv_dt_filt - REGULATOR_OV_DV_DEADBAND_V_S;
      ov_dv_lead = REGULATOR_OV_KD_BOOST * dv_over;
      ov_dv_ramp_scale = constrain(dv_over / REGULATOR_OV_DV_SPAN_V_S, 0.0f, 1.0f);
    }
    bool ov_trim_active = (ov_guard_active || ov_dv_active);
    float ov_eff_kp = REGULATOR_OV_GUARD_KP_BASE + (REGULATOR_OV_GUARD_KP_BOOST * ov_scale);
    float ov_pwm_trim = (ov_eff_kp * ov_excess) + ov_dv_lead;
    float commanded_pwm = target_pwm_i - ov_pwm_trim;
    float clamped_pwm = constrain(commanded_pwm, 0.0f, 1023.0f);

    // --- 8. Field Soft-Start Slew Rate Limiter & Integrator Anti-Windup ---
    float ov_ramp_scale = (ov_scale > ov_dv_ramp_scale) ? ov_scale : ov_dv_ramp_scale;
    float ramp_down_oc = REGULATOR_RAMP_DOWN_PER_SEC +
                         (REGULATOR_RAMP_DOWN_MAX_PER_SEC - REGULATOR_RAMP_DOWN_PER_SEC) * oc_scale;
    float ramp_down_ov = REGULATOR_RAMP_DOWN_PER_SEC +
                         (REGULATOR_OV_RAMP_DOWN_MAX_PER_SEC - REGULATOR_RAMP_DOWN_PER_SEC) * ov_ramp_scale;
    float ramp_down_per_sec = (ramp_down_ov > ramp_down_oc) ? ramp_down_ov : ramp_down_oc;

    float uv_ramp_scale = 0.0f;
    if (active_pwm >= REGULATOR_UV_RAMP_MIN_PWM && !soft_recovering &&
        dv_dt_filt <= REGULATOR_OV_DV_DEADBAND_V_S &&
        v_fast_med < REGULATOR_UV_RAMP_THRESHOLD_V &&
        i_ctrl < REGULATOR_UV_RAMP_DISCHARGE_A) {
      float uv_v_scale = constrain((REGULATOR_UV_RAMP_THRESHOLD_V - v_fast_med) / REGULATOR_UV_RAMP_SPAN_V, 0.0f, 1.0f);
      float uv_i_scale = constrain((REGULATOR_UV_RAMP_DISCHARGE_A - i_ctrl) / REGULATOR_UV_RAMP_DISCHARGE_SPAN_A, 0.0f, 1.0f);
      uv_ramp_scale = uv_v_scale * uv_i_scale;
    }
    float ramp_up_per_sec = REGULATOR_RAMP_UP_PER_SEC +
                            (REGULATOR_UV_RAMP_UP_MAX_PER_SEC - REGULATOR_RAMP_UP_PER_SEC) * uv_ramp_scale;
    float max_step_up = ramp_up_per_sec * dt;
    float max_step_down = ramp_down_per_sec * dt;

    bool ov_pwm_cut_active = (v_fast_med >= REGULATOR_V_PWM_CUT || new_v >= REGULATOR_V_EMERGENCY);

    if (hard_reset) {
      active_pwm = 0.0f;
      cv_i_integral = 0.0f;
      integral_i = 0.0f;
      soft_recovering = false;
      dv_dt_filt = 0.0f;
      prev_v_med_init = false;
    } else if (field_cutoff_active) {
      // Cut field excitation immediately for zero alternator drag,
      // but freeze integrators at their pre-cutoff operating point so charging recovers without a 10s ramp delay
      active_pwm = 0.0f;
      soft_recovering = true;
      if (ov_pwm_cut_active && isfinite(dt) && integral_i > 0.0f) {
        integral_i = constrain(integral_i - (REGULATOR_OV_EMERG_UNWIND_PER_S * dt), 0.0f, 1023.0f);
      }
    } else if (ov_pwm_cut_active) {
      // Cut field excitation immediately at >= 13.95V median (or >= 14.15V fast sample) and unwind integrators
      // rapidly; arm soft_recovering so post-cut recovery ramps smoothly and caps stale integral_i
      active_pwm = 0.0f;
      soft_recovering = true;
      if (isfinite(dt) && integral_i > 0.0f) {
        integral_i = constrain(integral_i - (REGULATOR_OV_EMERG_UNWIND_PER_S * dt), 0.0f, 1023.0f);
      }
      if (cv_i_integral > 0.0f) {
        cv_i_integral = 0.0f;
      }
      if (isfinite(err_v) && isfinite(dt) && err_v < 0.0f) {
        cv_i_integral = constrain(cv_i_integral + (REGULATOR_CV_KI_A_PER_VS * err_v * dt),
                                  REGULATOR_CV_I_CMD_MIN, mode_i_max);
      }
    } else if (!raw_sample_valid) {
      // Cut excitation on the first failed/held ADC sample instead of holding the last PWM blind
      // until sensor_error asserts (~300 ms later); ramp back up via soft_recovering.
      active_pwm = 0.0f;
      soft_recovering = true;
      cv_i_integral = 0.0f;
      if (isfinite(dt) && integral_i > 0.0f) {
        integral_i = constrain(integral_i - (REGULATOR_OV_EMERG_UNWIND_PER_S * dt), 0.0f, 1023.0f);
      }
    } else {
      bool slew_limiting_up = (clamped_pwm > active_pwm + max_step_up);

      if (slew_limiting_up) {
        active_pwm += max_step_up;
      } else if (clamped_pwm < active_pwm - max_step_down) {
        active_pwm -= max_step_down;
      } else {
        active_pwm = clamped_pwm;
      }

      // Inner Current Loop Anti-Windup & Active OV Unwind:
      // Freeze integration on slew limiting only when the integrator itself is already at/ahead of the
      // applied field PWM (true soft-start windup). Freezing on every slew-limited sample rectifies
      // sensor/P-term noise (positive-error samples frozen, negative-error samples integrated),
      // biasing integral_i low so charging current settled ~1-2A below the 20A target.
      bool slew_windup = slew_limiting_up && (integral_i >= active_pwm);
      bool inner_sat_up = (clamped_pwm >= 1023.0f || slew_windup || ov_trim_active) && (err_i > 0.0f);
      bool inner_sat_down = (integral_i <= 0.0f) && (err_i < 0.0f);
      if (isfinite(err_i) && isfinite(dt) && !inner_sat_up && !inner_sat_down) {
        integral_i += (eff_Ki_i * err_i * dt);
      }
      if (ov_guard_active && isfinite(dt) && integral_i > 0.0f) {
        integral_i -= (REGULATOR_OV_GUARD_KI_UNWIND * ov_excess * dt);
      }
      integral_i = constrain(integral_i, 0.0f, 1023.0f);
      if (!slew_limiting_up && active_pwm >= integral_i) {
        soft_recovering = false;
      }

      // Outer Slow Voltage Loop Anti-Windup & Tracking Back-Calculation:
      bool outer_sat_up = (i_cmd_raw >= mode_i_max || clamped_pwm >= 1023.0f ||
                           slew_windup || ov_trim_active || ac_zero_charge_active) &&
                          (err_v > 0.0f);
      bool outer_sat_down = (i_cmd_raw <= REGULATOR_CV_I_CMD_MIN ||
                             (integral_i <= 0.0f && active_pwm <= 0.0f)) &&
                            (err_v < 0.0f);
      if (isfinite(err_v) && isfinite(dt) && !outer_sat_up && !outer_sat_down) {
        cv_i_integral += (REGULATOR_CV_KI_A_PER_VS * err_v * dt);
      }
      if (!ac_zero_charge_active) {
        if (p_term_cv + cv_i_integral > mode_i_max && cv_i_integral > 0.0f) {
          float cap_hi = mode_i_max - p_term_cv;
          cv_i_integral = (cap_hi > 0.0f) ? cap_hi : 0.0f;
        }
        if (p_term_cv + cv_i_integral < REGULATOR_CV_I_CMD_MIN && cv_i_integral < 0.0f) {
          float cap_lo = REGULATOR_CV_I_CMD_MIN - p_term_cv;
          cv_i_integral = (cap_lo < 0.0f) ? cap_lo : 0.0f;
        }
        cv_i_integral = constrain(cv_i_integral, REGULATOR_CV_I_CMD_MIN, mode_i_max);
      } else {
        cv_i_integral = constrain(cv_i_integral, REGULATOR_CV_I_CMD_MIN, REGULATOR_I_LIMIT);
      }
    }

    int field_pwm = (int)constrain(active_pwm, 0.0f, 1023.0f);
    ledcWrite(0, field_pwm);

    // --- 9. Diagnostics & Malfunction Detection ---
    unsigned long diag_now = millis();
    uint32_t diag_dt_ms = (last_diag_time == 0) ? 17UL : (uint32_t)(diag_now - last_diag_time);
    if (diag_dt_ms > 250UL) {
      diag_dt_ms = 250UL;
    }
    last_diag_time = diag_now;

    // 9a. Severe hardware/sensor fault (emergency relay latched due to >=14.2V, >40A, or I2C/ADC failure)
    // Hold briefly past the 5s relay cooldown so cyclic faults (e.g. shorted field MOSFET) don't drop the warning.
    if (severe_failure) {
      last_severe_time = diag_now;
      severe_hold_active = true;
    } else if (severe_hold_active && (diag_now - last_severe_time >= CHARGE_SEVERE_HOLD_MS)) {
      severe_hold_active = false;
    }
    bool severe_warning = severe_failure || severe_hold_active;

    // 9b. Sustained overvoltage fault (>= 14.0V for 2s; clears with hysteresis below 13.85V)
    if (raw_sample_valid) {
      if (new_v >= REGULATOR_V_TARGET + 0.40f) {
        if (overvoltage_start_time == 0) {
          overvoltage_start_time = (diag_now != 0) ? diag_now : 1;
        } else if (diag_now - overvoltage_start_time >= CHARGE_OVERVOLTAGE_DELAY_MS) {
          overvoltage_latched = true;
        }
      } else {
        overvoltage_start_time = 0;
        if (new_v < REGULATOR_V_TARGET + 0.25f) {
          overvoltage_latched = false;
        }
      }
    } else if (sensor_error) {
      overvoltage_start_time = 0;
    }

    // 9c. Broken belt / dead alternator / open field circuit detection:
    // Sticky accumulator pauses during gear shifts, idle stops, accel cutoffs, and auto-stop
    // so transient pauses don't erase fault progress; clears only on confirmed healthy charging or engine stop.
    bool undercharging_detected = false;
    if (frontMcuConnected && in_state == STATE_RUNNING && !delay_active && !accel_load_active) {
      if (field_pwm >= 900 && in_rpm >= 1200 &&
          new_v <= (REGULATOR_V_TARGET - 0.40f) && new_c <= 0.0f) {
        undercharging_detected = true;
      }
    }

    bool charging_confirmed = (in_state == STATE_RUNNING && !delay_active && !accel_load_active &&
                               !sensor_error && !relay_latched &&
                               (new_v >= (REGULATOR_V_TARGET - 0.20f) || new_c >= 2.0f));

    if (in_state != STATE_RUNNING && in_state != STATE_AUTO_STOP) {
      undercharging_accum_ms = 0;
      charging_ok_ms = 0;
      unresponsiveness_fault = false;
    } else if (undercharging_detected) {
      charging_ok_ms = 0;
      if (undercharging_accum_ms < CHARGE_UNDERCHARGE_PERSIST_MS) {
        undercharging_accum_ms += diag_dt_ms;
        if (undercharging_accum_ms >= CHARGE_UNDERCHARGE_PERSIST_MS) {
          undercharging_accum_ms = CHARGE_UNDERCHARGE_PERSIST_MS;
          unresponsiveness_fault = true;
        }
      } else {
        unresponsiveness_fault = true;
      }
    } else if (charging_confirmed) {
      uint32_t decay = diag_dt_ms * 2UL;
      undercharging_accum_ms = (undercharging_accum_ms > decay) ? (undercharging_accum_ms - decay) : 0;
      if (unresponsiveness_fault) {
        charging_ok_ms += diag_dt_ms;
        if (charging_ok_ms >= CHARGE_RECOVERY_CONFIRM_MS) {
          unresponsiveness_fault = false;
          undercharging_accum_ms = 0;
          charging_ok_ms = 0;
        }
      }
    } else {
      charging_ok_ms = 0;
    }

    // 9d. Battery low while running (< 12.2V continuously for BATTERY_LOW_DELAY_MS)
    bool battery_low_fault = false;
    if (in_state == STATE_RUNNING && !delay_active && !sensor_error &&
        new_v < (REGULATOR_V_TARGET - 1.40f)) {
      if (battery_low_start_time == 0) {
        battery_low_start_time = (diag_now != 0) ? diag_now : 1;
      } else if (diag_now - battery_low_start_time >= BATTERY_LOW_DELAY_MS) {
        battery_low_fault = true;
      }
    } else {
      battery_low_start_time = 0;
    }

    uint8_t next_charge_state = 0;
    uint8_t next_diag_cause = CHARGE_DIAG_NONE;
    if (severe_warning || overvoltage_latched || unresponsiveness_fault) {
      next_charge_state = 1; // Confirmed charging system malfunction warning
      if (severe_warning && latched_trip_cause != CHARGE_DIAG_NONE) {
        next_diag_cause = latched_trip_cause;
      } else if (overvoltage_latched) {
        next_diag_cause = CHARGE_DIAG_SUST_OV;
      } else if (unresponsiveness_fault) {
        next_diag_cause = CHARGE_DIAG_UNRESP;
      }
    } else if (battery_low_fault) {
      next_charge_state = 2; // Confirmed battery low warning (< 12.2V while running)
      next_diag_cause = CHARGE_DIAG_BATT_LOW;
    } else {
      next_charge_state = 0; // Normal
    }

    if (!severe_warning) {
      latched_trip_cause = CHARGE_DIAG_NONE;
    }

    bool publish_diag = false;
    ChargeDiagInfo next_diag = {};
    if (next_diag_cause != CHARGE_DIAG_NONE &&
        (next_diag_cause != prev_diag_cause || new_trip_edge)) {
      publish_diag = true;
      next_diag.cause = next_diag_cause;
      if (next_diag_cause <= CHARGE_DIAG_TRIP_ADC) {
        next_diag.adc_v_err = latched_trip_v_err;
        next_diag.adc_c_err = latched_trip_c_err;
        next_diag.raw_fails = latched_trip_fails;
        next_diag.voltage_v = latched_trip_v;
        next_diag.current_a = latched_trip_c;
        next_diag.field_pwm = latched_trip_pwm;
      } else {
        next_diag.voltage_v = new_v;
        next_diag.current_a = new_c;
        next_diag.field_pwm = (uint16_t)field_pwm;
      }
      next_diag.rpm = in_rpm;
      next_diag.seq = ++charge_diag_seq;
    }
    prev_diag_cause = next_diag_cause;

    // --- 10. Sample Auxiliary Fuel ADC (every 100ms, immediately on first pass; skipped during crank/OV arrest/ADC errors) ---
    static bool fuel_first_read_pending = true;
    int16_t new_fuel_val = -1;
    if (regulatorTaskRunning && !crank_fast_mode && !ov_guard_active && !ov_pwm_cut_active &&
        v_ok && c_ok &&
        (fuel_first_read_pending || current_micros - last_fuel_time >= FUEL_ADC_INTERVAL_US)) {
      int16_t read_f = 0;
      if (readADC_Timeout(2, RATE_ADS1115_860SPS, read_f, 25, nullptr, false) && read_f >= 0) {
        new_fuel_val = read_f;
      }
      fuel_first_read_pending = false;
      last_fuel_time = current_micros;
    }

    ChargeLiveDiag next_live = {};
    if (lockout_latched) {
      next_live.mode = CHG_MODE_LOCKOUT;
    } else if (relay_latched) {
      next_live.mode = CHG_MODE_TRIP_RELAY;
    } else if (sensor_error) {
      next_live.mode = CHG_MODE_SENSOR_ERR;
    } else if (!engine_charging_allowed) {
      next_live.mode = CHG_MODE_OFF_ENG_STOP;
    } else if (delay_active) {
      next_live.mode = CHG_MODE_SOFT_DELAY;
    } else if (ov_pwm_cut_active) {
      next_live.mode = CHG_MODE_OV_CUT;
    } else if (field_cutoff_active) {
      next_live.mode = CHG_MODE_ACCEL_CUT;
    } else if (ov_trim_active) {
      next_live.mode = CHG_MODE_OV_GUARD;
    } else if (ac_zero_charge_active) {
      next_live.mode = CHG_MODE_AC_ZERO_CHG;
    } else if (dfco_regen_active) {
      next_live.mode = CHG_MODE_DFCO_REGEN;
    } else {
      next_live.mode = CHG_MODE_REGULATING;
    }

    if (severe_warning) next_live.fault_flags |= CHG_FLT_RELAY_TRIP;
    if (sensor_error) next_live.fault_flags |= CHG_FLT_SENSOR_ERR;
    if (overvoltage_latched) next_live.fault_flags |= CHG_FLT_SUST_OV;
    if (unresponsiveness_fault) next_live.fault_flags |= CHG_FLT_UNRESP;
    if (battery_low_fault) next_live.fault_flags |= CHG_FLT_BATT_LOW;
    if (lockout_latched) next_live.fault_flags |= CHG_FLT_LOCKOUT;

    next_live.active_cause = next_diag_cause;
    next_live.adc_v_err = last_adc_v_err;
    next_live.adc_c_err = last_adc_c_err;
    next_live.adc_fails = (consecutive_failures <= 255) ? (uint8_t)consecutive_failures : 255U;
    uint32_t unresp_pct = (undercharging_accum_ms * 100UL) / CHARGE_UNDERCHARGE_PERSIST_MS;
    next_live.undercharge_pct = (unresp_pct <= 100UL) ? (uint8_t)unresp_pct : 100U;
    next_live.relay_open = relay_latched;
    next_live.raw_valid = raw_sample_valid;
    next_live.field_pwm = (uint16_t)field_pwm;
    next_live.trip_count = trip_count;
    next_live.i2c_recoveries = i2c_recovery_count;
    next_live.i_cmd = hard_reset ? 0.0f : i_cmd;
    next_live.v_ctrl = v_fast_med;

    // --- 11. Write Shared Variables Atomically ---
    portENTER_CRITICAL(&dataMux);
    voltage_filtered = new_v;
    current_A_filtered = new_c;
    if (v_ok) {
      ads_v_raw = voltage_raw;
    }
    if (c_ok) {
      ads_i_raw = current_raw_t;
    }
    charge_state = next_charge_state;
    liveChargeDiag = next_live;
    if (publish_diag) {
      lastChargeDiag = next_diag;
    }
    if (new_fuel_val >= 0) {
      ads_fuel = new_fuel_val;
    }
    portEXIT_CRITICAL(&dataMux);

    vTaskDelay(pdMS_TO_TICKS(crank_fast_mode ? 1 : 2)); // Yield CPU to Core 0 scheduler (~7ms loop @ 860SPS)
    last_regulator_heartbeat = millis(); // Signal Core 1 that regulator is alive
    esp_task_wdt_reset();
  }
}
