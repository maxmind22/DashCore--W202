#include "config.h"
#include "globals.h"
#include "display.h"
#include "acc_display.h"
#include "regulator.h"
#include "pushstart.h"
#include "menu.h"
#include "can_comm.h"
#include "fuel.h"
#include "security.h"
#include "starter_diag.h"
#include <Adafruit_ADS1X15.h>
#include <ESP_8_BIT_GFX.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_task_wdt.h>

static RTC_DATA_ATTR uint32_t rtc_trip_magic = 0;
static unsigned long lastTime = 0;
static unsigned long last_spd_correction = 0;
static unsigned long lastBlinkTime = 0;
static unsigned long lastBlinkTime2 = 0;
static unsigned long last_fuel_correction = 0;
static constexpr uint16_t blinkInterval = 400;
static constexpr uint16_t over_speed_on = 500;
static constexpr uint16_t over_speed_off = 170;
static float smoothVal = 0.0f;
static float fuel_percent_f = 0.0f;
static int16_t lastValue = 0;
static int16_t raw = 0;
static int16_t last_v = -1;
static int16_t last_t = -1;
static int16_t last_spd = -1;
static uint16_t goodSamples = 0;
static uint16_t badSamples = 0;
static uint16_t goodSamples2 = 0;
static uint16_t badSamples2 = 0;
static uint8_t last_clear = 0;

// Short label for abnormal resets (panic / watchdog / brownout), nullptr for normal boots.
// Shown on screen for 30 s after boot so field reboots can be diagnosed without a laptop.
static const char *abnormalResetLabel = nullptr;

static const char *getAbnormalResetLabel(esp_reset_reason_t reason)
{
  switch (reason)
  {
  case ESP_RST_PANIC:    return "RST:PANIC";
  case ESP_RST_INT_WDT:  return "RST:INT_WDT";
  case ESP_RST_TASK_WDT: return "RST:TASK_WDT";
  case ESP_RST_WDT:      return "RST:WDT";
  case ESP_RST_BROWNOUT: return "RST:BROWNOUT";
  case ESP_RST_SW:       return "RST:SW";
  case ESP_RST_UNKNOWN:  return "RST:UNKNOWN";
  default:               return nullptr; // POWERON, DEEPSLEEP, EXT, SDIO
  }
}

//=================== setup ===============//
void setup()
{
  // Release any GPIO holds from previous deep sleep FIRST so pins can be driven
  gpio_hold_dis((gpio_num_t)PIN_RELAY_ACC);
  gpio_hold_dis((gpio_num_t)PIN_RELAY_IGN);
  gpio_hold_dis((gpio_num_t)PIN_RELAY_START);
  gpio_hold_dis((gpio_num_t)PIN_5V_GATE);
  gpio_hold_dis((gpio_num_t)field_relay_pin);
  gpio_hold_dis((gpio_num_t)buzzer_pin);
  gpio_hold_dis((gpio_num_t)PIN_3V3_DIGITAL_GATE);
  gpio_hold_dis((gpio_num_t)PIN_RELAY_LOCK);
  gpio_hold_dis((gpio_num_t)PIN_CAN_TX);
  gpio_deep_sleep_hold_dis();

  // Park CAN TX recessive immediately (while PIN_CAN_RS is still held HIGH in Standby on wake)
  pinMode(PIN_CAN_TX, INPUT_PULLUP);

  // 0. Crash recovery: restore ACC/IGN immediately (before any delay) if the MCU was reset
  // unexpectedly (panic / task WDT / brownout) while the engine was running.
  // Power-on: RTC_NOINIT memory holds garbage. Deep-sleep wake: always an intentional stop.
  esp_reset_reason_t resetReason = esp_reset_reason();
  bootResetReason = resetReason;
  bool crashWhileRunning = (resetReason != ESP_RST_POWERON &&
                            resetReason != ESP_RST_DEEPSLEEP &&
                            rtc_run_marker == RTC_RUN_MARKER_MAGIC &&
                            rtc_run_marker_inv == ~RTC_RUN_MARKER_MAGIC);

  setupPushStartPins(crashWhileRunning);

  if (crashWhileRunning)
  {
    currentState = STATE_RUNNING; // RTC_DATA_ATTR was re-initialized by the bootloader
    lastEngineStartTime = millis();
  }
  else
  {
    // Initialize system state to Standby with 2-minute sleep timeout on normal boot/wake
    currentState = STATE_STANDBY;
    rtc_run_marker = 0;
    rtc_run_marker_inv = 0;
  }
  standbyStartTime = millis();
  regulatorTaskRunning = true;
  stoppedToAcc = false;

  // 1. Turn on the switched rails
  pinMode(PIN_5V_GATE, OUTPUT);
  digitalWrite(PIN_5V_GATE, HIGH); // Enable Relay

  pinMode(PIN_3V3_DIGITAL_GATE, OUTPUT);
  digitalWrite(PIN_3V3_DIGITAL_GATE, HIGH); // Power ADS1115, I2C pull-ups, and IR2110 VDD (~1-3mA)

  // Release RS sleep hold AFTER CTX is already pulled HIGH -> High-Z (INPUT) lets the module's
  // on-board 10k resistor to GND set Slope Control Mode (~15V/µs, low EMI) with zero TX glitch
  gpio_hold_dis((gpio_num_t)PIN_CAN_RS);
  pinMode(PIN_CAN_RS, INPUT);

  delay(30); // Allow voltage rails to stabilize
  Serial.begin(250000);
  delay(20); // Let UART stabilize

  if (crashWhileRunning)
  {
    Serial.printf("[SAFETY] Unexpected reset (reason %d) while engine running — ACC/IGN restored.\n", (int)resetReason);
  }
  abnormalResetLabel = getAbnormalResetLabel(resetReason);
  if (abnormalResetLabel != nullptr)
  {
    Serial.printf("[BOOT] Abnormal reset: %s (reason %d)\n", abnormalResetLabel, (int)resetReason);
  }

  recoverI2CBus(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.begin();
  Wire.setClock(100000); // Slower clock for better noise immunity in engine bay
  Wire.setTimeOut(20);   // Abort I2C transaction if it takes > 20ms
  if (!adc.begin())
  {
    Serial.println("[ADC] ADS1115 init failed at boot - regulatorTask will retry recovery");
  }
  adc.setGain(GAIN_ONE); // 1x gain for ±4.096V range, adjust if your input
                         // exceeds this
  adc.setDataRate(RATE_ADS1115_250SPS);
  loadSettingsFromNVS(); // Load persisted menu toggles (Auto-Lock, Valet Mode, Auto Start-Stop) before BLE init
  setupBLESecurity(); // Initialize BLE scanner to detect phone (auto-shuts down upon detection)
  tv.begin();
  tv.copyAfterSwap = true;

  bool cl_ve_invalid = false;
  for (int i = 0; i < CL_VE_NUM_BINS; i++)
  {
    if (isnan(cl_ve_trim[i]) || isinf(cl_ve_trim[i]) ||
        cl_ve_trim[i] < CL_VE_TRIM_MIN || cl_ve_trim[i] > CL_VE_TRIM_MAX)
    {
      cl_ve_invalid = true;
      break;
    }
  }
  if (rtc_trip_magic != RTC_TRIP_MAGIC_KEY || isnan(total_fuel_liters) ||
      isnan(total_distance_km) || isnan(total_fuel_saved_liters) ||
      isnan(last_known_avg_l_100km) || last_known_avg_l_100km < 3.0f ||
      last_known_avg_l_100km > 30.0f || isnan(measured_idle_l_per_hr) ||
      measured_idle_l_per_hr < 0.3f || measured_idle_l_per_hr > 3.0f ||
      isnan(last_active_inj_pulse_us) || last_active_inj_pulse_us < 500.0f ||
      last_active_inj_pulse_us > 10000.0f || isnan(cl_inj_us_per_psi) ||
      cl_inj_us_per_psi < CL_INJ_US_PER_PSI_MIN ||
      cl_inj_us_per_psi > CL_INJ_US_PER_PSI_MAX ||
      cl_ve_invalid || isnan(baro_psi) || isinf(baro_psi))
  {
    loadTripDataFromNVS(); // Reads double keys (migrates legacy float keys) and sanitizes values
    rtc_trip_magic = RTC_TRIP_MAGIC_KEY;
  }
  live_inj_us_per_psi = cl_inj_us_per_psi;

  pinMode(buzzer_pin, OUTPUT);
  pinMode(coolant_level_pin, INPUT);
  pinMode(field_relay_pin, OUTPUT);
  digitalWrite(field_relay_pin, LOW); // Start with field relay off

  esp_task_wdt_deinit();      // De-init default core WDT config
  esp_task_wdt_init(1, true); // 1s timeout with panic=true
  esp_task_wdt_add(nullptr);  // Add current loop task
  ledcSetup(0, 400, 10);      // channel, freq, resolution
  ledcAttachPin(FIELD_PIN, 0);

  lastPacketTime = 0;     // 0 = no Front MCU packet received yet (grace handled per-state)
  lastFastPacketTime = 0; // 0 = no 0x02 fast engine/speed frame received yet
  lastVacPacketTime = 0;  // 0 = no 0x05 manifold vacuum/baro frame received yet
  lastEnvPacketTime = 0;  // 0 = no 0x06 thermal/aux frame received yet
  lastInjPacketTime = 0;  // 0 = no 0x04 injector delta received yet
  startCanRxTask();       // Install TWAI & drain CAN RX on Core 0 (zero video V-Sync lag)

  // Configure FreeRTOS task for regulator loop instead of hardware timer
  TaskHandle_t regHandle = nullptr;
  xTaskCreatePinnedToCore(
      regulatorTask,   // Task function
      "RegulatorTask", // Name of task
      8192,            // Stack size of task
      nullptr,         // Parameter of the task
      configMAX_PRIORITIES -
          2,          // Priority: high but not max, to avoid starving idle task
      &regHandle,     // Task handle
      0);             // Pin to Core 0 (Isolate from UI on Core 1)
  portENTER_CRITICAL(&dataMux);
  regulatorTaskHandle = regHandle;
  portEXIT_CRITICAL(&dataMux);
}

// ===================== main loop ======================//
void loop()
{
  unsigned long now = millis();

  //============= send health signal to front MCU (only when POS2/IGN is active) ==================
  static unsigned long lastCanSendTimeMs = 0;
  if (isCanActiveState(currentState) &&
      now - lastCanSendTimeMs >= CAN_HEALTH_SEND_INTERVAL_MS)
  {
    sendCanHealthFrame(now);
    lastCanSendTimeMs = now;
  }

  bool bootScreenCleared = false;
  if (!isMenuActive() && last_clear < 6)
  {
    tv.fillScreen(0x00);
    last_clear++;
    bootScreenCleared = true;
  }

  tv.waitForFrame();
  now = millis(); // Refresh timestamp after V-Sync wait; CAN RX is drained continuously on Core 0

  if (now - lastBlinkTime >= blinkInterval)
  {
    lowBlinkState = !lowBlinkState;

    if (lowBlinkState == true)
    {
      fuel_run = true;
      cool_run = true;
      oil_on = true;
      temp_on = true;
    }
    lastBlinkTime = now;
  }
  uint16_t over_speed_blink_interval =
      lowBlinkState2 ? over_speed_on : over_speed_off;
  if (now - lastBlinkTime2 >= over_speed_blink_interval)
  {
    lowBlinkState2 = !lowBlinkState2;
    if (lowBlinkState2 == true && counter < 10)
    {
      counter++;
    }
    lastBlinkTime2 = now;
  }

  portENTER_CRITICAL(&dataMux);
  int16_t local_ads_fuel = ads_fuel;
  float local_voltage_filtered = voltage_filtered;
  float local_current_A_filtered = current_A_filtered;
  portEXIT_CRITICAL(&dataMux);

  bool fuelJustBecameValid = false;
  if (local_ads_fuel < 24500 && local_ads_fuel > 800)
  {
    raw = local_ads_fuel;
    if (!fuel_level_valid)
    {
      smoothVal = (float)raw;
      lastValue = raw;
      fuel_level_valid = true;
      fuelJustBecameValid = true;
    }
  }

  if (fuel_level_valid)
  {
    int16_t filtered;
    int delta = abs((int)raw - (int)lastValue);
    if (delta <= 5000)
    { // sample accepted
      filtered = raw;
      goodSamples++;
    }
    else
    {
      filtered = lastValue; // sample rejected, set it to previous good value
      badSamples++;
    }
    if (now - last_fuel_correction >= 15000)
    { // sample error correction
      if (goodSamples < badSamples)
      {
        filtered = raw;
      }
      goodSamples = 0;
      badSamples = 0;
      last_fuel_correction = now;
    }
    lastValue = filtered;
    smoothVal =
        0.001f * filtered +
        (1.0f - 0.001f) * smoothVal; // Exponential moving average for smoothing
    fuel_percent_f = constrain(getFuelPercent(smoothVal), 0.0f, 100.0f);
    percent = (uint8_t)lroundf(fuel_percent_f);
  }

  //-------------------- Coolant level
  coolant_level = digitalRead(coolant_level_pin);

  //================================ Read data from engine MCU
  //==============================================//
  // CAN frames (0x02 @ 50Hz, 0x05 @ 50Hz, 0x04 @ 20Hz, 0x06 @ 10Hz) are drained continuously on Core 0 by CanRxTask.
  // Front MCU is only powered in POS2 (IGN) and driving states; force 0 km/h when unpowered or timed out.
  static bool spdFilterSynced = false;
  static int16_t spdFilterPrev = 0;
  portENTER_CRITICAL(&dataMux);
  unsigned long snap_last_fast = lastFastPacketTime;
  uint16_t snap_spd_t = spd_t;
  portEXIT_CRITICAL(&dataMux);

  bool frontMcuSpeedValid = isCanActiveState(currentState) &&
                            isCanPacketFresh(now, snap_last_fast, FRONT_MCU_CAN_TIMEOUT_MS);
  int16_t spd_in = frontMcuSpeedValid ? (int16_t)constrain((int)snap_spd_t, 0, 220) : 0;

  // --------------- filter SPD ----------------
  if (!frontMcuSpeedValid)
  {
    spd = 0;
    spdFilterSynced = false;
    goodSamples2 = 0;
    badSamples2 = 0;
    last_spd_correction = now;
  }
  else if (!spdFilterSynced || lastTime == 0)
  {
    spd = spd_in;
    spdFilterPrev = spd;
    spdFilterSynced = true;
    goodSamples2 = 0;
    badSamples2 = 0;
    last_spd_correction = now;
  }
  else
  {
    if (abs(spd_in - spdFilterPrev) <= 10)
    { // sample accepted
      spd = spd_in;
      goodSamples2++;
    }
    else
    {
      spd = spdFilterPrev; // sample rejected, set it to previous good value
      badSamples2++;
    }
    if (now - last_spd_correction >= 5000)
    { // sample error correction
      if (goodSamples2 < badSamples2)
      {
        spd = spd_in;
      }
      goodSamples2 = 0;
      badSamples2 = 0;
      last_spd_correction = now;
    }
    spdFilterPrev = spd;
  }

  // `temp_out` is converted from `raw2` directly inside CanRxTask on Core 0 upon 0x06 arrival,
  // and `rpm` is zeroed atomically on Core 0 when CAN times out.
  if (!isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
  {
    spd = 0;
  }

  // Process push-start button, BLE events, sleep timers, and interactive menu state
  processPushStart(now);
  bool menuOpen = isMenuActive();
  bool menuClosedNow = consumeMenuJustClosed();
  if (menuOpen)
  {
    if (!isTonePlaying())
    {
      digitalWrite(buzzer_pin, LOW);
    }
    updateAndRenderMenu(now);
    if (consumeMenuJustClosed())
    {
      menuOpen = false;
      menuClosedNow = true;
    }
  }

  bool accHudMode = !isCanActiveState(currentState);
  bool drawNormalHud = !menuOpen && !accHudMode;
  static bool lastHudModeInit = false;
  static bool lastAccHudMode = false;
  bool hudModeChanged = !lastHudModeInit || (accHudMode != lastAccHudMode);

  static unsigned long resetLabelShownAt = 0;
  static bool resetLabelDrawn = false;

  static bool hudForceMetricsRedraw = false;
  static bool hudForceRpmRedraw = false;
  static bool hudForceFuelRedraw = false;
  static bool forceHudCacheReset = false;

  if (!menuOpen)
  {
    if (accHudMode)
    {
      if (hudModeChanged || menuClosedNow || bootScreenCleared)
      {
        if (hudModeChanged || menuClosedNow)
        {
          tv.fillScreen(0x00);
        }
        resetAccDisplayCache(hudModeChanged && (!lastHudModeInit || !lastAccHudMode));
        resetPrintTime = 0;
        resetLabelDrawn = false;
      }
      lastAccHudMode = true;
      lastHudModeInit = true;
    }
    else
    {
      if (hudModeChanged || menuClosedNow || bootScreenCleared)
      {
        if (hudModeChanged || menuClosedNow)
        {
          tv.fillScreen(0x00);
        }
        drawStaticGauge();
        resetPrintTime = 0;
        resetLabelDrawn = false;
        resetWarningsDisplayCache();
        last_spd = -1;
        last_v = -1;
        last_t = -1;
        hudForceMetricsRedraw = true;
        hudForceRpmRedraw = true;
        hudForceFuelRedraw = true;
        forceHudCacheReset = true;
      }
      lastAccHudMode = false;
      lastHudModeInit = true;
    }
  }

  // Show abnormal reset reason (if any) for 30 s once initial screen clears are done
  if (abnormalResetLabel != nullptr && last_clear >= 6)
  {
    if (resetLabelShownAt == 0)
    {
      resetLabelShownAt = (now != 0) ? now : 1;
    }
    if (now - resetLabelShownAt >= 30000)
    {
      if (drawNormalHud && resetLabelDrawn)
      {
        tv.fillRect(182, 78, 6 * 12, 8, 0x00);
      }
      resetLabelDrawn = false;
      abnormalResetLabel = nullptr;
    }
    else if (drawNormalHud && !resetLabelDrawn)
    {
      tv.setCursor(182, 78);
      tv.setTextColor(0xE0, 0x00);
      tv.print(abnormalResetLabel);
      resetLabelDrawn = true;
    }
  }

  // Clear reset message after 5 seconds
  if (drawNormalHud && resetPrintTime && now - resetPrintTime >= 5000)
  {
    tv.fillRect(WARNING_X + 40, WARNING_Y + 50, 66, 8, 0x00);
    resetPrintTime = 0;
  }

  if (fuelJustBecameValid)
  {
    hudForceFuelRedraw = true;
  }

  if (drawNormalHud && (spd != last_spd || lastTime == 0))
  {
    // Clear previous speed number area (prevents character overlap with custom fonts)
    tv.fillRect(80, 149, 85, 38, 0x00);

    tv.setFont(&FreeSansBold24pt7b);
    tv.setTextColor(0xFF);
    tv.setTextSize(1);
    char spdStr[6];
    snprintf(spdStr, sizeof(spdStr), "%d", spd);

    int16_t x1, y1;
    uint16_t w, h;
    tv.getTextBounds(spdStr, 0, 0, &x1, &y1, &w, &h);
    int xPos = 160 - w;      // Right-align against x = 160
    tv.setCursor(xPos, 184); // Baseline at y = 184
    tv.print(spdStr);

    tv.setFont(); // Reset to default font for remaining UI elements
    last_spd = spd;
  }

  // --- Display voltage & current ---
  static unsigned long lastMetricsUpdateTime = 0;
  static char last_bufV[10] = "";
  static char last_bufI[10] = "";
  static char last_bufInj[16] = "";
  if (forceHudCacheReset)
  {
    last_bufV[0] = '\0';
    last_bufI[0] = '\0';
    last_bufInj[0] = '\0';
  }
  if (drawNormalHud && (now - lastMetricsUpdateTime >= DISPLAY_METRICS_UPDATE_MS || hudForceMetricsRedraw))
  {
    // Voltage
    float volts = local_voltage_filtered;
    char bufV[10];
    snprintf(bufV, sizeof(bufV), "%5.1fV", volts);
    if (strcmp(bufV, last_bufV) != 0)
    {
      tv.setCursor(5, 40);
      tv.setTextColor(0xFF, 0x00);
      tv.print(bufV);
      strcpy(last_bufV, bufV);
    }

    // Current
    float current_d = local_current_A_filtered;
    char bufI[10];
    snprintf(bufI, sizeof(bufI), "%5.0fA", current_d);
    if (strcmp(bufI, last_bufI) != 0)
    {
      tv.setCursor(5, 55);
      tv.setTextColor(0xFF, 0x00);
      tv.print(bufI);
      strcpy(last_bufI, bufI);
    }

    // Injector Duty Cycle (%)
    char bufInj[16];
    snprintf(bufInj, sizeof(bufInj), "INJ:%4.1f%% ", live_inj_duty_cycle);
    if (strcmp(bufInj, last_bufInj) != 0)
    {
      tv.setCursor(FUEL_X + FUEL_WIDTH + 150, FUEL_Y + 20);
      tv.setTextColor(0xFF, 0x00);
      tv.print(bufInj);
      strcpy(last_bufInj, bufInj);
    }

    lastMetricsUpdateTime = now;
    hudForceMetricsRedraw = false;
  }

  // --- Fast Vacuum (PSI) Display & Open-Loop Fuel-Waste ECO Warning ---
  // Vacuum is constantly visible and NEVER disappears.
  // Flashing red "ECO" warns only when the ECU is genuinely enriching beyond closed-loop (lambda = 1.0).
  static bool eco_warning_drawn = false;
  static bool vac_drawn = false;
  static char last_bufVac[16] = "";

  if (last_clear < 6 || forceHudCacheReset)
  {
    vac_drawn = false;
    eco_warning_drawn = false;
    last_bufVac[0] = '\0';
  }

  portENTER_CRITICAL(&dataMux);
  float local_vac = vacuum_psi;
  float local_baro = baro_psi;
  bool local_map_fault = map_sensor_fault;
  unsigned long local_last_fast = lastFastPacketTime;
  unsigned long local_last_vac = lastVacPacketTime;
  unsigned long local_last_env = lastEnvPacketTime;
  unsigned long local_last_inj = lastInjPacketTime;
  int16_t local_temp = temp_out;
  uint16_t local_rpm = rpm;
  uint8_t local_th = th_switch_state;
  uint8_t local_inj = injector_state;
  float local_live_ratio = live_inj_us_per_psi;
  float local_cl_base = cl_inj_us_per_psi;
  bool local_cl_learned = cl_baseline_learned;
  portEXIT_CRITICAL(&dataMux);

  bool local_baro_valid = isBaroValid(local_baro);
  bool vac_valid = isCanActiveState(currentState) &&
                   (local_last_vac != 0) &&
                   isCanPacketFresh(now, local_last_vac, FRONT_MCU_CAN_TIMEOUT_MS) &&
                   !local_map_fault && local_baro_valid;

  // Vacuum PSI readout: constantly visible, shows "VAC: --- " if disconnected or invalid
  if (drawNormalHud)
  {
    char bufVac[16];
    if (vac_valid)
    {
      snprintf(bufVac, sizeof(bufVac), "VAC:%4.1fpsi", local_vac);
    }
    else
    {
      snprintf(bufVac, sizeof(bufVac), "VAC: ---   ");
    }
    if (strcmp(bufVac, last_bufVac) != 0 || !vac_drawn)
    {
      tv.setCursor(VACUUM_DISPLAY_X, VACUUM_DISPLAY_Y);
      tv.setTextColor(0xFF, 0x00);
      tv.print(bufVac);
      strcpy(last_bufVac, bufVac);
      vac_drawn = true;
    }
  }

  // Flashing red "ECO" warning when the warm ECU leaves Closed-Loop (lambda = 1.0):
  // Monitors the residual- & VE-normalized Injector-Opening-to-MAP ratio against the self-learned
  // closed-loop baseline (`cl_inj_us_per_psi`), falling back to WOT vacuum only while unlearned or if 0x04 is missing.
  // Both stages require continuous active enrichment before latching: visual flash after ECO_SHOW_DELAY_MS,
  // then audible buzzer after an additional (ECO_BEEP_DELAY_MS - ECO_SHOW_DELAY_MS) visual lead.
  static bool eco_warning_latched = false;
  static bool eco_beep_latched = false;
  static unsigned long eco_trigger_since_ms = 0;
  static unsigned long eco_beep_since_ms = 0;
  static unsigned long eco_flash_timer_ms = 0;
  static bool eco_flash_state = false;

  float eff_eco_thresh = getEcoWarningVacPsi(local_baro);
  float eff_eco_clear = getEcoClearVacPsi(local_baro);
  float enrich_min_map_psi = getEcoEnrichMinMapPsi(local_baro);
  float enrich_clear_map_psi = getEcoEnrichClearMapPsi(local_baro);
  float wot_assist_map_psi = getEcoWotAssistMapPsi(local_baro);
  float live_map_psi = local_baro - local_vac;
  float enrich_ratio = (local_cl_base >= CL_INJ_US_PER_PSI_MIN)
                           ? (local_live_ratio / local_cl_base)
                           : 1.0f;
  bool env_valid = isCanActiveState(currentState) &&
                   isCanPacketFresh(now, local_last_env, FRONT_MCU_TIMEOUT_MS);
  bool engine_warm_cl = env_valid &&
                        (local_temp >= ECO_MIN_TEMP_C) &&
                        (lastEngineStartTime == 0 ||
                         ((int32_t)(now - lastEngineStartTime) >= (int32_t)ECO_POST_START_GRACE_MS));
  bool inj_ratio_valid = local_cl_learned &&
                         (local_cl_base >= CL_INJ_US_PER_PSI_MIN) &&
                         isCanPacketFresh(now, local_last_inj, FRONT_MCU_CAN_TIMEOUT_MS);

  if (MAP_SENSOR_ENABLED && vac_valid && engine_warm_cl &&
      (currentState == STATE_RUNNING || local_rpm >= ENGINE_STARTED_RPM) &&
      local_rpm >= ECO_MIN_RPM && local_th == 0 && local_inj == 0)
  {
    bool triggered = false;
    bool cleared = false;
    if (inj_ratio_valid)
    {
      bool primary_enrich = (live_map_psi >= enrich_min_map_psi) &&
                            (enrich_ratio >= ECO_ENRICH_RATIO_WARN);
      bool wot_assist_enrich = (live_map_psi >= wot_assist_map_psi) &&
                               (enrich_ratio >= ECO_WOT_ASSIST_RATIO_WARN);
      triggered = primary_enrich || wot_assist_enrich;
      cleared = (live_map_psi < enrich_clear_map_psi) ||
                (enrich_ratio <= ECO_ENRICH_RATIO_CLEAR);
    }
    else
    {
      triggered = (local_vac < eff_eco_thresh);
      cleared = (local_vac >= eff_eco_clear);
    }

    constexpr unsigned long ECO_BEEP_LEAD_MS =
        (ECO_BEEP_DELAY_MS > ECO_SHOW_DELAY_MS) ? (ECO_BEEP_DELAY_MS - ECO_SHOW_DELAY_MS) : 0;

    if (triggered)
    {
      if (eco_trigger_since_ms == 0)
      {
        eco_trigger_since_ms = (now != 0) ? now : 1;
      }
      if (!eco_warning_latched &&
          ((int32_t)(now - eco_trigger_since_ms) >= (int32_t)ECO_SHOW_DELAY_MS))
      {
        eco_warning_latched = true;
      }
      if (eco_warning_latched && !eco_beep_latched)
      {
        if (eco_beep_since_ms == 0)
        {
          eco_beep_since_ms = (now != 0) ? now : 1;
        }
        if ((int32_t)(now - eco_beep_since_ms) >= (int32_t)ECO_BEEP_LEAD_MS)
        {
          eco_beep_latched = true;
        }
      }
    }
    else
    {
      // Require continuous active enrichment before escalating to visual flash or audible beep;
      // hysteresis (`cleared`) only holds warnings that have already confirmed & latched.
      eco_trigger_since_ms = 0;
      eco_beep_since_ms = 0;
      if (cleared)
      {
        eco_warning_latched = false;
        eco_beep_latched = false;
      }
    }
  }
  else
  {
    eco_trigger_since_ms = 0;
    eco_beep_since_ms = 0;
    eco_warning_latched = false;
    eco_beep_latched = false;
  }

  bool next_eco_active = eco_warning_latched;
  if (next_eco_active)
  {
    if (!eco_warning_active)
    {
      eco_flash_state = true; // Show immediately on activation edge
      eco_flash_timer_ms = now;
    }
    else if (now - eco_flash_timer_ms >= ECO_FLASH_INTERVAL_MS)
    {
      eco_flash_state = !eco_flash_state;
      eco_flash_timer_ms = now;
    }
  }
  else
  {
    eco_flash_state = false;
  }
  eco_warning_active = next_eco_active;
  eco_beep_active = eco_beep_latched;

  bool eco_should_draw = eco_warning_active && eco_flash_state;
  if (drawNormalHud && eco_should_draw != eco_warning_drawn)
  {
    if (eco_should_draw)
    {
      tv.setCursor(ECO_INDICATOR_X, ECO_INDICATOR_Y);
      tv.setTextColor(0xE0, 0x00); // Red
      tv.setTextSize(2);
      tv.print("ECO");
      tv.setTextSize(1);
      eco_warning_drawn = true;
    }
    else
    {
      tv.fillRect(ECO_INDICATOR_X, ECO_INDICATOR_Y, 38, 16, 0x00);
      eco_warning_drawn = false;
    }
  }

  // --- Display cranking amps & battery internal resistance briefly after
  // starting ---
  static float peak_crank_current = 0.0f;
  static SystemState lastStateDisplay = STATE_SLEEP;
  static unsigned long startedRunningTime = 0;
  static bool was_cranking_amps_drawn = false;

  static float resting_voltage = 13.2f;
  static bool resting_voltage_init = false;
  static float v_rest_frozen = 13.2f;
  static float v_at_peak_current = 0.0f;
  static unsigned long crankStartMs = 0;
  static float crank_r_sum = 0.0f;
  static int crank_r_count = 0;

  // Track resting voltage prior to cranking once the ADC task is producing real samples
  if (currentState != STATE_CRANKING && currentState != STATE_RUNNING)
  {
    if (last_regulator_heartbeat != 0 &&
        abs(local_current_A_filtered) < 15.0f &&
        local_voltage_filtered > 10.0f)
    {
      if (!resting_voltage_init)
      {
        resting_voltage = local_voltage_filtered;
        resting_voltage_init = true;
      }
      else
      {
        resting_voltage =
            0.05f * local_voltage_filtered + 0.95f * resting_voltage;
      }
    }
  }

  if (currentState == STATE_CRANKING && lastStateDisplay != STATE_CRANKING)
  {
    peak_crank_current = 0.0f;
    v_rest_frozen =
        resting_voltage_init ? resting_voltage : local_voltage_filtered;
    v_at_peak_current = local_voltage_filtered;
    crankStartMs = now;
    crank_r_sum = 0.0f;
    crank_r_count = 0;
  }
  if (currentState == STATE_CRANKING)
  {
    if (local_current_A_filtered < peak_crank_current)
    {
      peak_crank_current = local_current_A_filtered;
      v_at_peak_current = local_voltage_filtered;
    }

    // Accumulate internal resistance samples during heavy steady discharge (> 30A, past 100ms inrush EMA skew)
    float discharge_current = -local_current_A_filtered;
    if ((now - crankStartMs >= 100UL) && discharge_current > 30.0f)
    {
      float v_drop = v_rest_frozen - local_voltage_filtered;
      if (v_drop > 0.05f)
      {
        float r_inst_mOhm = (v_drop / discharge_current) * 1000.0f;
        if (r_inst_mOhm >= 0.5f && r_inst_mOhm <= 100.0f)
        {
          crank_r_sum += r_inst_mOhm;
          crank_r_count++;
        }
      }
    }
  }

  if (currentState == STATE_RUNNING && lastStateDisplay == STATE_CRANKING)
  {
    startedRunningTime = (now != 0) ? now : 1;

    // Calculate this crank event's average internal resistance
    float r_event = 0.0f;
    if (crank_r_count > 0)
    {
      r_event = crank_r_sum / (float)crank_r_count;
    }
    else if (peak_crank_current < -30.0f)
    {
      float v_drop = v_rest_frozen - v_at_peak_current;
      if (v_drop > 0.05f)
      {
        r_event = (v_drop / (-peak_crank_current)) * 1000.0f;
      }
    }

    // Compound over time using Exponential Moving Average across crank events
    if (r_event >= 0.5f && r_event <= 100.0f)
    {
      if (compounded_r_int < 0.5f || isnan(compounded_r_int) ||
          isinf(compounded_r_int) || compounded_r_int > 100.0f)
      {
        compounded_r_int = r_event;
      }
      else
      {
        compounded_r_int = 0.30f * r_event + 0.70f * compounded_r_int;
      }

      // Preferences write removed, saved in enterPowerDownSleep()
    }
  }

  static uint32_t lastProcessedStarterSeq = 0;
  static StarterCrankResult latestStarterForDisplay = {};
  static bool hasStarterForDisplay = false;
  static bool was_starter_metrics_drawn = false;

  StarterCrankResult starterSnap;
  portENTER_CRITICAL(&dataMux);
  starterSnap = lastStarterResult;
  portEXIT_CRITICAL(&dataMux);

  if (currentState == STATE_CRANKING)
  {
    activeStarterAlert = STARTER_OK;
    hasStarterForDisplay = false;
  }

  if (starterSnap.seq != lastProcessedStarterSeq)
  {
    lastProcessedStarterSeq = starterSnap.seq;
    evaluateStarterHealth(starterSnap, now);
    latestStarterForDisplay = starterSnap;
    hasStarterForDisplay = (starterSnap.outcome == CRANK_OUTCOME_SUCCESS);
  }

  bool show_crank_amps =
      (currentState == STATE_RUNNING && startedRunningTime != 0 &&
       (now - startedRunningTime < 5000));

  if (forceHudCacheReset)
  {
    was_cranking_amps_drawn = false;
    was_starter_metrics_drawn = false;
  }

  if (drawNormalHud && show_crank_amps)
  {
    if (!was_cranking_amps_drawn)
    {
      tv.setCursor(5, 70);
      tv.setTextColor(0xFF, 0x00);
      char bufCA[24];
      float ca_val = (peak_crank_current < 0.0f) ? -peak_crank_current : 0.0f;
      if (compounded_r_int > 0.1f)
      {
        snprintf(bufCA, sizeof(bufCA), "CRK %4.0fA %4.1fm", ca_val,
                 compounded_r_int);
      }
      else
      {
        snprintf(bufCA, sizeof(bufCA), "CRK %4.0fA", ca_val);
      }
      tv.print(bufCA);
      was_cranking_amps_drawn = true;
    }
  }
  else if (drawNormalHud && was_cranking_amps_drawn)
  {
    tv.fillRect(5, 70, 96, 8, 0x00);
    was_cranking_amps_drawn = false;
  }

  if (drawNormalHud && show_crank_amps && hasStarterForDisplay)
  {
    if (!was_starter_metrics_drawn)
    {
      char bufStr[24];
      uint8_t str_color = 0xFF; // White while learning
      bool base_ready = (starter_base_samples >= STARTER_LEARN_MIN_STARTS);
      if (starter_fault_code != STARTER_OK)
      {
        str_color = 0xE0; // Red on fault
      }
      else if (base_ready)
      {
        str_color = 0x1C; // Green when learned & healthy
      }

      if (latestStarterForDisplay.valid_r_eff)
      {
        if (!base_ready)
        {
          snprintf(bufStr, sizeof(bufStr), "STR %3.0fm L%u/%u",
                   latestStarterForDisplay.r_eff_mohm,
                   (unsigned)starter_base_samples,
                   (unsigned)STARTER_LEARN_MIN_STARTS);
        }
        else
        {
          snprintf(bufStr, sizeof(bufStr), "STR %3.0fm %3ums",
                   latestStarterForDisplay.r_eff_mohm,
                   (unsigned)latestStarterForDisplay.engage_latency_ms);
        }
      }
      else
      {
        snprintf(bufStr, sizeof(bufStr), "STR %3ums",
                 (unsigned)latestStarterForDisplay.engage_latency_ms);
      }

      tv.setCursor(5, 80);
      tv.setTextColor(str_color, 0x00);
      tv.print(bufStr);
      was_starter_metrics_drawn = true;
    }
  }
  else if (drawNormalHud && was_starter_metrics_drawn)
  {
    tv.fillRect(5, 80, 102, 8, 0x00);
    was_starter_metrics_drawn = false;
  }

  lastStateDisplay = currentState;

  // display rpm
  int current_rpm = (int)rpm;
  static int last_drawn_rpm = -1;
  static unsigned long lastRpmUpdateTime = 0;
  if (forceHudCacheReset)
  {
    last_drawn_rpm = -1;
  }
  if (drawNormalHud && (now - lastRpmUpdateTime >= RPM_UPDATE_INTERVAL_MS || hudForceRpmRedraw))
  {
    if (current_rpm != last_drawn_rpm)
    {

      tv.setCursor(FUEL_X + FUEL_WIDTH + 150, FUEL_Y + 60);
      tv.setTextColor(0xFF, 0x00);
      tv.setTextSize(2);
      char rpmStr[6];
      snprintf(rpmStr, sizeof(rpmStr), "%5d", current_rpm);
      tv.print(rpmStr);
      tv.setTextSize(1);
      last_drawn_rpm = current_rpm;
    }
    lastRpmUpdateTime = now;
    hudForceRpmRedraw = false;
  }

  // =========================== Fuel Calculations & Dynamic Display ============================
  static float last_inst_val = 0.0f;
  static bool last_is_moving = false;
  static float last_avg_l_100km = 0.0f;

  bool doFuelCompute = (lastTime == 0) || (now - lastTime >= FUEL_UPDATE_INTERVAL_MS);
  if (doFuelCompute)
  {

    // --- Fuel Consumption Calculations ---
    // First pass after boot: lastTime == 0 would make elapsed = whole uptime
    float elapsed_sec = (lastTime == 0) ? (FUEL_UPDATE_INTERVAL_MS / 1000.0f)
                                        : ((now - lastTime) / 1000.0f);
    if (elapsed_sec <= 0.0f)
      elapsed_sec = 1.0f;

    // Atomically fetch and reset cumulative CAN 0x02/0x04 counters from Core 0 (lossless)
    portENTER_CRITICAL(&dataMux);
    uint32_t interval_inj_time_us = accumulated_inj_time_us;
    uint32_t interval_inj_pulses = accumulated_inj_pulses;
    uint32_t interval_spd_pulses = spd_delta_pulses;
    float interval_dfco_saved_us = accumulated_dfco_saved_us;
    uint32_t interval_auto_stop_ms = accumulated_auto_stop_ms;
    float interval_eco_crank_net_us = accumulated_eco_crank_net_us;
    accumulated_inj_time_us = 0;
    accumulated_inj_pulses = 0;
    spd_delta_pulses = 0;
    accumulated_dfco_saved_us = 0.0f;
    accumulated_auto_stop_ms = 0;
    accumulated_eco_crank_net_us = 0.0f;
    portEXIT_CRITICAL(&dataMux);

    // --- Dead-time compensation ---
    // Injector dead-time is the solenoid opening delay where no fuel flows.
    // It varies with battery voltage: lower voltage = longer dead-time.
    float dead_time_us = getInjectorDeadTime(local_voltage_filtered);

    // Subtract dead-time from each physical pulse received (one injector)
    float corrected_inj_us = (float)interval_inj_time_us -
                             ((float)interval_inj_pulses * dead_time_us);
    if (corrected_inj_us < 0.0f)
      corrected_inj_us = 0.0f;

    // Total flow factor across all injectors (liters per microsecond of single-injector net open time)
    constexpr double INJ_LITERS_PER_US_ALL =
        ((double)INJECTOR_FLOW_RATE_CC_MIN / 60.0 / 1000.0 / 1000000.0) *
        (double)NUM_INJECTORS;

    // Fuel consumed during the interval (in liters)
    double interval_fuel_liters = (double)corrected_inj_us * INJ_LITERS_PER_US_ALL;
    float fuel_consumed_liters = (float)interval_fuel_liters;

    total_fuel_liters += interval_fuel_liters;
    session_fuel_liters += interval_fuel_liters;

    // Net fuel saved (integrated at 50 Hz / 20 Hz on Core 0):
    // 1. DFCO: closed-throttle net pulse scaled by live MAP across every 20 ms 0x02 frame
    // 2. Auto Start-Stop: warm-idle rate over exact eco-cut duration minus eco-restart cranking fuel
    double dfco_saved_liters = (double)interval_dfco_saved_us * INJ_LITERS_PER_US_ALL;
    double auto_stop_saved_liters =
        ((double)measured_idle_l_per_hr / 3600.0) * ((double)interval_auto_stop_ms * 0.001);
    double eco_crank_used_liters =
        (double)interval_eco_crank_net_us * INJ_LITERS_PER_US_ALL;

    total_fuel_saved_liters += dfco_saved_liters + auto_stop_saved_liters - eco_crank_used_liters;
    if (total_fuel_saved_liters < 0.0)
    {
      total_fuel_saved_liters = 0.0;
    }

    float speed_val = (float)spd;
    // Standard automotive threshold: calculate L/100km only when moving >= 3 km/h
    bool is_moving = (speed_val >= 3.0f);

    // Update trip distance from cumulative speed sensor pulses (lossless, exact)
    // Fall back to speed integration if pulse delta was delayed/zeroed across intervals while moving
    float interval_dist_km = (float)interval_spd_pulses / PULSES_PER_KM_F;
    float dist_increment_km = (interval_dist_km > 0.00001f)
                                  ? interval_dist_km
                                  : (is_moving ? ((speed_val / 3600.0f) * elapsed_sec) : 0.0f);
    total_distance_km += dist_increment_km;
    session_distance_km += dist_increment_km;

    // Calculate instant consumption
    float inst_val;
    if (is_moving)
    {
      float dist_for_calc = (dist_increment_km > 0.0001f)
                                ? dist_increment_km
                                : ((speed_val / 3600.0f) * elapsed_sec);
      // inst_val in L/100km, clamped to 99.9 to prevent text overflow
      inst_val = (fuel_consumed_liters / dist_for_calc) * 100.0f;
      if (inst_val > 99.9f)
        inst_val = 99.9f;
    }
    else
    {
      // stationary consumption in L/h
      inst_val = (fuel_consumed_liters / elapsed_sec) * 3600.0f;

      // Learn steady warm-idle consumption (skip 5s after start to exclude after-start enrichment)
      if (currentState == STATE_RUNNING &&
          isCanPacketFresh(now, local_last_fast, FRONT_MCU_CAN_TIMEOUT_MS) &&
          isCanPacketFresh(now, local_last_env, FRONT_MCU_TIMEOUT_MS) &&
          isCanPacketFresh(now, local_last_inj, FRONT_MCU_CAN_TIMEOUT_MS) &&
          local_inj == 0 && local_th == 1 &&
          local_temp >= AUTO_STOP_MIN_TEMP_C &&
          local_rpm >= VAC_LEAK_MIN_RPM && local_rpm <= VAC_LEAK_MAX_RPM &&
          (lastEngineStartTime == 0 || (now - lastEngineStartTime >= 5000UL)) &&
          inst_val >= 0.3f && inst_val <= 3.0f)
      {
        measured_idle_l_per_hr = 0.02f * inst_val + 0.98f * measured_idle_l_per_hr; // ~50 s time constant
      }
    }

    // Calculate current drive (session) average consumption in L/100km (clamped to 99.9 to prevent overflow)
    float avg_l_100km = (session_distance_km > 0.001)
                            ? (float)((session_fuel_liters / session_distance_km) * 100.0)
                            : 0.0f;
    if (avg_l_100km > 99.9f)
      avg_l_100km = 99.9f;

    last_inst_val = inst_val;
    last_is_moving = is_moving;
    last_avg_l_100km = avg_l_100km;
    lastTime = (now != 0) ? now : 1;
  }

  static int last_temp_disp = -1;
  static int last_fuel_disp = -1;
  if (last_clear < 6 || forceHudCacheReset)
  {
    last_temp_disp = -1;
    last_fuel_disp = -1;
  }
  forceHudCacheReset = false;

  if (session_distance_km <= 0.001)
  {
    last_avg_l_100km = 0.0f;
  }

  if (drawNormalHud && (doFuelCompute || hudForceFuelRedraw))
  {
    int16_t fill = fuel_level_valid
                       ? (int16_t)map(percent, 0, 100, 0, FUEL_HEIGHT - 4)
                       : 0; // ----------for fuel gauge
    fill = constrain(fill, 0, FUEL_HEIGHT - 4);
    int16_t v = FUEL_HEIGHT - 2 + FUEL_Y - fill;
    uint8_t fuel_color = (percent <= LOW_FUEL_LEVEL) ? 0xE0 : 0xFF;
    int fuel_disp_key = fuel_level_valid ? (int)percent : -2; // -2 = "---" until first valid fuel sample
    if (last_v != v || last_fuel_disp != fuel_disp_key || last_v == -1)
    {
      tv.fillRect(FUEL_X + 2, FUEL_Y + 2, FUEL_WIDTH - 4, v - (FUEL_Y + 2),
                  0x00);
      tv.fillRect(FUEL_X + 2, v, FUEL_WIDTH - 4, fill, fuel_color);
      tv.setCursor(FUEL_X, FUEL_Y - 10);
      tv.setTextColor(
          0xFF,
          0x00); // White text on black background to erase old digits cleanly
      char buf[4];
      if (fuel_level_valid)
      {
        snprintf(buf, sizeof(buf), "%3u", (unsigned)percent);
      }
      else
      {
        snprintf(buf, sizeof(buf), "---");
      }
      tv.print(buf);
      last_fuel_disp = fuel_disp_key;
    }

    //--------------------------------------------------------------------------
    bool temp_valid = isCanActiveState(currentState) &&
                      isCanPacketFresh(now, local_last_env, FRONT_MCU_TIMEOUT_MS);
    int effective_temp = temp_valid ? local_temp : 40;
    int16_t fill2 = (int16_t)map(effective_temp, 40, 120, 0, TEMP_HEIGHT); // ----------for temp gauge
    int tick_y = 0;
    fill2 = constrain(fill2, 0, TEMP_HEIGHT);
    int16_t t = TEMP_HEIGHT + TEMP_Y - fill2;
    int disp_key = temp_valid ? local_temp : -2; // -2 = "---" while Front MCU is unpowered/offline
    if (last_t != t || last_temp_disp != disp_key || last_t == -1)
    {
      if (last_t >= 0)
      {
        // Erase previous needle only
        tv.fillRect(TEMP_X - 5, last_t - 2, TEMP_VALUE_TICK_WIDTH,
                    TEMP_VALUE_TICK_HEIGHT, 0x00);
      }
      tv.drawFastVLine(TEMP_X, TEMP_Y, TEMP_HEIGHT, 0xFF);
      for (int i = 0; i <= 100; i += 25) //---------- draw ticks
      {
        tick_y = TEMP_Y + i;
        tv.fillRect(TEMP_X - 2, tick_y, TEMP_TICKS_WIDTH, TEMP_TICKS_HEIGHT,
                    0xFF);
      }
      if (temp_valid)
      {
        // draw temp_value tick only when Front MCU temperature signal is live
        tv.fillRect(TEMP_X - 5, t - 2, TEMP_VALUE_TICK_WIDTH,
                    TEMP_VALUE_TICK_HEIGHT, 0xE0);
      }

      // Display digital temperature readout on top of temp gauge ("---" when Front MCU unpowered)
      tv.setCursor(TEMP_X - 8, TEMP_Y - 10);
      uint8_t temp_color = (temp_valid && local_temp >= OVERHEAT_TEMP_C) ? 0xE0 : 0xFF;
      tv.setTextColor(temp_color, 0x00);
      char bufTemp[4];
      if (temp_valid)
      {
        snprintf(bufTemp, sizeof(bufTemp), "%3d", local_temp);
      }
      else
      {
        snprintf(bufTemp, sizeof(bufTemp), "---");
      }
      tv.print(bufTemp);
      last_temp_disp = disp_key;
    }

    // Render fuel and distance metrics to screen
    tv.setTextSize(2);
    tv.setTextColor(0xFF, 0x00);
    char bufInst[20];
    if (last_is_moving)
    {
      snprintf(bufInst, sizeof(bufInst), "%4.1f L/100km", last_inst_val);
    }
    else
    {
      snprintf(bufInst, sizeof(bufInst), "%4.1f L/h", last_inst_val);
    }
    tv.fillRect(90, 210, 160, 16, 0x00); // Clear previous instant readout
    tv.setCursor(90, 210);
    tv.print(bufInst);
    tv.setTextSize(1);

    char bufAvg[20];
    snprintf(bufAvg, sizeof(bufAvg), "AVG:%5.1f L/100km", last_avg_l_100km);
    tv.fillRect(FUEL_X + FUEL_WIDTH + 5, FUEL_Y, 120, 8,
                0x00); // Clear previous AVG readout
    tv.setCursor(FUEL_X + FUEL_WIDTH + 5, FUEL_Y);
    tv.setTextColor(0xFF, 0x00);
    tv.print(bufAvg);

    char bufTrip[20];
    snprintf(bufTrip, sizeof(bufTrip), "TRIP:%6.1f km", total_distance_km);
    tv.fillRect(FUEL_X + FUEL_WIDTH + 5, FUEL_Y + 20, 120, 8,
                0x00); // Clear previous TRIP readout
    tv.setCursor(FUEL_X + FUEL_WIDTH + 5, FUEL_Y + 20);
    tv.setTextColor(0xFF, 0x00);
    tv.print(bufTrip);

    char bufUsed[20];
    snprintf(bufUsed, sizeof(bufUsed), "USED:%5.1f L",
             total_fuel_liters);
    tv.fillRect(FUEL_X + FUEL_WIDTH + 5, FUEL_Y + 40, 120, 8,
                0x00); // Clear previous USED readout
    tv.setCursor(FUEL_X + FUEL_WIDTH + 5, FUEL_Y + 40);
    tv.setTextColor(0xFF, 0x00);
    tv.print(bufUsed);

    char bufSaved[16];
    if (total_fuel_saved_liters < 1.0)
    {
      snprintf(bufSaved, sizeof(bufSaved), "SAVED:%5.3f L",
               total_fuel_saved_liters);
    }
    else if (total_fuel_saved_liters < 100.0)
    {
      snprintf(bufSaved, sizeof(bufSaved), "SAVED:%5.2f L",
               total_fuel_saved_liters);
    }
    else if (total_fuel_saved_liters < 1000.0)
    {
      snprintf(bufSaved, sizeof(bufSaved), "SAVED:%5.1f L",
               total_fuel_saved_liters);
    }
    else
    {
      snprintf(bufSaved, sizeof(bufSaved), "SAVED:%5.0f L",
               total_fuel_saved_liters);
    }
    tv.fillRect(FUEL_X + FUEL_WIDTH + 130, FUEL_Y, 80, 8, 0x00); // Clear previous SAVED readout
    tv.setCursor(FUEL_X + FUEL_WIDTH + 130, FUEL_Y);
    tv.setTextColor(0xFF, 0x00);
    tv.print(bufSaved);

    char bufRem[20];
    if (fuel_level_valid)
    {
      float rem_fuel_l = (fuel_percent_f / 100.0f) * FUEL_TANK_CAPACITY_LITERS;

      // Use current session average immediately once plausible (3..25 L/100km);
      // fall back to last known / default baseline before the car starts moving.
      float eff_l_100km = (last_known_avg_l_100km >= 3.0f && last_known_avg_l_100km <= 25.0f)
                              ? last_known_avg_l_100km
                              : DEFAULT_CONSUMPTION_L_100KM;

      if (last_avg_l_100km >= 3.0f && last_avg_l_100km <= 25.0f)
      {
        eff_l_100km = last_avg_l_100km;
        last_known_avg_l_100km = last_avg_l_100km;
      }

      float rem_km = (rem_fuel_l / eff_l_100km) * 100.0f;
      rem_km = constrain(rem_km, 0.0f, 999.0f);
      snprintf(bufRem, sizeof(bufRem), "REM:%4.0fkm", rem_km);
    }
    else
    {
      snprintf(bufRem, sizeof(bufRem), "REM:---km");
    }
    tv.fillRect(FUEL_X + FUEL_WIDTH + 150, FUEL_Y + 40, 60, 8,
                0x00); // Clear previous REM readout
    tv.setCursor(FUEL_X + FUEL_WIDTH + 150, FUEL_Y + 40);
    tv.setTextColor(0xFF, 0x00);
    tv.print(bufRem);

    last_v = v;
    last_t = t;
    hudForceFuelRedraw = false;
  }
  if (drawNormalHud)
  {
    warnings(now);
  }
  else if (!menuOpen && accHudMode)
  {
    renderAccDisplay(now, local_voltage_filtered, local_current_A_filtered,
                     fuel_percent_f, abnormalResetLabel);
  }

  // Mirror RUNNING state into reset-surviving RTC memory for crash recovery in setup()
  if (currentState == STATE_RUNNING)
  {
    rtc_run_marker = RTC_RUN_MARKER_MAGIC;
    rtc_run_marker_inv = ~RTC_RUN_MARKER_MAGIC;
  }
  else if (rtc_run_marker != 0)
  {
    rtc_run_marker = 0;
    rtc_run_marker_inv = 0;
  }

  esp_task_wdt_reset();
}
