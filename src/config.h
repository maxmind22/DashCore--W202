#pragma once

#include <Arduino.h>

// --- PUSH START PIN DEFINITIONS ---
#define PIN_RELAY_ACC 16        // Terminal 15R (Accessory)
#define PIN_RELAY_IGN 26        // Terminal 15 (POS2/Ignition)
#define PIN_RELAY_START 13      // Terminal 50 (Starter)
#define PIN_BTN_START 33        // Push Button (Active Low, Pull-Up, RTC-capable)
#define PIN_INPUT_BRAKE 36      // Brake Light Sensor (Active High, Opto-isolated, Input-only)
#define PIN_WAKE_UNLOCK 35      // Unlock Pulse Input (Active Low, Opto-isolated, RTC Input-only)
#define PIN_5V_GATE 27          // Controls the 5V Relay (via ULN2003)
#define PIN_3V3_DIGITAL_GATE 17 // Directly powers ADS1115 VDD, I2C pull-ups, and IR2110 VDD (~1-3mA)
#define PIN_RELAY_LOCK 32       // Controls the vehicle lock relay (Active High)
#define buzzer_pin 4
#define coolant_level_pin 34
#define FIELD_PIN 12
#define field_relay_pin 14
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// --- CAN BUS (ESP32 internal TWAI controller + SN65HVD230 3.3V transceiver) ---
// Reuses the former MCP2515 SPI wires: old MOSI (23) -> CTX, old MISO (19) <- CRX.
// Avoid GPIO5 for CTX: it is a strapping pin that toggles during boot and would glitch the bus.
#define PIN_CAN_TX 23           // ESP32 TX -> SN65HVD230 "CTX" / D (pin 1)
#define PIN_CAN_RX 19           // ESP32 RX <- SN65HVD230 "CRX" / R (pin 4)
#define PIN_CAN_RS 18           // ESP32 GPIO 18 -> SN65HVD230 "RS" (pin 8): INPUT (High-Z) = Slope Control, OUTPUT HIGH = Standby
#define CAN_RX_QUEUE_LEN 32     // Driver RX queue (frames); MCP2515 only had 2 HW buffers
#define CAN_TX_QUEUE_LEN 4      // Driver TX queue (frames)
#define CAN_RX_DRAIN_MAX 32     // Drain full TWAI RX queue down to the freshest sample
#define CAN_STALE_REINIT_MS 2000 // No RX for this long in POS2/driving -> link considered stale
#define CAN_REINIT_INTERVAL_MS 1000 // Re-init rate when controller is BUS_OFF/STOPPED (real fault)
#define CAN_STALE_REINIT_INTERVAL_MS 5000 // Fallback re-init rate if link stays silent in POS2/driving
#define CAN_02_INTERVAL_MS 20UL           // Front MCU 50 Hz 0x02 nominal transmit period
#define CAN_05_INTERVAL_MS 20UL           // Front MCU 50 Hz 0x05 nominal transmit period
#define CAN_06_INTERVAL_MS 100UL          // Front MCU 10 Hz 0x06 nominal transmit period
#define CAN_02_MAX_INTEGRATION_DT_MS 200UL // Max dt integrated across dropped 0x02 frames
#define CAN_05_MAX_RATE_DT_MS 250UL        // Max dt across dropped 0x05 frames for dMAP/dt
#define CAN_SEQ_MAX_GAP 60U                // Max forward uint8_t sequence jump counted as dropped frames
#define FRONT_MCU_RESET_HOLD_MS 30000UL    // Hold "FRONT MCU RESET" HUD alert for 30 s

// --- Alternator Regulator Constants ---
// NOTE: The 4S LiFePO4 start battery has NO BMS (no charge/discharge FET disconnect).
// This software regulator + field safety relay is the sole OV/OC protection for the cells.
#define REGULATOR_V_TARGET 13.60f           // LiFePO4 safe full absorption voltage (3.40V/cell)
#define REGULATOR_I_LIMIT 20.00f            // Maximum continuous battery charging current (A)
#define REGULATOR_I_LIMIT_REGEN 28.00f             // Boosted battery charge ceiling (A) during DFCO decel (A/C OFF, >= 1400 RPM)
#define REGULATOR_REGEN_MIN_RPM 1400               // Min RPM for DFCO regen boost (ensures strong alternator cooling fan airflow)
#define REGULATOR_OC_BOOST_THRESHOLD_REGEN_A 32.0f // Dynamic OC pullback threshold during DFCO regen (+4A above 28A, 8A span to 40A trip)
#define REGULATOR_V_PWM_CUT 13.95f          // Early immediate software PWM cut ceiling before 14.00V
#define REGULATOR_V_EMERGENCY 14.15f        // Emergency hardware cut threshold (V)
#define REGULATOR_V_EMERGENCY_HARD 14.40f   // Fast hardware-fault cut threshold (V) for shorted field MOSFET / runaway
#define REGULATOR_RELAY_COOLDOWN_MS 5000    // Latch duration to prevent relay chatter (ms)
#define REGULATOR_RELAY_RESET_V 13.80f      // Relay re-engages below 13.80V (above LiFePO4 resting/13.60V target)
#define REGULATOR_EMERGENCY_OV_MS 120UL     // Continuous >= 14.15V duration (ms) to latch emergency field relay
#define REGULATOR_EMERGENCY_OV_HARD_MS 35UL // Continuous >= 14.40V duration (ms) for fast hardware-fault relay trip
#define REGULATOR_EMERGENCY_OC_MS 250UL     // Continuous > 40.0A duration (ms) to latch emergency relay (allows dynamic pullback + rotor decay)
#define REGULATOR_EMERGENCY_OV_MIN_SAMPLES 3      // Minimum valid ADC samples for >= 14.20V OV trip
#define REGULATOR_EMERGENCY_OV_HARD_MIN_SAMPLES 2 // Minimum valid ADC samples for >= 14.60V hard OV trip
#define REGULATOR_EMERGENCY_OC_MIN_SAMPLES 3 // Minimum valid ADC samples for OC trip
#define REGULATOR_SENSOR_ERROR_SAMPLES 12   // Minimum consecutive failed ADC loops before asserting sensor_error
#define REGULATOR_SENSOR_ERROR_MS 300UL     // Minimum continuous ADC failure duration (ms) before asserting sensor_error & opening field relay
#define REGULATOR_FAIL_LOCKOUT_COUNT 3      // Protection failure events within the window to latch field off until restart
#define REGULATOR_FAIL_LOCKOUT_WINDOW_MS 15000UL // Sliding window for repeated-failure lockout (ms)
#define REGULATOR_RAMP_UP_PER_SEC 350.0f    // Soft-start slew rate (~2.9s for 0 -> 100% PWM)
#define REGULATOR_RAMP_DOWN_PER_SEC 500.0f  // Smooth baseline ramp-down rate <= 25A & <= 13.72V (prevents current/voltage plunge)
#define REGULATOR_RAMP_DOWN_MAX_PER_SEC 2200.0f // Peak dynamic downward slew rate during large overcurrent (smooth arrest, no step cut)
#define REGULATOR_OC_BOOST_THRESHOLD_A 25.0f    // Current (A) above which dynamic overcurrent pullback & faster ramp-down engage
#define REGULATOR_OC_BOOST_SPAN_A 15.0f         // Overshoot span above boost threshold (25A -> 40A) to reach full dynamic response
#define REGULATOR_OC_KP_BOOST_MAX 35.0f         // Additional progressive proportional pullback above 25A (counts/A at full scale)
#define REGULATOR_OC_KI_BOOST_MAX 28.0f         // Additional integral unwind gain above 25A (counts/(A·s) at full scale)
#define REGULATOR_OV_RAMP_DOWN_MAX_PER_SEC 15000.0f // Peak dynamic downward slew during OV guard (arrests rotor flux before 13.95V)
#define REGULATOR_OV_DV_ARM_V 13.68f                // Arm rising dV/dt lead just above 13.60V target
#define REGULATOR_OV_GUARD_THRESHOLD_V 13.75f       // Fast median-filtered voltage (V) above which OV ceiling trim engages
#define REGULATOR_OV_GUARD_SPAN_V 0.20f             // Overshoot span above guard threshold (13.75V -> 13.95V) for full OV trim & ramp-down boost
#define REGULATOR_OV_GUARD_KP_BASE 1500.0f          // Immediate linear proportional PWM trim above 13.75V (counts/V)
#define REGULATOR_OV_GUARD_KP_BOOST 3500.0f         // Progressive proportional boost up to 5000 counts/V at 13.95V
#define REGULATOR_OV_GUARD_KI_UNWIND 1500.0f        // Active inner integrator unwind rate above 13.75V (counts/(V·s))
#define REGULATOR_OV_KD_BOOST 55.0f                 // Rising dV/dt lead gain (counts/(V/s)), gated above 13.68V
#define REGULATOR_OV_DV_DEADBAND_V_S 1.0f           // Rising dV/dt deadband (V/s) above OV arm threshold
#define REGULATOR_OV_DV_SPAN_V_S 4.0f               // Rising dV/dt span (V/s) above deadband for full OV ramp-down boost
#define REGULATOR_OV_EMERG_UNWIND_PER_S 1500.0f     // Fast inner integrator unwind rate (PWM counts/s) during >= 13.95V PWM cut
#define REGULATOR_UV_RAMP_UP_MAX_PER_SEC 1000.0f    // Faster upward slew on heavy load turn-on (guarded on active battery discharge)
#define REGULATOR_UV_RAMP_THRESHOLD_V 13.45f        // Voltage (V) below which load-step upward slew boost can engage
#define REGULATOR_UV_RAMP_SPAN_V 0.45f              // Undervoltage span (13.45V -> 13.00V) for full voltage scale
#define REGULATOR_UV_RAMP_DISCHARGE_A -2.0f         // Require active battery discharge (< -2A) so soft-start charging stays at 350/s
#define REGULATOR_UV_RAMP_DISCHARGE_SPAN_A 10.0f    // Discharge current span (-2A -> -12A) for full current scale
#define REGULATOR_UV_RAMP_MIN_PWM 100.0f            // Require established excitation before boosting ramp-up (preserves cold soft-start)
#define FUEL_ADC_INTERVAL_US 100000UL       // Fuel sender ADC read interval (100ms)

// --- MAP / Vacuum Sensor Feature Toggle & Atmospheric Load Model ---
// Set to true to enable load-aware alternator cutoff, manifold vacuum HUD warnings,
// and vacuum-dependent intake/fuel diagnostics.
#define MAP_SENSOR_ENABLED true

extern RTC_DATA_ATTR volatile float baro_psi;
inline bool isBaroValid(float b = baro_psi) {
  return (b >= 8.0f && b <= 16.5f);
}

// --- Load-Aware Alternator De-Excitation (Vacuum Threshold) ---
// Engages whenever manifold vacuum drops below 3.0 psi (~80% load) and disengages when vacuum
// recovers above hysteresis threshold (>= 3.5 psi). With A/C OFF, the alternator field
// is cut (0 PWM) for minimum engine drag. With A/C ON, battery charge current is capped
// at REGULATOR_I_LIMIT_AC_LOAD (0.0A) so the alternator covers A/C loads without draining the battery.
#define REGULATOR_LOAD_CUTOFF_VAC_PSI   3.0f // Manifold vacuum < 3.0 psi: engage high-load reduction
#define REGULATOR_LOAD_REENGAGE_VAC_PSI 3.5f // Manifold vacuum >= 3.5 psi: re-engage normal charging (0.5 psi hysteresis)
#define REGULATOR_V_CUTOFF_FLOOR 12.60f      // Safety floor: abort load reduction if battery drops below 12.60V
#define REGULATOR_V_CUTOFF_RESUME 12.85f     // Hysteresis ceiling: require >= 12.85V to engage load reduction
#define REGULATOR_LOAD_MIN_TEMP_C 60         // Minimum coolant temp (°C) before allowing load-based alternator de-excitation
#define REGULATOR_I_LIMIT_AC_LOAD 0.0f       // Battery charge current ceiling (A) under high load when A/C is ON (0A = supply loads, no battery charge/drain)

// --- Alternator Regulator Calibration ---
#define CURRENT_SENSOR_OFFSET_MV 2495.44f  // FS500E2T zero-current offset (calibrated from 2500.0 nominal)
#define CURRENT_SENSOR_MV_PER_A  4.0f      // FS500E2T sensitivity (mV per Amp)
#define VOLTAGE_EMA_ALPHA        0.75f     // Voltage EMA coefficient (~5ms tau @ ~7ms 860SPS loop)
#define CURRENT_EMA_ALPHA        0.40f     // Current EMA coefficient (~14ms tau @ ~7ms 860SPS loop)

// --- Cascaded Outer Slow Voltage Loop (sets I_cmd -> 0A at 13.60V) ---
#define REGULATOR_V_CHG_TAU_S      0.75f  // Heavy dt-invariant LPF time constant (s) for <= 13.60V cruise voltage tracking
#define REGULATOR_V_CHG_OV_TAU_S   0.06f  // Fast symmetric tracking time constant (s) above 13.60V target
#define REGULATOR_DV_DT_TAU_S      0.025f // dt-invariant 25ms LPF time constant (s) for dV/dt lead
#define REGULATOR_CV_KP_A_PER_V    60.0f  // Outer CV proportional gain (A per Volt error)
#define REGULATOR_CV_KI_A_PER_VS   25.0f  // Outer CV integral gain (A per Volt·second error)
#define REGULATOR_CV_I_CMD_MIN     -4.0f  // Lower bound on outer current command (A): cancels Hall zero-offset drift & settles cleanly to 13.60V

// --- Fast Inner Current PI Gains (tuned for ~17ms loop / ~20 PWM counts per Amp plant response) ---
#define PID_KP_CURRENT   22.0f   // Smooth baseline PWM counts per Amp error (<= 25A)
#define PID_KI_CURRENT   22.0f   // Baseline PWM counts per Amp·second error (<= 25A); PI zero ~1 rad/s, ~1.7s settle to I_LIMIT

// --- Threshold Constants ---
#define OVERSPEED_KMH 58
#define OVERHEAT_TEMP_C 99
#define ENGINE_STARTED_RPM 400
#define ENGINE_SPINDOWN_RPM_THRESHOLD 50
constexpr unsigned long MIN_CRANK_TIME_MS = 600;           // Blind crank duration to ignore RPM spikes
constexpr unsigned long ENGINE_SPINDOWN_SAFETY_MS = 2000;  // Cooldown duration to prevent auto-syncing during intentional stop
constexpr unsigned long OFFLINE_CRANK_TIME_MS = 1200;      // Cranking duration when Front MCU is offline
#define ENGINE_ACTIVE_RPM_THRESHOLD 200
#define EMERGENCY_OVERCURRENT_A 40.0f
#define FRONT_MCU_TIMEOUT_MS 5000
#define FRONT_MCU_CAN_TIMEOUT_MS 1000
constexpr unsigned long ENGINE_STALL_DEBOUNCE_MS = 1500;   // Require 1.5s persistent 0 RPM before cutting ignition

// Cross-core safe packet age check: Core 0's CAN RX task may stamp packetTime a few ms
// after Core 1 sampled `now`, making (int32_t)(now - packetTime) slightly negative.
// Signed 32-bit difference avoids unsigned underflow (~4.29B ms false timeout).
// packetTime == 0 is reserved strictly for "no packet received yet" (or Front MCU unpowered).
inline bool isCanPacketFresh(unsigned long now, unsigned long packetTime, uint32_t timeoutMs) {
  return (packetTime != 0) && ((int32_t)(now - packetTime) <= (int32_t)timeoutMs);
}
#define CHARGE_OVERVOLTAGE_DELAY_MS 2000   // Continuous >= 14.0V before asserting malfunction (ignores brief load dumps)
#define CHARGE_UNDERCHARGE_PERSIST_MS 4000 // Accumulated saturated-field undercharging before asserting malfunction
#define CHARGE_RECOVERY_CONFIRM_MS 1000    // Continuous confirmed charging to clear latched undercharging fault
#define CHARGE_SEVERE_HOLD_MS 1500         // Hold severe fault warning briefly past relay cooldown (catches cyclic trips)
#define CHARGE_DIAG_HOLD_MS 45000UL        // Keep last charging fault cause visible on HUD for 45s after recovery
#define BATTERY_LOW_DELAY_MS 10000         // Continuous < 12.2V while running before asserting battery low warning

enum ChargeDiagCause : uint8_t
{
  CHARGE_DIAG_NONE = 0,
  CHARGE_DIAG_TRIP_OV = 1,   // Emergency relay tripped on >= 14.20V
  CHARGE_DIAG_TRIP_OC = 2,   // Emergency relay tripped on > 40.0A
  CHARGE_DIAG_TRIP_OVOC = 3, // Emergency relay tripped on both OV & OC
  CHARGE_DIAG_TRIP_ADC = 4,  // Emergency relay tripped on ADS1115 / I2C sensor_error
  CHARGE_DIAG_SUST_OV = 5,   // Sustained >= 14.00V for 2s (overvoltage_latched, no relay trip)
  CHARGE_DIAG_UNRESP = 6,    // Field saturated (>=900 PWM) >= 1200 RPM with <=13.2V & <=0A (open field/belt/D9)
  CHARGE_DIAG_BATT_LOW = 7,  // Battery < 12.20V continuously for 10s while running
  CHARGE_DIAG_LOCKOUT = 8    // 3 protection failures within 15s: relay latched open until MCU restart
};

enum AdcFailCode : uint8_t
{
  ADC_ERR_NONE = 0,
  ADC_ERR_I2C_WR = 1,  // Failed writing CONFIG register (I2C NACK/bus error)
  ADC_ERR_TIMEOUT = 2, // Conversion OS bit never set within 25ms (or CONFIG read NACK)
  ADC_ERR_CFG_MUX = 3, // Readback CONFIG MUX/PGA/MODE/DR mismatch (POR/crosstalk)
  ADC_ERR_I2C_RD = 4,  // Failed reading CONVERT register (I2C NACK)
  ADC_ERR_NONPOS = 5   // Conversion succeeded but raw count <= 0
};

struct ChargeDiagInfo
{
  uint8_t cause;      // ChargeDiagCause
  uint8_t adc_v_err;  // AdcFailCode for channel 0 (voltage)
  uint8_t adc_c_err;  // AdcFailCode for channel 1 (current)
  uint8_t raw_fails;  // Consecutive ADC failure count at trigger
  float voltage_v;    // Voltage at trigger (V)
  float current_a;    // Current at trigger (A)
  uint16_t field_pwm; // Commanded field PWM (0..1023) at trigger
  uint16_t rpm;       // Engine RPM at trigger
  uint32_t seq;       // Incremented whenever a new fault snapshot is captured
};

enum ChargeRegMode : uint8_t
{
  CHG_MODE_OFF_ENG_STOP = 0,
  CHG_MODE_SOFT_DELAY   = 1,
  CHG_MODE_TRIP_RELAY   = 2,
  CHG_MODE_SENSOR_ERR   = 3,
  CHG_MODE_OV_CUT       = 4,
  CHG_MODE_ACCEL_CUT    = 5,
  CHG_MODE_AC_ZERO_CHG  = 6,
  CHG_MODE_OV_GUARD     = 7,
  CHG_MODE_DFCO_REGEN   = 8,
  CHG_MODE_REGULATING   = 9,
  CHG_MODE_LOCKOUT      = 10
};

constexpr uint8_t CHG_FLT_RELAY_TRIP = (1U << 0);
constexpr uint8_t CHG_FLT_SENSOR_ERR = (1U << 1);
constexpr uint8_t CHG_FLT_SUST_OV    = (1U << 2);
constexpr uint8_t CHG_FLT_UNRESP     = (1U << 3);
constexpr uint8_t CHG_FLT_BATT_LOW   = (1U << 4);
constexpr uint8_t CHG_FLT_LOCKOUT    = (1U << 5);

struct ChargeLiveDiag
{
  uint8_t mode;
  uint8_t fault_flags;
  uint8_t active_cause;
  uint8_t adc_v_err;
  uint8_t adc_c_err;
  uint8_t adc_fails;
  uint8_t undercharge_pct;
  bool relay_open;
  bool raw_valid;
  uint16_t field_pwm;
  uint16_t trip_count;
  uint16_t i2c_recoveries;
  float i_cmd;
  float v_ctrl;
};
#define CAN_HEALTH_SEND_INTERVAL_MS 200
#define REGULATOR_HEARTBEAT_TIMEOUT_MS 500
#define DISPLAY_METRICS_UPDATE_MS 250
#define ACC_DISPLAY_UPDATE_MS 250UL        // Live ACC telemetry redraw cadence (4 Hz)
#define ACC_SPARKLINE_INTERVAL_MS 2000UL   // Voltage trend sparkline sample interval (2s x 64 = ~2m window)
#define ACC_CARD_CYCLE_MS 6000UL           // Auto-rotate interval for ACC smart info deck
#define ACC_BATT_GOOD_V 13.00f             // Healthy LiFePO4 resting/light-load voltage
#define ACC_BATT_WARN_V 12.50f             // Caution LiFePO4 ACC voltage
#define ACC_BATT_LOW_WARN_V 12.00f         // Low LiFePO4 ACC voltage alert threshold
#define FUEL_UPDATE_INTERVAL_MS 1000
#define RPM_UPDATE_INTERVAL_MS 500

// --- Video Output Configuration ---
// Set to true to test PAL video output (50Hz, 256x240, +16 vertical scanlines)
// Set to false to revert to NTSC video output (60Hz, 256x224)
#define USE_PAL_VIDEO false

// Display layout constants
#define FUEL_X 5
#define FUEL_Y 100
#define FUEL_HEIGHT 100
#define FUEL_WIDTH 15

#define TEMP_X 240
#define TEMP_Y 100
#define TEMP_HEIGHT 100
#define TEMP_TICKS_WIDTH 5
#define TEMP_TICKS_HEIGHT 2
#define TEMP_VALUE_TICK_WIDTH 11
#define TEMP_VALUE_TICK_HEIGHT 6

#define WARNING_X 50
#define WARNING_Y 20

// Eco Indicator & Vacuum Display layout constants
#define ECO_INDICATOR_X 205
#define ECO_INDICATOR_Y 18
#define VACUUM_DISPLAY_X 182
#define VACUUM_DISPLAY_Y 38
// Closed-Loop (lambda = 1.0) Injector-Opening-to-Effective-MAP Ratio Model:
// With a vacuum-referenced 3.8 bar FPR, net injector pulse per PSI of effective manifold pressure
// ((MAP - CL_RESIDUAL_PRESSURE_RATIO * baro) * ve_rel(rpm) * cl_ve_trim(rpm)) is constant
// (~900 us/PSI on M111 2.0L) in closed loop. When the Bosch HFM ECU leaves closed loop for
// open-loop enrichment, actual normalized injector opening jumps above the self-learned baseline.
#define DEFAULT_BARO_PSI             14.70f   // Sea-level fallback baro while Front MCU calibration is pending
#define BASELINE_CL_INJ_US_PER_PSI   900.0f   // Default M111 2.0L residual- & VE-normalized closed-loop ratio (us/PSI)
#define CL_INJ_US_PER_PSI_MIN        550.0f   // Plausibility lower bound for learned closed-loop ratio
#define CL_INJ_US_PER_PSI_MAX        1350.0f  // Plausibility upper bound for learned closed-loop ratio
#define CL_VE_NUM_BINS               4        // Per-RPM learned VE trim table bins (1500/2250/3000/3800 RPM)
#define CL_VE_TRIM_MIN               0.85f    // Lower clamp for learned per-RPM VE trim multiplier
#define CL_VE_TRIM_MAX               1.15f    // Upper clamp for learned per-RPM VE trim multiplier
#define CL_RESIDUAL_PRESSURE_RATIO   0.08f    // Exhaust-residual pressure offset fraction of baro
#define CL_LEARN_MIN_TEMP_C          70       // Engine fully warm (post warm-up enrichment) before learning baseline
#define CL_LEARN_POST_START_MS       10000UL  // Post-start enrichment grace window before learning baseline
#define CL_LEARN_MIN_RPM             1400     // Lower RPM bound of steady closed-loop learning window
#define CL_LEARN_MAX_RPM             3800     // Upper RPM bound of steady closed-loop learning window
#define CL_LEARN_MIN_LOAD_RATIO      0.45f    // 45% load: covers flat-road cruise while avoiding steep low-MAP residual error
#define CL_LEARN_MAX_LOAD_RATIO      0.76f    // 76% load: safely below 3.0 PSI alternator cutoff & open-loop enrichment
#define CL_LEARN_MAX_MAP_RATE_PSI_S  2.0f     // Steady manifold pressure ceiling (PSI/s) for learning
#define CL_LEARN_STEADY_HOLD_MS      300UL    // Continuous steady-window dwell required before updating baseline
#define CL_LEARN_OUTLIER_CLAMP       0.10f    // Clamp per-sample baseline innovation to +/-10%
#define CL_LEARN_MIN_SAMPLES         30       // ~1.5s of steady warm closed-loop samples to mark baseline learned
#define CL_SESSION_FAST_SAMPLES      40       // ~2.0s session warm-up EMA to absorb ambient IAT/weather shifts first
#define ECO_TRANSIENT_MAP_RATE_PSI_S 4.5f     // Transient tip-in/tip-out guard (PSI/s), immune to filtered 4-cyl pulsations
#define ECO_MIN_TEMP_C               70       // Minimum coolant temp (°C, matches CL_LEARN_MIN_TEMP_C post warm-up enrichment)
#define ECO_MIN_RPM                  1200     // Avoid clutch-launch / anti-stall enrichment below 1200 RPM
#define ECO_POST_START_GRACE_MS      10000UL  // Skip post-start enrichment grace window (matches CL_LEARN_POST_START_MS)
#define ECO_ENRICH_MIN_LOAD_RATIO    0.82f    // Minimum load (82%, strictly above 3.0 PSI alternator cutoff)
#define ECO_ENRICH_CLEAR_LOAD_RATIO  0.78f    // Load hysteresis exit for enrichment ratio evaluation
#define ECO_ENRICH_RATIO_WARN        1.16f    // >= +16% normalized inj opening over closed-loop baseline (lambda <= 0.86)
#define ECO_ENRICH_RATIO_CLEAR       1.10f    // <= +10% normalized inj opening over closed-loop baseline (lambda >= 0.91)
#define ECO_WOT_ASSIST_LOAD_RATIO    0.92f    // High-load WOT assist threshold (92% load)
#define ECO_WOT_ASSIST_RATIO_WARN    1.12f    // >= +12% normalized inj opening at >= 92% load confirms open-loop WOT
#define LOAD_RATIO_ECO_WARNING       0.94f    // 94% engine load: fallback-only WOT threshold when ratio unavailable/unlearned
#define LOAD_RATIO_ECO_CLEAR         0.90f    // 90% engine load: fallback hysteresis exit
#define ECO_SHOW_DELAY_MS            500      // Continuous enrichment dwell before red ECO text flashes (ms)
#define ECO_FLASH_INTERVAL_MS        200      // Flashing red ECO text ON/OFF cadence while active (ms)
#define ECO_BEEP_DELAY_MS            900      // Continuous enrichment dwell before buzzer pulses (0.4s visual lead, flash #2 ON)
#define ECO_BEEP_ON_MS               120      // Pulsing beep ON duration while ECO buzzer is active (ms)
#define ECO_BEEP_OFF_MS              480      // Pulsing beep OFF duration while ECO buzzer is active (ms)

inline float getEcoWarningVacPsi(float b = baro_psi) {
  return b * (1.0f - LOAD_RATIO_ECO_WARNING);
}
inline float getEcoClearVacPsi(float b = baro_psi) {
  return b * (1.0f - LOAD_RATIO_ECO_CLEAR);
}
inline float getEcoEnrichMinMapPsi(float b = baro_psi) {
  return b * ECO_ENRICH_MIN_LOAD_RATIO;
}
inline float getEcoEnrichClearMapPsi(float b = baro_psi) {
  return b * ECO_ENRICH_CLEAR_LOAD_RATIO;
}
inline float getEcoWotAssistMapPsi(float b = baro_psi) {
  return b * ECO_WOT_ASSIST_LOAD_RATIO;
}

// --- Vacuum Leak Warning Configuration ---
#define VAC_LEAK_MIN_TEMP_C 60        // Only detect when engine is warm (>60°C)
#define VAC_LEAK_MAX_SPD_KMH 3        // Must be stationary (idle)
#define VAC_LEAK_MIN_RPM 550          // Normal idle speed lower bound
#define VAC_LEAK_MAX_RPM 950          // Normal idle speed upper bound
#define LOAD_RATIO_VAC_LEAK_THRESH 0.22f // Warm idle vacuum < 22% of baro (~3.2 psi at sea level) indicates intake leak
#define LOAD_RATIO_VAC_LEAK_CLEAR  0.30f // Recovery threshold: vacuum >= 30% of baro (~4.4 psi at sea level)
#define VAC_LEAK_PERSIST_MS 15000UL   // 15 seconds continuous low vacuum to trigger warning

inline float getVacLeakThreshPsi(float b = baro_psi) {
  return b * LOAD_RATIO_VAC_LEAK_THRESH;
}
inline float getVacLeakClearPsi(float b = baro_psi) {
  return b * LOAD_RATIO_VAC_LEAK_CLEAR;
}

// --- Air Filter Restriction Diagnostic Configuration ---
#define AIR_FILTER_CHECK_MIN_RPM 4000          // High revs where volumetric airflow demand is highest
#define AIR_FILTER_MIN_INJ_DUTY 55.0f          // High injector duty cycle confirms wide-open throttle (WOT)
#define LOAD_RATIO_AIR_FILTER_CHOKE 0.12f      // WOT vacuum >= 12% of baro (~1.76 psi at sea level) indicates choked intake
#define AIR_FILTER_DETECT_PERSIST_MS 1500UL    // Condition must persist continuously for 1.5 seconds
#define AIR_FILTER_ALERT_HOLD_MS 15000UL       // Display warning for 15s so driver safely views it after the pull
#define AIR_FILTER_MIN_TEMP_C 60               // Minimum coolant temp (°C) before evaluating air filter restriction

inline float getAirFilterChokeVacPsi(float b = baro_psi) {
  return b * LOAD_RATIO_AIR_FILTER_CHOKE;
}

// --- Idle Switch Misadjustment / Cable Stretch Diagnostic Configuration ---
#define LOAD_RATIO_IDLE_CONFIRM_VAC 0.40f      // Vacuum >= 40% of baro (~5.9 psi at sea level) confirms closed throttle
#define IDLE_SW_FAULT_PERSIST_MS 4000UL        // 4 seconds continuous idle with open switch triggers warning

inline float getIdleConfirmVacPsi(float b = baro_psi) {
  return b * LOAD_RATIO_IDLE_CONFIRM_VAC;
}

// --- Bidirectional Fuel System Diagnostic Configuration ---
#define FPR_LEAK_MIN_TEMP_C 75          // Must be fully warm (warm-up enrichment completely ended)
#define FPR_LEAK_MAX_PULSE_US 1350.0f   // < 1350us: rich trim (torn FPR diaphragm, dripping injector, blocked return)
#define FUEL_STARV_MIN_PULSE_US 6000.0f // > 6000us (6ms): lean trim (weak fuel pump, clogged filter, low rail pressure, clogged injector)
#define FPR_LEAK_DETECT_PERSIST_MS 8000UL // 8 seconds continuous abnormal idle to confirm steady-state condition

// --- Starter Motor Degradation Diagnostic Configuration ---
#define STARTER_ENGAGE_CURRENT_A      40.0f   // Starter current threshold indicating solenoid main contacts closed (A)
#define STARTER_INRUSH_SKIP_MS        100UL   // Skip initial locked-rotor inrush spike before steady R_eff window (ms)
#define STARTER_STEADY_END_MS         450UL   // End of steady loaded cranking window post-engage (ms)
#define STARTER_STEADY_MIN_CURRENT_A  25.0f   // Minimum starter current to include in loaded steady window (A)
#define STARTER_MIN_STEADY_SAMPLES    10      // Minimum raw V/I samples (~70ms @ 860SPS) for valid R_eff
#define STARTER_DROPOUT_ARM_MS        120UL   // Ignore dips during initial engagement/inrush (ms)
#define STARTER_DROPOUT_LOW_A         25.0f   // Current dip floor indicating brush bounce / contact chatter (A)
#define STARTER_DROPOUT_RECOVER_A     50.0f   // Recovery threshold confirming transient dropout (not engine catch) (A)
#define STARTER_DROPOUT_WARN_COUNT    2       // Dropouts in one crank flagging contact/brush chatter
#define STARTER_WARM_TEMP_C           65      // Minimum coolant temp (°C) for warm baseline learning & R_eff drift checks
#define STARTER_MIN_VALID_V           9.50f   // Minimum crank voltage floor (isolates weak/discharged battery)
#define STARTER_MAX_BAT_R_INT_MOHM    30.0f   // Suppress starter R_eff drift if battery R_int exceeds this (mOhm)
#define STARTER_R_MIN_VALID_MOHM      20.0f   // Plausibility lower bound for effective starter impedance (mOhm)
#define STARTER_R_MAX_VALID_MOHM      250.0f  // Plausibility upper bound for effective starter impedance (mOhm)
#define STARTER_LEARN_R_MIN_MOHM      30.0f   // Healthy initial baseline learning lower bound (mOhm)
#define STARTER_LEARN_R_MAX_MOHM      140.0f  // Healthy initial baseline learning upper bound (mOhm)
#define STARTER_LEARN_MIN_STARTS      8       // Warm starts required to establish baseline
#define STARTER_HIGH_RES_RATIO        1.30f   // >= +30% R_eff: worn brushes, pitted solenoid contacts, bad cable/ground
#define STARTER_HIGH_DRAG_RATIO       0.72f   // <= -28% R_eff (+39% amps): pole drag, bushings, planetary gear, shorted winding
#define STARTER_LATENCY_WARN_MS       150     // Learned solenoid engagement latency warning floor (ms)
#define STARTER_LATENCY_DELTA_MS      80.0f   // Engagement latency rise above learned baseline (ms)
#define STARTER_LATENCY_UNLEARNED_MS  180     // Solenoid engagement latency warning before baseline is learned (ms)
#define STARTER_SLIP_MAX_PEAK_A       95.0f   // Max peak starter current on timeout to classify Bendix free-spin slip (A)
#define STARTER_SLIP_MAX_STEADY_A     80.0f   // Max steady starter current on timeout to classify Bendix free-spin slip (A)
#define STARTER_FAULT_STRIKES         3       // Consecutive abnormal starts before asserting chronic degradation warning
#define STARTER_RECOVERY_STARTS       2       // Consecutive healthy warm starts to auto-clear latched chronic warning
#define STARTER_ALERT_HOLD_MS         20000UL // Duration to blink starter warning on HUD (ms)

enum CrankOutcome : uint8_t
{
  CRANK_OUTCOME_NONE = 0,
  CRANK_OUTCOME_SUCCESS = 1,
  CRANK_OUTCOME_TIMEOUT = 2,
  CRANK_OUTCOME_ABORT = 3
};

enum StarterFaultCode : uint8_t
{
  STARTER_OK = 0,
  STARTER_FAULT_HIGH_RES = 1,  // Rising R_eff: worn brushes, pitted solenoid contacts, corroded cable/ground
  STARTER_FAULT_HIGH_DRAG = 2, // Falling R_eff: worn bushings/pole drag, planetary gear wear, shorted winding
  STARTER_FAULT_SOLENOID = 3,  // Slow solenoid engagement or contact/brush dropouts
  STARTER_FAULT_NO_CRANK = 4,  // Acute: crank timeout with current never crossing engage threshold
  STARTER_FAULT_SLIP = 5       // Acute: crank timeout with unloaded motor free-spin current (Bendix slip)
};

struct StarterCrankResult
{
  float peak_total_a;
  float peak_starter_a;
  float steady_i_a;
  float steady_v;
  float r_eff_mohm;
  float min_crank_v;
  uint16_t engage_latency_ms;
  uint16_t crank_duration_ms;
  uint8_t dropout_count;
  uint8_t steady_samples;
  bool engaged;
  bool valid_r_eff;
  bool sensor_err;
  uint8_t outcome;
  int16_t coolant_temp_c;
  bool env_fresh;
  uint32_t seq;
};

// Fuel/Trip Constants
constexpr float PULSES_PER_KM_F = 24714.33f;
constexpr uint8_t LOW_FUEL_LEVEL = 10;
constexpr float INJECTOR_FLOW_RATE_CC_MIN = 228.0f; // Rated 228 cc/min @ 3.8 bar OEM regulator pressure
constexpr uint8_t NUM_INJECTORS = 4;
constexpr float FUEL_TANK_CAPACITY_LITERS = 62.0f;
constexpr float DEFAULT_CONSUMPTION_L_100KM = 9.0f; // Baseline consumption (L/100km) for range estimation
#define RTC_TRIP_MAGIC_KEY 0xCAFE4568UL

// Timeout Constants
constexpr unsigned long STANDBY_TIMEOUT_MS = 60000;        // 1 Minute
constexpr unsigned long ACCESSORY_TIMEOUT_MS = 3600000;    // 1 Hour
constexpr unsigned long EXTENDED_SLEEP_TIMEOUT_MS = 21600000UL; // 6 Hours (menu override)
constexpr unsigned long BUTTON_COOLDOWN_MS = 500;
constexpr unsigned long BUTTON_LONGPRESS_ESTOP_MS = 3000;  // 3s hold while running = emergency stop
constexpr unsigned long MENU_OPEN_HOLD_MS = 2000UL;        // 2s hold while stopped & authorized = open menu
constexpr unsigned long MENU_CANCEL_HOLD_MS = 1500UL;      // 1.5s hold inside menu = exit immediately
constexpr unsigned long MENU_ACTIVATE_MS = 5000UL;         // 5s selection dwell = activate item
constexpr unsigned long MENU_BTN_COOLDOWN_MS = 150UL;      // Snappy tap cooldown inside menu
constexpr unsigned long MENU_CONFIRM_MS = 1500UL;          // Confirmation banner duration
constexpr unsigned long MENU_DIAG_TIMEOUT_MS = 30000UL;    // Diagnostics sub-screen timeout
constexpr unsigned long MENU_PAIR_TIMEOUT_MS = 60000UL;    // BLE pairing sub-screen timeout
constexpr unsigned long MENU_START_DIAG_TIMEOUT_MS = 60000UL; // Push-start diagnostic screen inactivity timeout
constexpr unsigned long MENU_START_DIAG_SUCCESS_HOLD_MS = 3500UL; // Auto-exit delay after successful start
constexpr unsigned long MENU_CHARGE_DIAG_TIMEOUT_MS = 60000UL; // Charging diagnostic screen timeout
constexpr unsigned long MENU_SENSOR_DIAG_TIMEOUT_MS = 60000UL; // Live sensors diagnostic screen timeout
constexpr unsigned long MAX_CRANK_TIME_MS = 5000;
constexpr unsigned long BRAKE_CHECK_SETTLE_MS = 100; // Window (ms) to energize and continuously sample brake circuit

// --- BLE PHONE KEY SECURITY ---
#define BLE_MIN_RSSI -95           // Minimum RSSI filter in dBm (-128 to disable)
#define AUTH_SUCCESS_BEEP_MS 500   // Confirmation beep duration when phone is authorized (ms)
#define BLE_SCAN_REFRESH_MS 60000  // Restart the continuous scan periodically to flush NimBLE's internal advertiser cache

// Auto Start-Stop Constants & Wear-Protection Thresholds
constexpr bool AUTO_STOP_ENABLED = false;                      // Disabled to prevent starter/ring-gear/engine wear; stop manually in heavy traffic
constexpr unsigned long AUTO_STOP_STANDSTILL_DELAY_MS = 2500;  // 2.5s standstill before stop
constexpr unsigned long AUTO_STOP_COOLDOWN_MS = 45000;         // 45s engine runtime cooldown between stops
constexpr int16_t AUTO_STOP_MIN_TEMP_C = 75;                   // Coolant temp >= 75°C
constexpr int16_t AUTO_STOP_MAX_TEMP_C = 98;                   // Coolant temp <= 98°C
constexpr float AUTO_STOP_MIN_VOLTAGE = 12.00f;                // Min battery voltage to allow stop
constexpr float AUTO_STOP_RESTART_VOLTAGE = 11.60f;            // Battery floor triggering auto-restart
constexpr unsigned long AUTO_STOP_MAX_DURATION_MS = 0;         // 0 = disabled (no timeout restart; vehicle remains stopped until brake release)
constexpr unsigned long COLD_CRANK_PRIME_MS = 500;             // ECU cold boot & trigger sync delay (ms)
constexpr unsigned long ECO_CRANK_PRIME_MS = 30;               // Fast warm restart prime delay (ms)
constexpr float BASELINE_IDLE_FUEL_L_PER_HR = 0.90f;           // Idle fuel consumption baseline (L/h)

// --- SYSTEM STATES ---
enum SystemState : uint8_t
{
  STATE_SLEEP,
  STATE_STANDBY,
  STATE_ACC,
  STATE_IGNITION,
  STATE_CRANKING,
  STATE_RUNNING,
  STATE_AUTO_STOP
};

// Front MCU is powered from Terminal 15 (POS2 / Ignition), so CAN traffic and bus diagnostics
// only apply in POS2 (STATE_IGNITION) and active engine/driving modes
// (STATE_CRANKING, STATE_RUNNING, STATE_AUTO_STOP) — never in SLEEP, STANDBY, or ACC.
inline bool isCanActiveState(SystemState state)
{
  return (state == STATE_IGNITION ||
          state == STATE_CRANKING ||
          state == STATE_RUNNING ||
          state == STATE_AUTO_STOP);
}
