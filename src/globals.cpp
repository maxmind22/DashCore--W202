#include "globals.h"
#include <Adafruit_ADS1X15.h>
#include <ESP_8_BIT_GFX.h>

#if USE_PAL_VIDEO
ESP_8_BIT_GFX tv(false, 8); // PAL (50Hz, 256x240, +16 scanlines)
#else
ESP_8_BIT_GFX tv(true, 8);  // NTSC (60Hz, 256x224)
#endif
Adafruit_ADS1115 adc;
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

RTC_DATA_ATTR volatile SystemState currentState = STATE_SLEEP;
volatile bool phoneAuthorized = false;
RTC_DATA_ATTR bool phoneAuthBypassed = false;
RTC_DATA_ATTR bool setting_auto_lock = true;
RTC_DATA_ATTR bool setting_valet_mode = false;
RTC_DATA_ATTR bool setting_auto_stop = AUTO_STOP_ENABLED;
bool extendedSleepActive = false;
esp_reset_reason_t bootResetReason = ESP_RST_UNKNOWN;
RTC_NOINIT_ATTR uint32_t rtc_run_marker;     // Intentionally uninitialized (see globals.h)
RTC_NOINIT_ATTR uint32_t rtc_run_marker_inv; // Bitwise complement for validation

unsigned long standbyStartTime = 0;
bool stoppedToAcc = false;
volatile bool regulatorTaskRunning = true;

bool ecoInjCutActive = false;
volatile bool isEcoRestart = false;
volatile unsigned long lastEngineStartTime = 0;

bool lowBlinkState = false;
bool lowBlinkState2 = false;

volatile int16_t temp_out = 40;
uint8_t percent = 0;
bool fuel_level_valid = false;

volatile uint32_t accumulated_inj_time_us = 0;
volatile uint32_t accumulated_inj_pulses = 0;
volatile uint32_t spd_delta_pulses = 0;
volatile float accumulated_dfco_saved_us = 0.0f;
volatile uint32_t accumulated_auto_stop_ms = 0;
volatile float accumulated_eco_crank_net_us = 0.0f;
volatile float live_inj_duty_cycle = 0.0f;
volatile float live_net_pulse_us = 2000.0f;
RTC_DATA_ATTR double total_fuel_liters = 0.0;
RTC_DATA_ATTR double total_distance_km = 0.0;
double session_fuel_liters = 0.0;
double session_distance_km = 0.0;
RTC_DATA_ATTR float compounded_r_int = 0.0f;
RTC_DATA_ATTR double total_fuel_saved_liters = 0.0;
RTC_DATA_ATTR float last_known_avg_l_100km = 9.0f;
RTC_DATA_ATTR float measured_idle_l_per_hr = BASELINE_IDLE_FUEL_L_PER_HR;
RTC_DATA_ATTR volatile float last_active_inj_pulse_us = 1500.0f;
RTC_DATA_ATTR volatile float last_active_dfco_map_psi = 0.0f;
RTC_DATA_ATTR volatile float cl_inj_us_per_psi = BASELINE_CL_INJ_US_PER_PSI;
volatile float live_inj_us_per_psi = BASELINE_CL_INJ_US_PER_PSI;
RTC_DATA_ATTR volatile bool cl_baseline_learned = false;
RTC_DATA_ATTR volatile float cl_ve_trim[CL_VE_NUM_BINS] = {1.0f, 1.0f, 1.0f, 1.0f};

int16_t spd = 0;
volatile uint16_t spd_t = 0;
volatile unsigned long lastPacketTime = 0;
volatile unsigned long lastFastPacketTime = 0;
volatile unsigned long lastEnvPacketTime = 0;
volatile unsigned long lastInjPacketTime = 0;
volatile uint32_t can_rx_dropped_frames = 0;
volatile uint32_t can_rx_duplicate_frames = 0;
volatile uint16_t front_mcu_reset_count = 0;
volatile unsigned long last_front_mcu_reset_ms = 0;
volatile float vacuum_psi = 0.0f;
RTC_DATA_ATTR volatile float baro_psi = 0.0f;
volatile bool map_sensor_fault = false;
volatile unsigned long lastVacPacketTime = 0;
bool eco_warning_active = false;
bool eco_beep_active = false;
volatile uint8_t oil_level_t = 0;
volatile uint8_t ac_switch_state = 0;
unsigned long resetPrintTime = 0;

uint8_t counter = 0;
bool coolant_level = false;
bool cool_run = true;
bool fuel_run = true;
bool oil_on = true;
bool temp_on = true;
volatile uint8_t injector_state = 0;
volatile uint8_t dfco_cut_state = 0;
volatile uint8_t eco_cut_state = 0;
volatile uint8_t th_switch_state = 1;

volatile float voltage_filtered = 13.6f;
volatile float current_A_filtered = 0.0f;
volatile int16_t ads_v_raw = 0;
volatile int16_t ads_i_raw = 0;
volatile TaskHandle_t regulatorTaskHandle = nullptr;
volatile int16_t ads_fuel = 0;
volatile uint16_t front_map_adc = 0;
volatile uint16_t front_temp_adc = 0;
volatile uint8_t front_fan_duty = 0;
volatile uint8_t charge_state = 0;
ChargeDiagInfo lastChargeDiag = {};
ChargeLiveDiag liveChargeDiag = {};
volatile uint32_t last_regulator_heartbeat = 0;
volatile uint16_t rpm = 0;

volatile bool starterRelayActive = false;
volatile unsigned long starterRelayOnMs = 0;
volatile unsigned long starterRelayOffMs = 0;
volatile uint8_t lastCrankOutcome = CRANK_OUTCOME_NONE;
StarterCrankResult lastStarterResult = {};

RTC_DATA_ATTR float starter_base_r_mohm = 0.0f;
RTC_DATA_ATTR float starter_base_lat_ms = 40.0f;
RTC_DATA_ATTR uint16_t starter_base_samples = 0;
RTC_DATA_ATTR uint32_t starter_total_cranks = 0;
RTC_DATA_ATTR uint8_t starter_degrade_strikes = 0;
RTC_DATA_ATTR uint8_t starter_healthy_streak = 0;
RTC_DATA_ATTR uint8_t starter_fault_code = STARTER_OK;

uint8_t activeStarterAlert = STARTER_OK;
unsigned long starterAlertStartMs = 0;
unsigned long starterAlertUntilMs = 0;
