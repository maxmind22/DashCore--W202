#pragma once

#include "config.h"
#include <esp_system.h>

class ESP_8_BIT_GFX;
class Adafruit_ADS1115;

extern ESP_8_BIT_GFX tv;
extern Adafruit_ADS1115 adc;
extern portMUX_TYPE dataMux;

extern RTC_DATA_ATTR volatile SystemState currentState;
extern volatile bool phoneAuthorized;
extern RTC_DATA_ATTR bool phoneAuthBypassed;
extern RTC_DATA_ATTR bool setting_auto_lock;
extern RTC_DATA_ATTR bool setting_valet_mode;
extern RTC_DATA_ATTR bool setting_auto_stop;
extern bool extendedSleepActive;
extern esp_reset_reason_t bootResetReason;

// Crash-recovery marker: RTC_DATA_ATTR is re-initialized by the bootloader on every
// reset except deep-sleep wake, so a panic/WDT/brownout reset would lose currentState.
// RTC_NOINIT_ATTR is never touched by the bootloader and survives those resets.
#define RTC_RUN_MARKER_MAGIC 0x52554E21UL // "RUN!"
extern RTC_NOINIT_ATTR uint32_t rtc_run_marker;
extern RTC_NOINIT_ATTR uint32_t rtc_run_marker_inv;

extern unsigned long standbyStartTime;
extern bool stoppedToAcc;
extern volatile bool regulatorTaskRunning;

extern bool ecoInjCutActive;
extern volatile bool isEcoRestart;
extern volatile unsigned long lastEngineStartTime;

extern bool lowBlinkState;
extern bool lowBlinkState2;

extern volatile int16_t temp_out;
extern uint8_t percent;
extern bool fuel_level_valid; // True once the first valid fuel sender sample was received

extern volatile uint32_t accumulated_inj_time_us;
extern volatile uint32_t accumulated_inj_pulses;
extern volatile uint32_t spd_delta_pulses;
extern volatile float accumulated_dfco_saved_us;
extern volatile uint32_t accumulated_auto_stop_ms;
extern volatile float accumulated_eco_crank_net_us;
extern volatile float live_inj_duty_cycle;
extern volatile float live_net_pulse_us;
extern RTC_DATA_ATTR double total_fuel_liters;
extern RTC_DATA_ATTR double total_distance_km;
extern double session_fuel_liters;
extern double session_distance_km;
extern RTC_DATA_ATTR float compounded_r_int;
extern RTC_DATA_ATTR double total_fuel_saved_liters;
extern RTC_DATA_ATTR float last_known_avg_l_100km;
extern RTC_DATA_ATTR float measured_idle_l_per_hr;
extern RTC_DATA_ATTR volatile float last_active_inj_pulse_us;
extern RTC_DATA_ATTR volatile float last_active_dfco_map_psi;
extern RTC_DATA_ATTR volatile float cl_inj_us_per_psi; // Learned closed-loop (lambda=1.0) net inj us per PSI MAP
extern volatile float live_inj_us_per_psi;             // Live filtered net inj us per PSI MAP
extern RTC_DATA_ATTR volatile bool cl_baseline_learned;
extern RTC_DATA_ATTR volatile float cl_ve_trim[CL_VE_NUM_BINS]; // Learned per-RPM VE trim multipliers

extern int16_t spd;
extern volatile uint16_t spd_t;
extern volatile unsigned long lastPacketTime;
extern volatile unsigned long lastFastPacketTime;
extern volatile unsigned long lastEnvPacketTime;
extern volatile unsigned long lastInjPacketTime;
extern volatile uint32_t can_rx_dropped_frames;
extern volatile uint32_t can_rx_duplicate_frames;
extern volatile uint16_t front_mcu_reset_count;
extern volatile unsigned long last_front_mcu_reset_ms;
extern volatile float vacuum_psi;
extern RTC_DATA_ATTR volatile float baro_psi;
extern volatile bool map_sensor_fault;
extern volatile unsigned long lastVacPacketTime;
extern bool eco_warning_active; // Red ECO text shown (enrichment zone held >= ECO_SHOW_DELAY_MS)
extern bool eco_beep_active;    // ECO buzzer enabled (enrichment zone held >= ECO_BEEP_DELAY_MS)
extern volatile uint8_t oil_level_t;
extern volatile uint8_t ac_switch_state;
extern unsigned long resetPrintTime;

extern uint8_t counter;
extern bool coolant_level;
extern bool cool_run;
extern bool fuel_run;
extern bool oil_on;
extern bool temp_on;
extern volatile uint8_t injector_state;
extern volatile uint8_t dfco_cut_state;
extern volatile uint8_t eco_cut_state;
extern volatile uint8_t th_switch_state;

extern volatile float voltage_filtered;
extern volatile float current_A_filtered;
extern volatile int16_t ads_v_raw;
extern volatile int16_t ads_i_raw;
extern volatile TaskHandle_t regulatorTaskHandle;
extern volatile int16_t ads_fuel;
extern volatile uint16_t front_map_adc;
extern volatile uint16_t front_temp_adc;
extern volatile uint8_t front_fan_duty;
extern volatile uint8_t charge_state;
extern ChargeDiagInfo lastChargeDiag;
extern ChargeLiveDiag liveChargeDiag;
extern volatile uint32_t last_regulator_heartbeat;
extern volatile uint16_t rpm;

extern volatile bool starterRelayActive;
extern volatile unsigned long starterRelayOnMs;
extern volatile unsigned long starterRelayOffMs;
extern volatile uint8_t lastCrankOutcome;
extern StarterCrankResult lastStarterResult;

extern RTC_DATA_ATTR float starter_base_r_mohm;
extern RTC_DATA_ATTR float starter_base_lat_ms;
extern RTC_DATA_ATTR uint16_t starter_base_samples;
extern RTC_DATA_ATTR uint32_t starter_total_cranks;
extern RTC_DATA_ATTR uint8_t starter_degrade_strikes;
extern RTC_DATA_ATTR uint8_t starter_healthy_streak;
extern RTC_DATA_ATTR uint8_t starter_fault_code;

extern uint8_t activeStarterAlert;
extern unsigned long starterAlertStartMs;
extern unsigned long starterAlertUntilMs;
