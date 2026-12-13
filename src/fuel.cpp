#include "fuel.h"
#include "config.h"
#include "globals.h"
#include <ESP_8_BIT_GFX.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

struct CalibrationPoint {
  int16_t rawValue;
  float percent;
};

// Analytical W202 62L saddle-tank + 330 ohm divider linearization:
//   Circuit: +5.0 V -> 330 ohm -> ADS1115 A2 (GAIN_ONE, 0.125 mV/LSB) ->
//            W202 dual series lever-arm senders (B4/1 + B4/2) -> GND
//   Measured endpoints: 0% (raw 1326, ~11.3 ohm), 100% (raw 21900, ~399.3 ohm)
//   Tank model: 62L saddle tank (bridge @ ~46% height, ~34% / ~21L in tapered
//   lower lobes with smooth Venturi siphon transfer, +/-48 deg float-arm arc).
//   Validated near empty: raw ~5256 (~50 ohm) -> ~5.5% (~3.4L vs ~3.5L actual).
static constexpr CalibrationPoint calibrationTable[] = {
    {1326, 0.0f},   //   0% ( 0.0 L, ~ 11.3 ohm, 0.166 V)
    {5022, 5.0f},   //   5% ( 3.1 L, ~ 47.4 ohm, 0.628 V)
    {7359, 10.0f},  //  10% ( 6.2 L, ~ 74.4 ohm, 0.920 V)
    {9239, 15.0f},  //  15% ( 9.3 L, ~ 99.1 ohm, 1.155 V)
    {11091, 20.0f}, //  20% (12.4 L, ~126.6 ohm, 1.386 V)
    {12685, 25.0f}, //  25% (15.5 L, ~153.2 ohm, 1.586 V)
    {13906, 30.0f}, //  30% (18.6 L, ~175.9 ohm, 1.738 V)
    {14806, 35.0f}, //  35% (21.7 L, ~193.9 ohm, 1.851 V)
    {15510, 40.0f}, //  40% (24.8 L, ~209.0 ohm, 1.939 V)
    {16136, 45.0f}, //  45% (27.9 L, ~223.1 ohm, 2.017 V)
    {16718, 50.0f}, //  50% (31.0 L, ~237.0 ohm, 2.090 V)
    {17275, 55.0f}, //  55% (34.1 L, ~250.8 ohm, 2.159 V)
    {17808, 60.0f}, //  60% (37.2 L, ~264.8 ohm, 2.226 V)
    {18324, 65.0f}, //  65% (40.3 L, ~279.0 ohm, 2.291 V)
    {18827, 70.0f}, //  70% (43.4 L, ~293.5 ohm, 2.353 V)
    {19317, 75.0f}, //  75% (46.5 L, ~308.2 ohm, 2.415 V)
    {19804, 80.0f}, //  80% (49.6 L, ~323.6 ohm, 2.476 V)
    {20296, 85.0f}, //  85% (52.7 L, ~339.9 ohm, 2.537 V)
    {20802, 90.0f}, //  90% (55.8 L, ~357.6 ohm, 2.600 V)
    {21330, 95.0f}, //  95% (58.9 L, ~377.0 ohm, 2.666 V)
    {21900, 100.0f}, // 100% (62.0 L, ~399.3 ohm, 2.738 V)
};
static constexpr int NUM_CALIBRATION_POINTS =
    sizeof(calibrationTable) / sizeof(calibrationTable[0]);

float getFuelPercent(float rawValue) {
  if (rawValue <= calibrationTable[0].rawValue)
    return calibrationTable[0].percent;
  if (rawValue >= calibrationTable[NUM_CALIBRATION_POINTS - 1].rawValue)
    return calibrationTable[NUM_CALIBRATION_POINTS - 1].percent;

  for (int i = 0; i < NUM_CALIBRATION_POINTS - 1; i++) {
    if (rawValue >= calibrationTable[i].rawValue &&
        rawValue <= calibrationTable[i + 1].rawValue) {
      float x0 = calibrationTable[i].rawValue;
      float x1 = calibrationTable[i + 1].rawValue;
      float y0 = calibrationTable[i].percent;
      float y1 = calibrationTable[i + 1].percent;
      return y0 + (rawValue - x0) * (y1 - y0) / (x1 - x0);
    }
  }
  return 0.0f;
}

void resetFuelTripData(unsigned long now, bool showHudBanner) {
  total_fuel_liters = 0.0;
  total_distance_km = 0.0;
  total_fuel_saved_liters = 0.0;
  session_fuel_liters = 0.0;
  session_distance_km = 0.0;
  portENTER_CRITICAL(&dataMux);
  accumulated_inj_time_us = 0;
  accumulated_inj_pulses = 0;
  spd_delta_pulses = 0;
  accumulated_dfco_saved_us = 0.0f;
  accumulated_auto_stop_ms = 0;
  accumulated_eco_crank_net_us = 0.0f;
  portEXIT_CRITICAL(&dataMux);

  if (esp_task_wdt_status(nullptr) == ESP_OK) {
    esp_task_wdt_reset();
  }
  saveTripDataToNVS();
  if (esp_task_wdt_status(nullptr) == ESP_OK) {
    esp_task_wdt_reset();
  }
  if (showHudBanner) {
    tv.setCursor(WARNING_X + 40, WARNING_Y + 50);
    tv.setTextColor(0xFF);
    tv.print("RESET DONE!");
    resetPrintTime = (now != 0) ? now : millis();
  }
}

// Trip totals are stored as double under new keys ("*_d"). The legacy float keys
// ("fuel", "dist", "saved") are only read once to migrate existing data.
static double sanitizeTripValue(double v) {
  return (isnan(v) || isinf(v) || v < 0.0) ? 0.0 : v;
}

void loadTripDataFromNVS() {
  Preferences prefs;
  prefs.begin("trip_data", true); // Open in read-only mode
  if (prefs.isKey("fuel_d")) {
    total_fuel_liters = prefs.getDouble("fuel_d", 0.0);
    total_distance_km = prefs.getDouble("dist_d", 0.0);
    total_fuel_saved_liters = prefs.getDouble("saved_d", 0.0);
  } else {
    total_fuel_liters = prefs.getFloat("fuel", 0.0f);
    total_distance_km = prefs.getFloat("dist", 0.0f);
    total_fuel_saved_liters = prefs.getFloat("saved", 0.0f);
  }
  compounded_r_int = prefs.getFloat("r_int", 0.0f);
  last_known_avg_l_100km = prefs.getFloat("avg_d", DEFAULT_CONSUMPTION_L_100KM);
  measured_idle_l_per_hr = prefs.getFloat("idle_lh", BASELINE_IDLE_FUEL_L_PER_HR);
  float saved_dfco_us = prefs.getFloat("dfco_us", 1500.0f);
  float saved_dfco_map = prefs.getFloat("dfco_map", 0.0f);
  float saved_baro = prefs.getFloat("baro_psi", 0.0f);
  bool has_cl_norm = prefs.isKey("cl_base_v2");
  float saved_cl_us_psi = has_cl_norm
                              ? prefs.getFloat("cl_base_v2", BASELINE_CL_INJ_US_PER_PSI)
                              : BASELINE_CL_INJ_US_PER_PSI;
  float saved_cl_ve[CL_VE_NUM_BINS];
  static const char *const ve_keys[CL_VE_NUM_BINS] = {"cl_ve0", "cl_ve1", "cl_ve2", "cl_ve3"};
  for (int i = 0; i < CL_VE_NUM_BINS; i++) {
    saved_cl_ve[i] = prefs.getFloat(ve_keys[i], 1.0f);
  }
  starter_base_r_mohm = prefs.getFloat("str_r_m", 0.0f);
  starter_base_lat_ms = prefs.getFloat("str_lat", 40.0f);
  starter_base_samples = prefs.getUShort("str_cnt", 0);
  starter_total_cranks = prefs.getUInt("str_tot", 0);
  starter_degrade_strikes = prefs.getUChar("str_strk", 0);
  uint8_t saved_str_flt = prefs.getUChar("str_flt", STARTER_OK);
  prefs.end();

  total_fuel_liters = sanitizeTripValue(total_fuel_liters);
  total_distance_km = sanitizeTripValue(total_distance_km);
  total_fuel_saved_liters = sanitizeTripValue(total_fuel_saved_liters);
  if (isnan(compounded_r_int) || isinf(compounded_r_int) ||
      compounded_r_int < 0.0f || compounded_r_int > 100.0f)
    compounded_r_int = 0.0f;
  if (isnan(starter_base_r_mohm) || isinf(starter_base_r_mohm) ||
      starter_base_r_mohm < STARTER_R_MIN_VALID_MOHM ||
      starter_base_r_mohm > STARTER_R_MAX_VALID_MOHM) {
    starter_base_r_mohm = 0.0f;
    starter_base_samples = 0;
  }
  if (isnan(starter_base_lat_ms) || isinf(starter_base_lat_ms) ||
      starter_base_lat_ms <= 0.0f || starter_base_lat_ms > 500.0f) {
    starter_base_lat_ms = 40.0f;
  }
  starter_fault_code = (saved_str_flt <= STARTER_FAULT_SOLENOID) ? saved_str_flt : STARTER_OK;
  starter_healthy_streak = 0;
  if (isnan(last_known_avg_l_100km) || last_known_avg_l_100km < 3.0f ||
      last_known_avg_l_100km > 30.0f)
    last_known_avg_l_100km = DEFAULT_CONSUMPTION_L_100KM;
  if (isnan(measured_idle_l_per_hr) || isinf(measured_idle_l_per_hr) ||
      measured_idle_l_per_hr < 0.3f || measured_idle_l_per_hr > 3.0f)
    measured_idle_l_per_hr = BASELINE_IDLE_FUEL_L_PER_HR;
  if (isnan(saved_dfco_us) || isinf(saved_dfco_us) ||
      saved_dfco_us < 500.0f || saved_dfco_us > 10000.0f) {
    saved_dfco_us = 1500.0f;
    saved_dfco_map = 0.0f;
  }
  if (isnan(saved_dfco_map) || isinf(saved_dfco_map) ||
      saved_dfco_map < 1.0f || saved_dfco_map > 16.5f) {
    saved_dfco_map = 0.0f;
  }
  bool saved_cl_learned =
      has_cl_norm && !isnan(saved_cl_us_psi) && !isinf(saved_cl_us_psi) &&
      saved_cl_us_psi >= CL_INJ_US_PER_PSI_MIN &&
      saved_cl_us_psi <= CL_INJ_US_PER_PSI_MAX;
  if (!saved_cl_learned) {
    saved_cl_us_psi = BASELINE_CL_INJ_US_PER_PSI;
  }
  bool cl_ve_valid = saved_cl_learned;
  if (cl_ve_valid) {
    for (int i = 0; i < CL_VE_NUM_BINS; i++) {
      if (isnan(saved_cl_ve[i]) || isinf(saved_cl_ve[i]) ||
          saved_cl_ve[i] < CL_VE_TRIM_MIN || saved_cl_ve[i] > CL_VE_TRIM_MAX) {
        cl_ve_valid = false;
        break;
      }
    }
  }
  if (!cl_ve_valid) {
    for (int i = 0; i < CL_VE_NUM_BINS; i++) {
      saved_cl_ve[i] = 1.0f;
    }
  }
  bool saved_baro_ok = !isnan(saved_baro) && !isinf(saved_baro) && isBaroValid(saved_baro);
  portENTER_CRITICAL(&dataMux);
  last_active_inj_pulse_us = saved_dfco_us;
  last_active_dfco_map_psi = saved_dfco_map;
  cl_inj_us_per_psi = saved_cl_us_psi;
  live_inj_us_per_psi = saved_cl_us_psi;
  cl_baseline_learned = saved_cl_learned;
  for (int i = 0; i < CL_VE_NUM_BINS; i++) {
    cl_ve_trim[i] = saved_cl_ve[i];
  }
  if (saved_baro_ok) {
    baro_psi = saved_baro;
  }
  portEXIT_CRITICAL(&dataMux);
}

void saveTripDataToNVS() {
  portENTER_CRITICAL(&dataMux);
  float dfco_us = last_active_inj_pulse_us;
  float dfco_map = last_active_dfco_map_psi;
  float cl_us_psi = cl_inj_us_per_psi;
  bool cl_learned = cl_baseline_learned;
  float ve_trim_snap[CL_VE_NUM_BINS];
  for (int i = 0; i < CL_VE_NUM_BINS; i++) {
    ve_trim_snap[i] = cl_ve_trim[i];
  }
  float baro_snap = baro_psi;
  portEXIT_CRITICAL(&dataMux);

  if (esp_task_wdt_status(nullptr) == ESP_OK) {
    esp_task_wdt_reset();
  }
  Preferences prefs;
  prefs.begin("trip_data", false);
  prefs.putDouble("fuel_d", total_fuel_liters);
  prefs.putDouble("dist_d", total_distance_km);
  prefs.putDouble("saved_d", total_fuel_saved_liters);
  prefs.putFloat("r_int", compounded_r_int);
  prefs.putFloat("avg_d", last_known_avg_l_100km);
  prefs.putFloat("idle_lh", measured_idle_l_per_hr);
  prefs.putFloat("dfco_us", dfco_us);
  prefs.putFloat("dfco_map", dfco_map);
  if (isBaroValid(baro_snap)) {
    prefs.putFloat("baro_psi", baro_snap);
  }
  if (cl_learned) {
    prefs.putFloat("cl_base_v2", cl_us_psi);
    static const char *const ve_keys[CL_VE_NUM_BINS] = {"cl_ve0", "cl_ve1", "cl_ve2", "cl_ve3"};
    for (int i = 0; i < CL_VE_NUM_BINS; i++) {
      prefs.putFloat(ve_keys[i], ve_trim_snap[i]);
    }
  }
  prefs.putFloat("str_r_m", starter_base_r_mohm);
  prefs.putFloat("str_lat", starter_base_lat_ms);
  prefs.putUShort("str_cnt", starter_base_samples);
  prefs.putUInt("str_tot", starter_total_cranks);
  prefs.putUChar("str_strk", starter_degrade_strikes);
  prefs.putUChar("str_flt", (starter_fault_code <= STARTER_FAULT_SOLENOID) ? starter_fault_code : STARTER_OK);
  prefs.end();
  if (esp_task_wdt_status(nullptr) == ESP_OK) {
    esp_task_wdt_reset();
  }
}

float getInjectorDeadTime(float voltage) {
  // Typical Bosch low-impedance injector dead-time (opening delay) vs voltage.
  // During dead-time the solenoid is energizing but the pintle hasn't opened,
  // so no fuel flows. Adjust these values if you bench-test your injectors.
  struct DTPoint {
    float voltage;
    float us;
  };
  static constexpr DTPoint dt[] = {
      {10.0f, 1800.0f}, {11.0f, 1600.0f}, {12.0f, 1400.0f}, {13.0f, 1100.0f},
      {13.5f, 1000.0f}, {14.0f, 900.0f},  {15.0f, 750.0f},  {16.0f, 650.0f},
  };
  static constexpr int N = sizeof(dt) / sizeof(dt[0]);

  if (voltage <= dt[0].voltage)
    return dt[0].us;
  if (voltage >= dt[N - 1].voltage)
    return dt[N - 1].us;

  for (int i = 0; i < N - 1; i++) {
    if (voltage >= dt[i].voltage && voltage <= dt[i + 1].voltage) {
      float x0 = dt[i].voltage, x1 = dt[i + 1].voltage;
      float y0 = dt[i].us, y1 = dt[i + 1].us;
      return y0 + (voltage - x0) * (y1 - y0) / (x1 - x0);
    }
  }
  return 1000.0f; // Fallback
}
