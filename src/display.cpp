#include "display.h"
#include "globals.h"
#include "pushstart.h"
#include "security.h"
#include <ESP_8_BIT_GFX.h>

static bool fuel = false;
static bool cool = false;
static bool speed_on = true;
static bool oil = false;
static bool hot = false;
static bool conn_on = true;
static bool inj_on = true;
static bool chg = false;
static bool chg2 = false;
static uint8_t overspeed_state = 0;
static uint8_t boot_chime = 0;
static bool warningsCacheResetPending = false;

void resetWarningsDisplayCache()
{
  warningsCacheResetPending = true;
}

static const char *adcFailCodeStr(uint8_t code)
{
  switch (code)
  {
  case ADC_ERR_I2C_WR:
    return "WR";
  case ADC_ERR_TIMEOUT:
    return "TO";
  case ADC_ERR_CFG_MUX:
    return "MX";
  case ADC_ERR_I2C_RD:
    return "RD";
  case ADC_ERR_NONPOS:
    return "0V";
  default:
    return "OK";
  }
}

void drawStaticGauge()
{
  tv.drawRect(FUEL_X, FUEL_Y, FUEL_WIDTH, FUEL_HEIGHT, 0xFF);
}

void warnings(unsigned long now)
{
  bool buzzer_state = false;
  static uint8_t priority = 0;
  static bool chargeDiagDrawn = false;
  static char lastChargeDiagStr[32] = "";
  static uint8_t lastChargeDiagColor = 0;
  static bool phoneKeyWarningDrawn = false;
  static bool vac_leak_drawn = false;
  static bool air_filter_drawn = false;
  static bool idle_sw_drawn = false;
  static bool fuel_diag_drawn = false;
  static bool starter_alert_drawn = false;
  static bool ecoStopDrawn = false;
  static bool valetBadgeDrawn = false;
  static bool sleep6hBadgeDrawn = false;

  if (warningsCacheResetPending)
  {
    warningsCacheResetPending = false;
    fuel = false;
    cool = false;
    speed_on = true;
    priority = 0;
    oil = false;
    hot = false;
    conn_on = true;
    inj_on = true;
    chg = false;
    chg2 = false;
    chargeDiagDrawn = false;
    lastChargeDiagStr[0] = '\0';
    lastChargeDiagColor = 0;
    phoneKeyWarningDrawn = false;
    vac_leak_drawn = false;
    air_filter_drawn = false;
    idle_sw_drawn = false;
    fuel_diag_drawn = false;
    starter_alert_drawn = false;
    ecoStopDrawn = false;
    valetBadgeDrawn = false;
    sleep6hBadgeDrawn = false;
    fuel_run = true;
    cool_run = true;
    oil_on = true;
    temp_on = true;
  }
  //------------------------------------------
  if (fuel_level_valid && percent <= LOW_FUEL_LEVEL && lowBlinkState && fuel_run)
  {
    // -------- LOW FUEL warning --------//

    tv.setCursor(FUEL_X, FUEL_Y + FUEL_HEIGHT + 3);
    tv.setTextColor(0xFF);
    tv.setTextSize(2);
    tv.print("LOW");
    tv.setTextSize(1);
    fuel_run = false;
    fuel = true;
  }
  else if (!lowBlinkState && fuel)
  {
    // tv.fillRect(FUEL_X + 20, FUEL_Y - 15 + FUEL_HEIGHT, 36, 16, 0x00);
    tv.fillRect(FUEL_X, FUEL_Y + FUEL_HEIGHT + 3, 36, 16, 0x00);
    fuel = false;
  }
  //------------------------------------------
  if (!coolant_level && lowBlinkState && priority == 0)
  {
    if (cool_run)
    {
      tv.setCursor(WARNING_X + 40, WARNING_Y);
      tv.setTextColor(0xFF);
      tv.print("COOLANT LOW");
      cool_run = false;
      cool = true;
    }
    buzzer_state = 1;
  }
  else if (!lowBlinkState && cool == true)
  {
    tv.fillRect(WARNING_X + 40, WARNING_Y, 66, 8, 0x00);
    cool = false;
  }

  //--------------------------------------------
  // Front MCU is powered only in POS2 (IGN) and driving modes; suppress all Front-MCU-derived
  // warnings and indicators when it is unpowered (SLEEP, STANDBY, ACC) or timed out.
  bool frontMcuPowered = isCanActiveState(currentState);
  bool frontMcuFastLive = frontMcuPowered &&
                          isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS);
  bool frontMcuEnvLive = frontMcuPowered &&
                         isCanPacketFresh(now, lastEnvPacketTime, FRONT_MCU_TIMEOUT_MS);
  bool frontMcuLive = frontMcuPowered &&
                      isCanPacketFresh(now, lastPacketTime, FRONT_MCU_TIMEOUT_MS);

  if (!frontMcuFastLive)
  {
    overspeed_state = 0;
  }
  else if (overspeed_state == 0 &&
           spd >= OVERSPEED_KMH)
  { // -------- over speed warning --------//
    overspeed_state = 1;
    counter = 0;
  }

  if (overspeed_state == 1)
  {
    if (speed_on)
    {
      if (chg || chg2)
      {
        tv.fillRect(WARNING_X + 10, WARNING_Y + 10, 140, 8, 0x00);
        chg = false;
        chg2 = false;
      }
      tv.setCursor(WARNING_X + 30, WARNING_Y + 10);
      tv.setTextColor(0xFF);
      tv.print("OVER SPEED !");
      speed_on = false;
    }
    priority = 1;

    if (lowBlinkState2)
    {
      buzzer_state = 1;
    }
    if (counter > 3)
    {
      overspeed_state = 2;
    }
  }
  else if (overspeed_state == 2 || overspeed_state == 0)
  {
    if (!speed_on)
    {
      tv.fillRect(WARNING_X + 30, WARNING_Y + 10, 72, 8, 0x00);
      speed_on = true;
      priority = 0;
    }
    if (spd < OVERSPEED_KMH)
    {
      overspeed_state = 0;
    }
  }

  //------------------------------------------------
  bool lowOilActive = frontMcuEnvLive && (oil_level_t > 0);
  if (lowOilActive && lowBlinkState && priority == 0)
  {
    if (oil_on)
    {
      tv.setCursor(WARNING_X + 30, WARNING_Y + 18);
      tv.setTextColor(0xFF);
      tv.print("LOW ENGINE OIL");
      oil = true;
      oil_on = false;
    }
    buzzer_state = 1;
  }
  else if ((!lowBlinkState || !lowOilActive) && oil == true)
  {
    tv.fillRect(WARNING_X + 30, WARNING_Y + 18, 84, 8, 0x00);
    oil = false;
  }
  //------------------------------------------------
  bool overheatActive = frontMcuEnvLive && (temp_out >= OVERHEAT_TEMP_C);
  if (overheatActive && lowBlinkState && priority == 0)
  {
    if (temp_on)
    {
      tv.setCursor(WARNING_X + 30, WARNING_Y + 26);
      tv.setTextColor(0xFF);
      tv.print("ENGINE OVERHEAT");
      hot = true;
      temp_on = false;
    }

    buzzer_state = 1;
  }
  else if ((!lowBlinkState || !overheatActive) && hot == true)
  {
    tv.fillRect(WARNING_X + 30, WARNING_Y + 26, 90, 8,
                0x00); // clear old warning
    hot = false;
  }
  // Only diagnose Front MCU CAN connection in POS2 (IGN) or driving states (Front MCU is unpowered in STANDBY/ACC)
  static unsigned long canDiagActiveSince = 0;
  if (!frontMcuPowered)
  {
    canDiagActiveSince = 0;
  }
  else if (canDiagActiveSince == 0)
  {
    canDiagActiveSince = (now != 0) ? now : 1;
  }

  bool frontMcuDisconnected =
      frontMcuPowered &&
      ((now - canDiagActiveSince) >= FRONT_MCU_TIMEOUT_MS) &&
      !frontMcuLive;

  if (frontMcuDisconnected &&
      conn_on)
  { // -----connection check--------------
    tv.setCursor(WARNING_X, WARNING_Y + 34);
    tv.setTextColor(0xFF);
    tv.print("Front MCU Disconnected");
    conn_on = false;
    spd = 0;
  }
  else if (!frontMcuDisconnected && conn_on == false)
  {
    tv.fillRect(WARNING_X, WARNING_Y + 34, 140, 8, 0x00);
    conn_on = true;
  }
  bool injCutShown = frontMcuFastLive && (injector_state == 1);
  if (injCutShown && inj_on == true)
  {
    tv.fillCircle(10, 25, 5, 0x1C);
    inj_on = false;
  }
  else if (inj_on == false && !injCutShown)
  {
    tv.fillCircle(10, 25, 5, 0x00);
    inj_on = true;
  }
  portENTER_CRITICAL(&dataMux);
  uint8_t local_charge_state = charge_state;
  ChargeDiagInfo chargeDiagSnap = lastChargeDiag;
  portEXIT_CRITICAL(&dataMux);

  if (priority == 0)
  {
    uint8_t want_charge_warn = (lowBlinkState && (local_charge_state == 1 || local_charge_state == 2))
                                   ? local_charge_state
                                   : 0;
    uint8_t cur_charge_warn = chg ? 1 : (chg2 ? 2 : 0);

    if (want_charge_warn != cur_charge_warn)
    {
      if (cur_charge_warn != 0)
      {
        tv.fillRect(WARNING_X + 10, WARNING_Y + 10, 140, 8, 0x00);
        chg = false;
        chg2 = false;
      }
      if (want_charge_warn == 1)
      {
        tv.setCursor(WARNING_X + 10, WARNING_Y + 10);
        tv.setTextColor(0xFF);
        tv.print("CHARGING SYSTEM FAIL !");
        chg = true;
      }
      else if (want_charge_warn == 2)
      {
        tv.setCursor(WARNING_X + 40, WARNING_Y + 10);
        tv.setTextColor(0xFF);
        tv.print("BATTERY LOW !");
        chg2 = true;
      }
    }

    if (want_charge_warn != 0)
    {
      buzzer_state = true;
    }
  }

  // -------- Charging Fault Diagnostic Readout (shows exact trip/fault cause; held 45s after recovery) --------//
  static uint32_t lastChargeDiagSeq = 0;
  static ChargeDiagInfo shownChargeDiag = {};
  static unsigned long chargeDiagHoldUntilMs = 0;

  if (chargeDiagSnap.seq != lastChargeDiagSeq)
  {
    lastChargeDiagSeq = chargeDiagSnap.seq;
    shownChargeDiag = chargeDiagSnap;
  }

  bool chargeFaultActive = (local_charge_state == 1 || local_charge_state == 2);
  if (chargeFaultActive && shownChargeDiag.cause != CHARGE_DIAG_NONE)
  {
    chargeDiagHoldUntilMs = now + CHARGE_DIAG_HOLD_MS;
  }

  if (currentState == STATE_CRANKING)
  {
    chargeDiagHoldUntilMs = 0;
  }

  bool showChargeDiag = (currentState != STATE_CRANKING) &&
                        (shownChargeDiag.cause != CHARGE_DIAG_NONE) &&
                        (chargeFaultActive || ((int32_t)(now - chargeDiagHoldUntilMs) < 0));

  if (showChargeDiag)
  {
    char bufDiag[32];
    const char *tag = chargeFaultActive ? "CHG" : "LAST";
    uint8_t diagColor = chargeFaultActive ? 0xFC : 0xFF; // Yellow while active, White while held post-recovery

    switch (shownChargeDiag.cause)
    {
    case CHARGE_DIAG_TRIP_OV:
      snprintf(bufDiag, sizeof(bufDiag), "%s:OV %4.1fV %+3.0fA P%u",
               tag, shownChargeDiag.voltage_v, shownChargeDiag.current_a,
               (unsigned)shownChargeDiag.field_pwm);
      break;
    case CHARGE_DIAG_TRIP_OC:
      snprintf(bufDiag, sizeof(bufDiag), "%s:OC %4.1fV %+3.0fA P%u",
               tag, shownChargeDiag.voltage_v, shownChargeDiag.current_a,
               (unsigned)shownChargeDiag.field_pwm);
      break;
    case CHARGE_DIAG_TRIP_OVOC:
      snprintf(bufDiag, sizeof(bufDiag), "%s:OVC %4.1fV %+3.0fA",
               tag, shownChargeDiag.voltage_v, shownChargeDiag.current_a);
      break;
    case CHARGE_DIAG_TRIP_ADC:
      snprintf(bufDiag, sizeof(bufDiag), "%s:ADC V%s I%s #%u",
               tag,
               adcFailCodeStr(shownChargeDiag.adc_v_err),
               adcFailCodeStr(shownChargeDiag.adc_c_err),
               (unsigned)shownChargeDiag.raw_fails);
      break;
    case CHARGE_DIAG_SUST_OV:
      snprintf(bufDiag, sizeof(bufDiag), "%s:OV2 %4.1fV P%u",
               tag, shownChargeDiag.voltage_v, (unsigned)shownChargeDiag.field_pwm);
      break;
    case CHARGE_DIAG_UNRESP:
      snprintf(bufDiag, sizeof(bufDiag), "%s:OPEN %4.1fV %+3.0fA P%u",
               tag, shownChargeDiag.voltage_v, shownChargeDiag.current_a,
               (unsigned)shownChargeDiag.field_pwm);
      break;
    case CHARGE_DIAG_BATT_LOW:
      snprintf(bufDiag, sizeof(bufDiag), "%s:LOW %4.1fV %+3.0fA P%u",
               tag, shownChargeDiag.voltage_v, shownChargeDiag.current_a,
               (unsigned)shownChargeDiag.field_pwm);
      break;
    default:
      bufDiag[0] = '\0';
      break;
    }

    if (bufDiag[0] != '\0' &&
        (!chargeDiagDrawn || strcmp(bufDiag, lastChargeDiagStr) != 0 || diagColor != lastChargeDiagColor))
    {
      tv.fillRect(38, 90, 184, 8, 0x00);
      tv.setCursor(38, 90);
      tv.setTextColor(diagColor);
      tv.setTextSize(1);
      tv.print(bufDiag);
      strcpy(lastChargeDiagStr, bufDiag);
      lastChargeDiagColor = diagColor;
      chargeDiagDrawn = true;
    }
  }
  else if (chargeDiagDrawn)
  {
    tv.fillRect(38, 90, 184, 8, 0x00);
    lastChargeDiagStr[0] = '\0';
    chargeDiagDrawn = false;
  }

  // -------- Phone Key Detection Warning --------//
  if (!isPhoneAuthorized())
  {
    if (lowBlinkState)
    {
      tv.setCursor(WARNING_X + 25, WARNING_Y + 42);
      tv.setTextColor(0xFF);
      tv.setTextSize(1);
      tv.print("NO KEY DETECTED");
      phoneKeyWarningDrawn = true;
    }
    else if (phoneKeyWarningDrawn)
    {
      tv.fillRect(WARNING_X + 25, WARNING_Y + 42, 100, 8, 0x00);
    }
  }
  else if (phoneKeyWarningDrawn)
  {
    tv.fillRect(WARNING_X + 25, WARNING_Y + 42, 100, 8, 0x00);
    phoneKeyWarningDrawn = false;
  }

  // -------- Vacuum Leak / Engine Health Warning --------//
  // Triggers if manifold vacuum at warm idle remains consistently < 5.0 psi for 5 continuous seconds
  static unsigned long vac_leak_start_ms = 0;
  static bool vac_leak_active = false;

  unsigned long lastVacTime = lastVacPacketTime;
  bool vac_valid = frontMcuPowered &&
                   (lastVacTime != 0) &&
                   isCanPacketFresh(now, lastVacTime, FRONT_MCU_TIMEOUT_MS) &&
                   !map_sensor_fault && isBaroValid();
  bool idle_conditions = (MAP_SENSOR_ENABLED &&
                          currentState == STATE_RUNNING &&
                          rpm >= VAC_LEAK_MIN_RPM && rpm <= VAC_LEAK_MAX_RPM &&
                          spd <= VAC_LEAK_MAX_SPD_KMH &&
                          temp_out >= VAC_LEAK_MIN_TEMP_C &&
                          th_switch_state == 1 &&
                          vac_valid);

  float eff_vac_leak_thresh = getVacLeakThreshPsi();
  float eff_vac_leak_clear = getVacLeakClearPsi();

  if (idle_conditions)
  {
    if (vacuum_psi < eff_vac_leak_thresh)
    {
      if (vac_leak_start_ms == 0)
      {
        vac_leak_start_ms = now;
      }
      else if (now - vac_leak_start_ms >= VAC_LEAK_PERSIST_MS)
      {
        vac_leak_active = true;
      }
    }
    else if (vacuum_psi >= eff_vac_leak_clear)
    {
      vac_leak_start_ms = 0;
      vac_leak_active = false;
    }
  }
  else
  {
    // Auto-clear immediately when exiting idle (e.g. driving away, stepping on gas, or cold engine)
    vac_leak_start_ms = 0;
    vac_leak_active = false;
  }

  if (vac_leak_active && priority == 0)
  {
    if (lowBlinkState)
    {
      if (!vac_leak_drawn)
      {
        tv.setCursor(WARNING_X + 35, WARNING_Y + 50);
        tv.setTextColor(0xFF);
        tv.print("CHECK VACUUM");
        vac_leak_drawn = true;
      }
      // Silent visual warning only (no buzzer)
    }
    else if (vac_leak_drawn)
    {
      tv.fillRect(WARNING_X + 35, WARNING_Y + 50, 78, 8, 0x00);
      vac_leak_drawn = false;
    }
  }
  else if (vac_leak_drawn)
  {
    tv.fillRect(WARNING_X + 35, WARNING_Y + 50, 78, 8, 0x00);
    vac_leak_drawn = false;
  }

  // -------- Air Filter / Intake Restriction Diagnostic --------//
  // Triggers if manifold vacuum at high RPM under wide-open throttle (high inj duty) stays >= 1.8 psi
  static unsigned long air_filter_detect_start_ms = 0;
  static unsigned long air_filter_alert_until_ms = 0;

  bool high_load_wot = (MAP_SENSOR_ENABLED &&
                        currentState == STATE_RUNNING &&
                        rpm >= AIR_FILTER_CHECK_MIN_RPM &&
                        live_inj_duty_cycle >= AIR_FILTER_MIN_INJ_DUTY &&
                        temp_out >= AIR_FILTER_MIN_TEMP_C &&
                        vac_valid);

  if (high_load_wot)
  {
    if (vacuum_psi >= getAirFilterChokeVacPsi())
    {
      if (air_filter_detect_start_ms == 0)
      {
        air_filter_detect_start_ms = now;
      }
      else if (now - air_filter_detect_start_ms >= AIR_FILTER_DETECT_PERSIST_MS)
      {
        air_filter_alert_until_ms = now + AIR_FILTER_ALERT_HOLD_MS;
      }
    }
    else
    {
      air_filter_detect_start_ms = 0;
    }
  }
  else
  {
    air_filter_detect_start_ms = 0;
    if (!MAP_SENSOR_ENABLED || !frontMcuLive || !vac_valid || temp_out < AIR_FILTER_MIN_TEMP_C)
    {
      air_filter_alert_until_ms = 0;
    }
  }

  bool air_filter_active = (now < air_filter_alert_until_ms);

  if (air_filter_active && !vac_leak_active && priority == 0)
  {
    if (lowBlinkState)
    {
      if (!air_filter_drawn)
      {
        tv.setCursor(WARNING_X + 20, WARNING_Y + 50);
        tv.setTextColor(0xFF);
        tv.print("CHECK AIR FILTER");
        air_filter_drawn = true;
      }
      // Silent visual warning only (no buzzer)
    }
    else if (air_filter_drawn)
    {
      tv.fillRect(WARNING_X + 20, WARNING_Y + 50, 98, 8, 0x00);
      air_filter_drawn = false;
    }
  }
  else if (air_filter_drawn)
  {
    tv.fillRect(WARNING_X + 20, WARNING_Y + 50, 98, 8, 0x00);
    air_filter_drawn = false;
  }

  // -------- Idle Switch Misadjustment / Cable Stretch Diagnostic --------//
  // Detects stretched cable or misadjusted microswitch: engine is warm and idling with deep
  // manifold vacuum (>= 7.5 psi), but the throttle microswitch never clicked closed (th_switch_state == 0).
  // Without the switch closing, DFCO fuel-cut is silently disabled on every deceleration!
  static unsigned long idle_sw_fault_start_ms = 0;
  static bool idle_sw_fault_active = false;

  bool idle_sw_conditions = (MAP_SENSOR_ENABLED &&
                             currentState == STATE_RUNNING &&
                             rpm >= VAC_LEAK_MIN_RPM && rpm <= VAC_LEAK_MAX_RPM &&
                             spd <= VAC_LEAK_MAX_SPD_KMH &&
                             temp_out >= VAC_LEAK_MIN_TEMP_C &&
                             vac_valid);

  if (idle_sw_conditions)
  {
    if (vacuum_psi >= getIdleConfirmVacPsi() && th_switch_state == 0)
    {
      if (idle_sw_fault_start_ms == 0)
      {
        idle_sw_fault_start_ms = now;
      }
      else if (now - idle_sw_fault_start_ms >= IDLE_SW_FAULT_PERSIST_MS)
      {
        idle_sw_fault_active = true;
      }
    }
    else if (th_switch_state == 1)
    {
      idle_sw_fault_start_ms = 0;
      idle_sw_fault_active = false;
    }
  }
  else
  {
    idle_sw_fault_start_ms = 0;
    idle_sw_fault_active = false;
  }

  if (idle_sw_fault_active && !vac_leak_active && !air_filter_active && priority == 0)
  {
    if (lowBlinkState)
    {
      if (!idle_sw_drawn)
      {
        tv.setCursor(WARNING_X + 15, WARNING_Y + 50);
        tv.setTextColor(0xFF);
        tv.print("CHECK IDLE SWITCH");
        idle_sw_drawn = true;
      }
      // Silent visual warning only (no buzzer)
    }
    else if (idle_sw_drawn)
    {
      tv.fillRect(WARNING_X + 15, WARNING_Y + 50, 106, 8, 0x00);
      idle_sw_drawn = false;
    }
  }
  else if (idle_sw_drawn)
  {
    tv.fillRect(WARNING_X + 15, WARNING_Y + 50, 106, 8, 0x00);
    idle_sw_drawn = false;
  }

  // -------- Bidirectional Fuel System Diagnostic (Rich FPR Leak vs Lean Fuel Starvation) --------//
  // Normal M111 warm idle net pulse is 3000 - 5000us (3ms - 5ms).
  // 1. Rich / Low Pulse (< 1350us): ECU negative trim pinned; raw fuel entering (torn FPR diaphragm,
  //    dripping/stuck-open injector, blocked fuel return line).
  // 2. Lean / High Pulse (> 6000us / 6ms): ECU positive trim pinned; fuel starvation (weak/dying fuel pump,
  //    clogged fuel filter, FPR stuck open with low rail pressure, partially clogged/varnished injectors).
  static unsigned long fuel_diag_rich_start_ms = 0;
  static unsigned long fuel_diag_lean_start_ms = 0;
  static uint8_t fuel_diag_fault = 0; // 0 = OK, 1 = Rich (FPR leak), 2 = Lean (Fuel pump / filter)

  bool fuel_diag_conditions = (currentState == STATE_RUNNING &&
                               frontMcuLive &&
                               rpm >= VAC_LEAK_MIN_RPM && rpm <= VAC_LEAK_MAX_RPM &&
                               spd <= VAC_LEAK_MAX_SPD_KMH &&
                               temp_out >= FPR_LEAK_MIN_TEMP_C &&
                               th_switch_state == 1 &&
                               injector_state == 0 &&
                               (!MAP_SENSOR_ENABLED || (vac_valid && vacuum_psi >= getIdleConfirmVacPsi())));

  if (fuel_diag_conditions)
  {
    // Rich Check: Abnormally low pulse width (< 1350us)
    if (live_net_pulse_us > 400.0f && live_net_pulse_us < FPR_LEAK_MAX_PULSE_US)
    {
      if (fuel_diag_rich_start_ms == 0)
      {
        fuel_diag_rich_start_ms = now;
      }
      else if (now - fuel_diag_rich_start_ms >= FPR_LEAK_DETECT_PERSIST_MS)
      {
        fuel_diag_fault = 1;
      }
    }
    else if (live_net_pulse_us >= (FPR_LEAK_MAX_PULSE_US + 200.0f))
    {
      fuel_diag_rich_start_ms = 0;
      if (fuel_diag_fault == 1) fuel_diag_fault = 0;
    }

    // Lean Check: Abnormally high pulse width (> 6000us / 6ms)
    if (live_net_pulse_us > FUEL_STARV_MIN_PULSE_US)
    {
      if (fuel_diag_lean_start_ms == 0)
      {
        fuel_diag_lean_start_ms = now;
      }
      else if (now - fuel_diag_lean_start_ms >= FPR_LEAK_DETECT_PERSIST_MS)
      {
        fuel_diag_fault = 2;
      }
    }
    else if (live_net_pulse_us <= (FUEL_STARV_MIN_PULSE_US - 200.0f))
    {
      fuel_diag_lean_start_ms = 0;
      if (fuel_diag_fault == 2) fuel_diag_fault = 0;
    }
  }
  else
  {
    fuel_diag_rich_start_ms = 0;
    fuel_diag_lean_start_ms = 0;
    if (!frontMcuLive || temp_out < FPR_LEAK_MIN_TEMP_C)
    {
      fuel_diag_fault = 0;
    }
  }

  if (fuel_diag_fault > 0 && !vac_leak_active && !air_filter_active && !idle_sw_fault_active && priority == 0)
  {
    if (lowBlinkState)
    {
      if (!fuel_diag_drawn)
      {
        tv.setCursor(WARNING_X + 22, WARNING_Y + 50);
        tv.setTextColor(0xFF);
        if (fuel_diag_fault == 1)
        {
          tv.print("CHECK FPR LEAK");
        }
        else
        {
          tv.print("CHECK FUEL PUMP");
        }
        fuel_diag_drawn = true;
      }
      buzzer_state = 1;
    }
    else if (fuel_diag_drawn)
    {
      tv.fillRect(WARNING_X + 20, WARNING_Y + 50, 96, 8, 0x00);
      fuel_diag_drawn = false;
    }
  }
  else if (fuel_diag_drawn)
  {
    tv.fillRect(WARNING_X + 20, WARNING_Y + 50, 96, 8, 0x00);
    fuel_diag_drawn = false;
  }

  // -------- Starter Motor Degradation Warning --------//
  if (activeStarterAlert != STARTER_OK && (int32_t)(now - starterAlertUntilMs) >= 0)
  {
    activeStarterAlert = STARTER_OK;
  }
  bool starter_alert_active = (activeStarterAlert != STARTER_OK) &&
                              ((int32_t)(now - starterAlertStartMs) >= 0) &&
                              ((int32_t)(now - starterAlertUntilMs) < 0);

  if (starter_alert_active && !vac_leak_active && !air_filter_active &&
      !idle_sw_fault_active && fuel_diag_fault == 0 && priority == 0)
  {
    if (lowBlinkState)
    {
      if (!starter_alert_drawn)
      {
        tv.setTextColor(0xE0); // Red in 8-bit palette
        switch (activeStarterAlert)
        {
        case STARTER_FAULT_HIGH_RES:
          tv.setCursor(WARNING_X + 20, WARNING_Y + 50);
          tv.print("STARTER CONTACTS");
          break;
        case STARTER_FAULT_HIGH_DRAG:
          tv.setCursor(WARNING_X + 15, WARNING_Y + 50);
          tv.print("STARTER HIGH DRAG");
          break;
        case STARTER_FAULT_SOLENOID:
          tv.setCursor(WARNING_X + 26, WARNING_Y + 50);
          tv.print("SOLENOID DELAY");
          break;
        case STARTER_FAULT_NO_CRANK:
          tv.setCursor(WARNING_X + 20, WARNING_Y + 50);
          tv.print("STARTER NO CRANK");
          break;
        case STARTER_FAULT_SLIP:
          tv.setCursor(WARNING_X + 20, WARNING_Y + 50);
          tv.print("STARTER SLIPPING");
          break;
        default:
          break;
        }
        starter_alert_drawn = true;
      }
    }
    else if (starter_alert_drawn)
    {
      tv.fillRect(WARNING_X + 15, WARNING_Y + 50, 108, 8, 0x00);
      starter_alert_drawn = false;
    }
  }
  else if (starter_alert_drawn)
  {
    tv.fillRect(WARNING_X + 15, WARNING_Y + 50, 108, 8, 0x00);
    starter_alert_drawn = false;
  }

  // -------- Auto Start-Stop Active Indicator --------//
  if (currentState == STATE_AUTO_STOP)
  {
    if (!ecoStopDrawn)
    {
      tv.setCursor(WARNING_X + 35, WARNING_Y + 60);
      tv.setTextColor(0x1C); // Green in 8-bit palette
      tv.print("[A] ECO STOP");
      ecoStopDrawn = true;
    }
  }
  else if (ecoStopDrawn)
  {
    tv.fillRect(WARNING_X + 35, WARNING_Y + 60, 90, 8, 0x00);
    ecoStopDrawn = false;
  }

  // -------- Valet Mode & Extended 6H Sleep HUD Badges --------//
  if (setting_valet_mode)
  {
    if (!valetBadgeDrawn)
    {
      tv.fillRect(194, 52, 34, 11, 0xFC);
      tv.setCursor(196, 54);
      tv.setTextColor(0x00);
      tv.setTextSize(1);
      tv.print("VALET");
      valetBadgeDrawn = true;
    }
  }
  else if (valetBadgeDrawn)
  {
    tv.fillRect(194, 52, 34, 11, 0x00);
    valetBadgeDrawn = false;
  }

  if (extendedSleepActive)
  {
    if (!sleep6hBadgeDrawn)
    {
      tv.setCursor(196, 66);
      tv.setTextColor(0x1F, 0x00);
      tv.setTextSize(1);
      tv.print("SLP 6H");
      sleep6hBadgeDrawn = true;
    }
  }
  else if (sleep6hBadgeDrawn)
  {
    tv.fillRect(196, 66, 38, 8, 0x00);
    sleep6hBadgeDrawn = false;
  }

  // -------- ECO Open-Loop Enrichment Pulsing Warning Beep --------//
  static unsigned long eco_beep_timer = 0;
  static bool eco_beep_state = false;
  if (eco_beep_active)
  {
    unsigned long interval = eco_beep_state ? ECO_BEEP_ON_MS : ECO_BEEP_OFF_MS;
    if (now - eco_beep_timer >= interval)
    {
      eco_beep_state = !eco_beep_state;
      eco_beep_timer = now;
    }
    if (eco_beep_state)
    {
      buzzer_state = 1;
    }
  }
  else
  {
    eco_beep_state = true; // Ready to sound immediately once the ECO buzzer delay elapses
    eco_beep_timer = now;
  }

  //---------- ring boot chime  ---------
  if (now >= 1000 && boot_chime <= 70)
  {
    boot_chime++;
    buzzer_state = true;
  }
  if (!isTonePlaying())
  {
    digitalWrite(buzzer_pin, buzzer_state ? HIGH : LOW);
  }
}
