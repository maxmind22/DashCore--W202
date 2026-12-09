#include "menu.h"
#include "config.h"
#include "fuel.h"
#include "globals.h"
#include "pushstart.h"
#include "security.h"
#include <ESP_8_BIT_GFX.h>
#include <Preferences.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <stdio.h>
#include <string.h>

// 8-bit RGB332 palette colors used across ESP_8_BIT_GFX
static constexpr uint8_t COLOR_BLACK = 0x00;
static constexpr uint8_t COLOR_WHITE = 0xFF;
static constexpr uint8_t COLOR_RED = 0xE0;
static constexpr uint8_t COLOR_GREEN = 0x1C;
static constexpr uint8_t COLOR_YELLOW = 0xFC;
static constexpr uint8_t COLOR_CYAN = 0x1F;
static constexpr uint8_t COLOR_GRAY = 0x92;

static constexpr uint8_t MENU_VISIBLE_ROWS = 8;
static constexpr int16_t MENU_BAR_X = 16;
static constexpr int16_t MENU_BAR_Y = 196;
static constexpr int16_t MENU_BAR_W = 224;
static constexpr int16_t MENU_BAR_H = 10;

enum MenuMode : uint8_t
{
  MENU_CLOSED = 0,
  MENU_LIST,
  MENU_CONFIRM,
  MENU_DIAGNOSTICS,
  MENU_PAIRING
};

enum MenuItemId : uint8_t
{
  MENU_ITEM_EXIT = 0,
  MENU_ITEM_AUTO_LOCK,
  MENU_ITEM_RESET_TRIP,
  MENU_ITEM_VALET_MODE,
  MENU_ITEM_AUTO_STOP,
  MENU_ITEM_SLEEP_6H,
  MENU_ITEM_PAIR_PHONE,
  MENU_ITEM_DIAGNOSTICS,
  MENU_ITEM_COUNT
};

struct MenuItemDef
{
  MenuItemId id;
  const char *label;
  bool allowedInValet;
};

static constexpr MenuItemDef kMenuItems[MENU_ITEM_COUNT] = {
    {MENU_ITEM_EXIT, "EXIT", true},
    {MENU_ITEM_AUTO_LOCK, "AUTO-LOCK", false},
    {MENU_ITEM_RESET_TRIP, "RESET TRIP", false},
    {MENU_ITEM_VALET_MODE, "VALET MODE", false},
    {MENU_ITEM_AUTO_STOP, "AUTO STOP", false},
    {MENU_ITEM_SLEEP_6H, "SLEEP 6 HRS", false},
    {MENU_ITEM_PAIR_PHONE, "PAIR PHONE", false},
    {MENU_ITEM_DIAGNOSTICS, "DIAGNOSTICS", true},
};

static bool isMenuItemAllowed(uint8_t idx)
{
  if (idx >= MENU_ITEM_COUNT)
  {
    return false;
  }
  return (!setting_valet_mode) || isOwnerAuthenticated() || kMenuItems[idx].allowedInValet;
}

static MenuMode menuMode = MENU_CLOSED;
static uint8_t selectedIndex = 0;
static uint8_t scrollOffset = 0;
static unsigned long selectStartMs = 0;
static unsigned long subScreenStartMs = 0;
static unsigned long lastDiagDrawMs = 0;
static bool needsFullRedraw = false;
static bool menuJustClosed = false;

static char confirmMsg[32] = "";
static int8_t lastCountdownSec = -1;
static int16_t lastBarFillW = -1;
static uint8_t lastPairStatusDrawn = 255;

void loadSettingsFromNVS()
{
  Preferences prefs;
  if (prefs.begin("dash_cfg", true))
  {
    setting_auto_lock = prefs.getBool("auto_lock", true);
    setting_valet_mode = prefs.getBool("valet", false);
    setting_auto_stop = prefs.getBool("auto_stop", AUTO_STOP_ENABLED);
    prefs.end();
  }
}

void saveSettingsToNVS()
{
  if (esp_task_wdt_status(nullptr) == ESP_OK)
  {
    esp_task_wdt_reset();
  }
  Preferences prefs;
  if (prefs.begin("dash_cfg", false))
  {
    prefs.putBool("auto_lock", setting_auto_lock);
    prefs.putBool("valet", setting_valet_mode);
    prefs.putBool("auto_stop", setting_auto_stop);
    prefs.end();
  }
  if (esp_task_wdt_status(nullptr) == ESP_OK)
  {
    esp_task_wdt_reset();
  }
}

bool isMenuActive()
{
  return menuMode != MENU_CLOSED;
}

bool consumeMenuJustClosed()
{
  bool closed = menuJustClosed;
  menuJustClosed = false;
  return closed;
}

static void showConfirmScreen(const char *msg, unsigned long now)
{
  snprintf(confirmMsg, sizeof(confirmMsg), "%s", msg ? msg : "DONE");
  menuMode = MENU_CONFIRM;
  subScreenStartMs = now;
  needsFullRedraw = true;
}

void openMenu(unsigned long now)
{
  if (setting_valet_mode && !isOwnerAuthenticated())
  {
    startOwnerPassiveScanForValet();
    now = millis();
  }
  menuMode = MENU_LIST;
  selectedIndex = 0;
  scrollOffset = 0;
  selectStartMs = now;
  needsFullRedraw = true;
  menuJustClosed = false;
  lastCountdownSec = -1;
  lastBarFillW = -1;
  playMenuTone(1, 80, 0, now);
}

void closeMenu(unsigned long now)
{
  stopOwnerPassiveScanForValet();
  if (menuMode == MENU_PAIRING || isBLEPairingMode())
  {
    stopBLEPairingMode();
  }
  menuMode = MENU_CLOSED;
  menuJustClosed = true;
  standbyStartTime = now;
  lastCountdownSec = -1;
  lastBarFillW = -1;
  lastPairStatusDrawn = 255;
}

void onMenuShortPress(unsigned long now)
{
  if (menuMode == MENU_LIST)
  {
    for (uint8_t step = 0; step < MENU_ITEM_COUNT; step++)
    {
      selectedIndex = (uint8_t)((selectedIndex + 1) % MENU_ITEM_COUNT);
      if (isMenuItemAllowed(selectedIndex))
      {
        break;
      }
    }
    if (selectedIndex < scrollOffset)
    {
      scrollOffset = selectedIndex;
    }
    else if (selectedIndex >= scrollOffset + MENU_VISIBLE_ROWS)
    {
      scrollOffset = (uint8_t)(selectedIndex - MENU_VISIBLE_ROWS + 1);
    }
    selectStartMs = now;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    lastBarFillW = -1;
    playMenuTone(1, 30, 0, now);
  }
  else if (menuMode == MENU_DIAGNOSTICS || menuMode == MENU_CONFIRM || menuMode == MENU_PAIRING)
  {
    playMenuTone(1, 50, 0, now);
    closeMenu(now);
  }
}

void onMenuLongPress(unsigned long now)
{
  if (menuMode != MENU_CLOSED)
  {
    playMenuTone(1, 50, 0, now);
    closeMenu(now);
  }
}

static const char *getStateTag()
{
  switch (currentState)
  {
  case STATE_ACC:
    return "ACC";
  case STATE_IGNITION:
    return "IGN";
  default:
    return "STBY";
  }
}

static void getItemValueStr(MenuItemId id, char *out, size_t outSize, uint8_t &outColor)
{
  switch (id)
  {
  case MENU_ITEM_EXIT:
    snprintf(out, outSize, "[ESC]");
    outColor = COLOR_CYAN;
    break;
  case MENU_ITEM_AUTO_LOCK:
    snprintf(out, outSize, setting_auto_lock ? "[ON ]" : "[OFF]");
    outColor = setting_auto_lock ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_RESET_TRIP:
    snprintf(out, outSize, "[RUN]");
    outColor = COLOR_CYAN;
    break;
  case MENU_ITEM_VALET_MODE:
    snprintf(out, outSize, setting_valet_mode ? "[ON ]" : "[OFF]");
    outColor = setting_valet_mode ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_AUTO_STOP:
    snprintf(out, outSize, setting_auto_stop ? "[ON ]" : "[OFF]");
    outColor = setting_auto_stop ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_SLEEP_6H:
    snprintf(out, outSize, extendedSleepActive ? "[ON ]" : "[OFF]");
    outColor = extendedSleepActive ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_PAIR_PHONE:
  case MENU_ITEM_DIAGNOSTICS:
    snprintf(out, outSize, "[ > ]");
    outColor = COLOR_CYAN;
    break;
  default:
    snprintf(out, outSize, "");
    outColor = COLOR_WHITE;
    break;
  }
}

static void activateSelectedItem(unsigned long now)
{
  if (!isMenuItemAllowed(selectedIndex))
  {
    playMenuTone(2, 100, 100, now);
    showConfirmScreen("LOCKED: VALET MODE", now);
    return;
  }

  MenuItemId id = kMenuItems[selectedIndex].id;
  switch (id)
  {
  case MENU_ITEM_EXIT:
    playMenuTone(1, 50, 0, now);
    closeMenu(now);
    break;

  case MENU_ITEM_AUTO_LOCK:
  {
    setting_auto_lock = !setting_auto_lock;
    saveSettingsToNVS();
    unsigned long afterNow = millis();
    playMenuTone(2, 70, 70, afterNow);
    showConfirmScreen(setting_auto_lock ? "AUTO-LOCK: ON" : "AUTO-LOCK: OFF", afterNow);
    break;
  }

  case MENU_ITEM_RESET_TRIP:
  {
    resetFuelTripData(now, false);
    unsigned long afterNow = millis();
    playMenuTone(2, 70, 70, afterNow);
    showConfirmScreen("TRIP DATA RESET!", afterNow);
    break;
  }

  case MENU_ITEM_VALET_MODE:
  {
    setting_valet_mode = !setting_valet_mode;
    saveSettingsToNVS();
    syncAuthStateAfterValetChange();
    unsigned long afterNow = millis();
    playMenuTone(2, 70, 70, afterNow);
    showConfirmScreen(setting_valet_mode ? "VALET MODE: ON" : "VALET MODE: OFF", afterNow);
    break;
  }

  case MENU_ITEM_AUTO_STOP:
  {
    setting_auto_stop = !setting_auto_stop;
    saveSettingsToNVS();
    unsigned long afterNow = millis();
    playMenuTone(2, 70, 70, afterNow);
    showConfirmScreen(setting_auto_stop ? "AUTO STOP: ON" : "AUTO STOP: OFF", afterNow);
    break;
  }

  case MENU_ITEM_SLEEP_6H:
    extendedSleepActive = !extendedSleepActive;
    if (extendedSleepActive)
    {
      standbyStartTime = now;
    }
    playMenuTone(2, 70, 70, now);
    showConfirmScreen(extendedSleepActive ? "SLEEP: 6 HOURS" : "SLEEP: NORMAL", now);
    break;

  case MENU_ITEM_PAIR_PHONE:
  {
    startBLEPairingMode(now);
    unsigned long afterNow = millis();
    playMenuTone(2, 60, 60, afterNow);
    menuMode = MENU_PAIRING;
    subScreenStartMs = afterNow;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    lastBarFillW = -1;
    lastPairStatusDrawn = 255;
    break;
  }

  case MENU_ITEM_DIAGNOSTICS:
    playMenuTone(1, 60, 0, now);
    menuMode = MENU_DIAGNOSTICS;
    subScreenStartMs = now;
    lastDiagDrawMs = 0;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    break;

  default:
    closeMenu(now);
    break;
  }
}

static void drawProgressBar(unsigned long elapsedMs, unsigned long totalMs, uint8_t fillColor, bool forceReset)
{
  const int16_t innerMaxW = MENU_BAR_W - 4;
  int16_t fillW = (int16_t)((elapsedMs * (unsigned long)innerMaxW) / totalMs);
  if (fillW < 0)
    fillW = 0;
  if (fillW > innerMaxW)
    fillW = innerMaxW;

  if (forceReset || lastBarFillW < 0 || fillW < lastBarFillW)
  {
    tv.fillRect(MENU_BAR_X + 2, MENU_BAR_Y + 2, innerMaxW, MENU_BAR_H - 4, COLOR_BLACK);
    if (fillW > 0)
    {
      tv.fillRect(MENU_BAR_X + 2, MENU_BAR_Y + 2, fillW, MENU_BAR_H - 4, fillColor);
    }
    lastBarFillW = fillW;
  }
  else if (fillW > lastBarFillW)
  {
    tv.fillRect(MENU_BAR_X + 2 + lastBarFillW, MENU_BAR_Y + 2,
                fillW - lastBarFillW, MENU_BAR_H - 4, fillColor);
    lastBarFillW = fillW;
  }
}

static void renderMenuList(unsigned long now)
{
  static bool lastOwnerAuth = false;
  bool ownerAuthNow = isOwnerAuthenticated();
  if (ownerAuthNow != lastOwnerAuth)
  {
    lastOwnerAuth = ownerAuthNow;
    needsFullRedraw = true;
  }

  unsigned long elapsed = now - selectStartMs;
  if (elapsed >= MENU_ACTIVATE_MS)
  {
    activateSelectedItem(now);
    if (menuMode != MENU_LIST)
    {
      return;
    }
  }

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    // Header
    tv.setCursor(16, 18);
    tv.setTextColor(setting_valet_mode ? COLOR_YELLOW : COLOR_WHITE);
    tv.print(setting_valet_mode ? "MENU (VALET)" : "SETTINGS MENU");

    char hdrRight[20];
    snprintf(hdrRight, sizeof(hdrRight), "%s %u/%u",
             getStateTag(), (unsigned)(selectedIndex + 1), (unsigned)MENU_ITEM_COUNT);
    int16_t rx = 240 - (int16_t)(strlen(hdrRight) * 6);
    tv.setCursor(rx, 18);
    tv.setTextColor(COLOR_CYAN);
    tv.print(hdrRight);

    tv.drawFastHLine(14, 33, 228, COLOR_GRAY);

    // Scroll-up indicator if needed
    if (scrollOffset > 0)
    {
      tv.setCursor(236, 36);
      tv.setTextColor(COLOR_CYAN);
      tv.print("^");
    }

    // Visible items
    for (uint8_t row = 0; row < MENU_VISIBLE_ROWS; row++)
    {
      uint8_t idx = (uint8_t)(scrollOffset + row);
      if (idx >= MENU_ITEM_COUNT)
        break;

      int16_t y = (int16_t)(38 + row * 16);
      bool selected = (idx == selectedIndex);
      bool allowed = isMenuItemAllowed(idx);

      char valStr[10];
      uint8_t valColor = COLOR_WHITE;
      if (!allowed)
      {
        snprintf(valStr, sizeof(valStr), "[LCK]");
        valColor = COLOR_GRAY;
      }
      else
      {
        getItemValueStr(kMenuItems[idx].id, valStr, sizeof(valStr), valColor);
      }

      if (selected)
      {
        tv.fillRect(14, y - 2, 228, 13, COLOR_YELLOW);
        tv.setTextColor(COLOR_BLACK);
        tv.setCursor(18, y);
        tv.print(">");
        tv.setCursor(28, y);
        tv.print(kMenuItems[idx].label);
        if (valStr[0] != '\0')
        {
          tv.setCursor(204, y);
          tv.print(valStr);
        }
      }
      else
      {
        tv.setTextColor(allowed ? COLOR_WHITE : COLOR_GRAY);
        tv.setCursor(28, y);
        tv.print(kMenuItems[idx].label);
        if (valStr[0] != '\0')
        {
          tv.setTextColor(valColor);
          tv.setCursor(204, y);
          tv.print(valStr);
        }
      }
    }

    // Scroll-down indicator if needed
    if (scrollOffset + MENU_VISIBLE_ROWS < MENU_ITEM_COUNT)
    {
      tv.setCursor(236, 168);
      tv.setTextColor(COLOR_CYAN);
      tv.print("v");
    }

    tv.drawFastHLine(14, 178, 228, COLOR_GRAY);

    // Footer instructions
    tv.setCursor(16, 184);
    tv.setTextColor(COLOR_GRAY);
    tv.print("TAP:NEXT  HOLD:EXIT");

    // Progress bar outline
    tv.drawRect(MENU_BAR_X, MENU_BAR_Y, MENU_BAR_W, MENU_BAR_H, COLOR_WHITE);

    needsFullRedraw = false;
    lastCountdownSec = -1;
    lastBarFillW = -1;
  }

  unsigned long remainingMs = (elapsed < MENU_ACTIVATE_MS) ? (MENU_ACTIVATE_MS - elapsed) : 0;
  int8_t remSec = (int8_t)((remainingMs + 999UL) / 1000UL);
  if (remSec < 1)
    remSec = 1;
  if (remSec != lastCountdownSec)
  {
    lastCountdownSec = remSec;
    char cdBuf[12];
    const char *verb = (kMenuItems[selectedIndex].id == MENU_ITEM_EXIT) ? "EXIT" : "ACT";
    snprintf(cdBuf, sizeof(cdBuf), "%s: %ds", verb, (int)remSec);
    tv.fillRect(178, 184, 64, 8, COLOR_BLACK);
    tv.setCursor(184, 184);
    tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    tv.print(cdBuf);
  }

  uint8_t barColor = (kMenuItems[selectedIndex].id == MENU_ITEM_EXIT) ? COLOR_CYAN : COLOR_YELLOW;
  drawProgressBar(elapsed, MENU_ACTIVATE_MS, barColor, false);
}

static void renderConfirmScreen(unsigned long now)
{
  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.drawRect(24, 84, 208, 56, COLOR_GREEN);
    tv.drawRect(25, 85, 206, 54, COLOR_GREEN);

    int16_t msgW = (int16_t)(strlen(confirmMsg) * 6);
    int16_t msgX = (256 - msgW) / 2;
    if (msgX < 28)
      msgX = 28;
    tv.setCursor(msgX, 100);
    tv.setTextColor(COLOR_WHITE);
    tv.print(confirmMsg);

    const char *sub = "RETURNING TO HUD...";
    int16_t subX = (256 - (int16_t)(strlen(sub) * 6)) / 2;
    tv.setCursor(subX, 120);
    tv.setTextColor(COLOR_GRAY);
    tv.print(sub);

    needsFullRedraw = false;
  }

  if (now - subScreenStartMs >= MENU_CONFIRM_MS)
  {
    closeMenu(now);
  }
}

static const char *resetReasonShortStr(esp_reset_reason_t r)
{
  switch (r)
  {
  case ESP_RST_POWERON:   return "PWRON";
  case ESP_RST_EXT:       return "EXT";
  case ESP_RST_SW:        return "SW";
  case ESP_RST_PANIC:     return "PANIC";
  case ESP_RST_INT_WDT:   return "IWDT";
  case ESP_RST_TASK_WDT:  return "TWDT";
  case ESP_RST_WDT:       return "WDT";
  case ESP_RST_DEEPSLEEP: return "SLEEP";
  case ESP_RST_BROWNOUT:  return "BROWN";
  case ESP_RST_SDIO:      return "SDIO";
  default:                return "UNK";
  }
}

static const char *starterFaultShortStr(uint8_t fault)
{
  switch (fault)
  {
  case STARTER_FAULT_HIGH_RES: return "HRES";
  case STARTER_FAULT_HIGH_DRAG: return "DRAG";
  case STARTER_FAULT_SOLENOID: return "SOL";
  case STARTER_FAULT_NO_CRANK: return "NOCR";
  case STARTER_FAULT_SLIP: return "SLIP";
  default: return "OK";
  }
}

static const char *chargeCauseShortStr(uint8_t cause)
{
  switch (cause)
  {
  case CHARGE_DIAG_TRIP_OV:   return "OV";
  case CHARGE_DIAG_TRIP_OC:   return "OC";
  case CHARGE_DIAG_TRIP_OVOC: return "OVC";
  case CHARGE_DIAG_TRIP_ADC:  return "ADC";
  case CHARGE_DIAG_SUST_OV:   return "OV2";
  case CHARGE_DIAG_UNRESP:    return "OPEN";
  case CHARGE_DIAG_BATT_LOW:  return "LOW";
  default:                    return "NONE";
  }
}

static void drawDiagLine(uint8_t row, const char *text, uint8_t color)
{
  int16_t y = (int16_t)(40 + row * 14);
  tv.fillRect(14, y, 228, 8, COLOR_BLACK);
  tv.setCursor(14, y);
  tv.setTextColor(color, COLOR_BLACK);
  tv.print(text);
}

static void renderDiagnosticsScreen(unsigned long now)
{
  unsigned long elapsed = now - subScreenStartMs;
  if (elapsed >= MENU_DIAG_TIMEOUT_MS)
  {
    closeMenu(now);
    return;
  }

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.setCursor(14, 18);
    tv.setTextColor(COLOR_CYAN);
    tv.print("SYSTEM DIAGNOSTICS");

    tv.drawFastHLine(14, 31, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 174, 228, COLOR_GRAY);

    tv.setCursor(14, 184);
    tv.setTextColor(COLOR_GRAY);
    tv.print("PRESS BTN TO EXIT");

    needsFullRedraw = false;
    lastDiagDrawMs = 0;
    lastCountdownSec = -1;
  }

  if (lastDiagDrawMs == 0 || (now - lastDiagDrawMs >= 500UL))
  {
    lastDiagDrawMs = now;

    portENTER_CRITICAL(&dataMux);
    float vFilt = voltage_filtered;
    float iFilt = current_A_filtered;
    ChargeDiagInfo chgSnap = lastChargeDiag;
    float baroSnap = baro_psi;
    float vacSnap = vacuum_psi;
    bool mapFaultSnap = map_sensor_fault;
    unsigned long lastVacSnap = lastVacPacketTime;
    float clBaseSnap = cl_inj_us_per_psi;
    bool clLearnedSnap = cl_baseline_learned;
    unsigned long lastPktSnap = lastPacketTime;
    uint16_t rpmSnap = rpm;
    uint32_t canDropSnap = can_rx_dropped_frames;
    uint32_t canDupSnap = can_rx_duplicate_frames;
    uint16_t frontRstSnap = front_mcu_reset_count;
    portEXIT_CRITICAL(&dataMux);

    char line[40];

    // 1. Battery
    snprintf(line, sizeof(line), "BATT: %4.1fV %+4.0fA Ri:%4.1fm",
             vFilt, iFilt, compounded_r_int);
    drawDiagLine(0, line, COLOR_WHITE);

    // 2. Starter
    uint8_t strColor = (starter_fault_code != STARTER_OK) ? COLOR_RED
                       : ((starter_base_samples >= STARTER_LEARN_MIN_STARTS) ? COLOR_GREEN : COLOR_WHITE);
    if (starter_base_samples >= STARTER_LEARN_MIN_STARTS)
    {
      snprintf(line, sizeof(line), "STR : %3.0fm %3.0fms #%lu %s",
               starter_base_r_mohm, starter_base_lat_ms,
               (unsigned long)starter_total_cranks,
               starterFaultShortStr(starter_fault_code));
    }
    else
    {
      snprintf(line, sizeof(line), "STR : L%u/%u #%lu %s",
               (unsigned)starter_base_samples, (unsigned)STARTER_LEARN_MIN_STARTS,
               (unsigned long)starter_total_cranks,
               starterFaultShortStr(starter_fault_code));
    }
    drawDiagLine(1, line, strColor);

    // 3. Fuel / Closed-loop baseline
    snprintf(line, sizeof(line), "FUEL: CL %4.0fu(%c) IDL %4.2f",
             clBaseSnap, clLearnedSnap ? 'L' : 'D', measured_idle_l_per_hr);
    drawDiagLine(2, line, COLOR_WHITE);

    // 4. MAP / Vacuum
    bool canActive = isCanActiveState(currentState);
    bool vacFresh = canActive && (lastVacSnap != 0) &&
                    isCanPacketFresh(now, lastVacSnap, FRONT_MCU_CAN_TIMEOUT_MS);
    if (mapFaultSnap)
    {
      snprintf(line, sizeof(line), "MAP : SENSOR FAULT");
      drawDiagLine(3, line, COLOR_RED);
    }
    else if (vacFresh)
    {
      snprintf(line, sizeof(line), "MAP : BARO %4.1f  VAC %4.1f", baroSnap, vacSnap);
      drawDiagLine(3, line, COLOR_WHITE);
    }
    else if (baroSnap >= 8.0f && baroSnap <= 16.5f)
    {
      snprintf(line, sizeof(line), "MAP : BARO %4.1f  VAC ---", baroSnap);
      drawDiagLine(3, line, COLOR_GRAY);
    }
    else
    {
      snprintf(line, sizeof(line), "MAP : BARO ---   VAC ---");
      drawDiagLine(3, line, COLOR_GRAY);
    }

    // 5. Last charge fault
    if (chgSnap.cause == CHARGE_DIAG_NONE)
    {
      snprintf(line, sizeof(line), "CHG : NONE");
      drawDiagLine(4, line, COLOR_GREEN);
    }
    else if (chgSnap.cause == CHARGE_DIAG_TRIP_ADC)
    {
      snprintf(line, sizeof(line), "CHG : ADC V%u I%u #%u",
               (unsigned)chgSnap.adc_v_err, (unsigned)chgSnap.adc_c_err,
               (unsigned)chgSnap.raw_fails);
      drawDiagLine(4, line, COLOR_YELLOW);
    }
    else
    {
      snprintf(line, sizeof(line), "CHG : %-4s %4.1fV %+3.0fA P%u",
               chargeCauseShortStr(chgSnap.cause),
               chgSnap.voltage_v, chgSnap.current_a, (unsigned)chgSnap.field_pwm);
      drawDiagLine(4, line, COLOR_YELLOW);
    }

    // 6. Security
    const char *authSrc = setting_valet_mode ? "VALET"
                          : (phoneAuthBypassed ? "BYPASS"
                             : (phoneAuthorized ? "PHONE" : "NONE"));
    snprintf(line, sizeof(line), "SEC : %-6s  KEYS:%u/%u",
             authSrc, (unsigned)getPersistedIRKCount(), (unsigned)getMaxPersistedIRKs());
    drawDiagLine(5, line, setting_valet_mode ? COLOR_YELLOW : COLOR_WHITE);

    // 7. Active config
    snprintf(line, sizeof(line), "CFG : LCK:%s AST:%s SLP:%s",
             setting_auto_lock ? "ON" : "OF",
             setting_auto_stop ? "ON" : "OF",
             extendedSleepActive ? "6H" : "1H");
    drawDiagLine(6, line, COLOR_WHITE);

    // 8. System reset reason & internal heap
    uint32_t freeIntKb = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024U);
    snprintf(line, sizeof(line), "SYS : RST:%-5s  HP:%3luK",
             resetReasonShortStr(bootResetReason), (unsigned long)freeIntKb);
    drawDiagLine(7, line, COLOR_WHITE);

    // 9. CAN link status
    if (!canActive)
    {
      if (frontRstSnap > 0)
      {
        snprintf(line, sizeof(line), "CAN : OFF(%s) D:%lu R:%lu RST:%u",
                 getStateTag(), (unsigned long)canDropSnap, (unsigned long)canDupSnap,
                 (unsigned)frontRstSnap);
        drawDiagLine(8, line, COLOR_YELLOW);
      }
      else
      {
        snprintf(line, sizeof(line), "CAN : OFF (%s) D:%lu R:%lu",
                 getStateTag(), (unsigned long)canDropSnap, (unsigned long)canDupSnap);
        drawDiagLine(8, line, COLOR_GRAY);
      }
    }
    else if (isCanPacketFresh(now, lastPktSnap, FRONT_MCU_TIMEOUT_MS))
    {
      if (frontRstSnap > 0)
      {
        snprintf(line, sizeof(line), "CAN : LIVE %u D:%lu R:%lu RST:%u",
                 (unsigned)rpmSnap, (unsigned long)canDropSnap, (unsigned long)canDupSnap,
                 (unsigned)frontRstSnap);
        drawDiagLine(8, line, COLOR_YELLOW);
      }
      else
      {
        snprintf(line, sizeof(line), "CAN : LIVE RPM:%u D:%lu R:%lu",
                 (unsigned)rpmSnap, (unsigned long)canDropSnap, (unsigned long)canDupSnap);
        drawDiagLine(8, line, COLOR_GREEN);
      }
    }
    else
    {
      if (frontRstSnap > 0)
      {
        snprintf(line, sizeof(line), "CAN : TIMEOUT D:%lu R:%lu RST:%u",
                 (unsigned long)canDropSnap, (unsigned long)canDupSnap,
                 (unsigned)frontRstSnap);
      }
      else
      {
        snprintf(line, sizeof(line), "CAN : TIMEOUT D:%lu R:%lu",
                 (unsigned long)canDropSnap, (unsigned long)canDupSnap);
      }
      drawDiagLine(8, line, COLOR_RED);
    }
  }

  unsigned long remainingMs = MENU_DIAG_TIMEOUT_MS - elapsed;
  int8_t remSec = (int8_t)((remainingMs + 999UL) / 1000UL);
  if (remSec < 1)
    remSec = 1;
  if (remSec != lastCountdownSec)
  {
    lastCountdownSec = remSec;
    char cdBuf[10];
    snprintf(cdBuf, sizeof(cdBuf), "%2ds", (int)remSec);
    tv.fillRect(216, 184, 28, 8, COLOR_BLACK);
    tv.setCursor(218, 184);
    tv.setTextColor(COLOR_CYAN, COLOR_BLACK);
    tv.print(cdBuf);
  }
}

static void renderPairingScreen(unsigned long now)
{
  BlePairingStatus st = getBLEPairingStatus();
  if (st == BLE_PAIR_SUCCESS)
  {
    stopBLEPairingMode();
    showConfirmScreen("PHONE PAIRED & SAVED!", now);
    return;
  }
  if (st == BLE_PAIR_ALREADY_KNOWN)
  {
    stopBLEPairingMode();
    showConfirmScreen("PHONE ALREADY SAVED!", now);
    return;
  }

  unsigned long elapsed = now - subScreenStartMs;
  if (elapsed >= MENU_PAIR_TIMEOUT_MS)
  {
    stopBLEPairingMode();
    showConfirmScreen("PAIRING TIMED OUT", now);
    return;
  }

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.setCursor(16, 20);
    tv.setTextColor(COLOR_CYAN);
    tv.print("PAIR NEW PHONE");
    tv.drawFastHLine(14, 34, 228, COLOR_GRAY);

    char buf[38];
    snprintf(buf, sizeof(buf), "BT NAME: %.24s", getBLEDeviceName());
    tv.setCursor(16, 52);
    tv.setTextColor(COLOR_WHITE);
    tv.print(buf);

    snprintf(buf, sizeof(buf), "SAVED KEYS: %u/%u",
             (unsigned)getPersistedIRKCount(), (unsigned)getMaxPersistedIRKs());
    tv.setCursor(16, 70);
    tv.setTextColor(COLOR_WHITE);
    tv.print(buf);

    tv.setCursor(16, 94);
    tv.setTextColor(COLOR_GRAY);
    tv.print("PAIR FROM PHONE BT SETTINGS");

    tv.drawFastHLine(14, 174, 228, COLOR_GRAY);
    tv.setCursor(16, 184);
    tv.setTextColor(COLOR_GRAY);
    tv.print("PRESS BTN TO CANCEL");
    tv.drawRect(MENU_BAR_X, MENU_BAR_Y, MENU_BAR_W, MENU_BAR_H, COLOR_WHITE);

    needsFullRedraw = false;
    lastCountdownSec = -1;
    lastBarFillW = -1;
    lastPairStatusDrawn = 255;
  }

  if ((uint8_t)st != lastPairStatusDrawn)
  {
    lastPairStatusDrawn = (uint8_t)st;
    tv.fillRect(16, 122, 224, 12, COLOR_BLACK);
    tv.setCursor(16, 122);
    if (st == BLE_PAIR_FAILED)
    {
      tv.setTextColor(COLOR_RED, COLOR_BLACK);
      tv.print("STATUS: PIN FAILED - RETRY");
    }
    else
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("STATUS: WAITING FOR PHONE...");
    }
  }

  unsigned long remainingMs = MENU_PAIR_TIMEOUT_MS - elapsed;
  int8_t remSec = (int8_t)((remainingMs + 999UL) / 1000UL);
  if (remSec < 1)
    remSec = 1;
  if (remSec != lastCountdownSec)
  {
    lastCountdownSec = remSec;
    char cdBuf[10];
    snprintf(cdBuf, sizeof(cdBuf), "%2ds", (int)remSec);
    tv.fillRect(216, 184, 28, 8, COLOR_BLACK);
    tv.setCursor(218, 184);
    tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    tv.print(cdBuf);
  }

  drawProgressBar(elapsed, MENU_PAIR_TIMEOUT_MS, COLOR_CYAN, false);
}

void updateAndRenderMenu(unsigned long now)
{
  if (menuMode == MENU_CLOSED)
    return;

  // Safety auto-exit if engine starts or vehicle moves
  if (currentState == STATE_RUNNING ||
      currentState == STATE_CRANKING ||
      currentState == STATE_AUTO_STOP ||
      spd > 0)
  {
    closeMenu(now);
    return;
  }

  // Keep sleep timeout deferred while actively interacting with the menu
  standbyStartTime = now;

  switch (menuMode)
  {
  case MENU_LIST:
    renderMenuList(now);
    break;
  case MENU_CONFIRM:
    renderConfirmScreen(now);
    break;
  case MENU_DIAGNOSTICS:
    renderDiagnosticsScreen(now);
    break;
  case MENU_PAIRING:
    renderPairingScreen(now);
    break;
  default:
    closeMenu(now);
    break;
  }
}
