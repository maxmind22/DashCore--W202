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
#include <math.h>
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
  MENU_DIAG_LIST,
  MENU_CONFIRM,
  MENU_DIAGNOSTICS,
  MENU_PAIRING,
  MENU_START_DIAG,
  MENU_CHARGE_DIAG,
  MENU_SENSOR_DIAG
};

enum MenuItemId : uint8_t
{
  MENU_ITEM_EXIT = 0,
  MENU_ITEM_BACK,
  MENU_ITEM_AUTO_LOCK,
  MENU_ITEM_RESET_TRIP,
  MENU_ITEM_VALET_MODE,
  MENU_ITEM_AUTO_STOP,
  MENU_ITEM_SLEEP_6H,
  MENU_ITEM_PAIR_PHONE,
  MENU_ITEM_DIAGNOSTICS,
  MENU_ITEM_SYS_DIAG,
  MENU_ITEM_SENSORS,
  MENU_ITEM_START_DIAG,
  MENU_ITEM_CHARGE_DIAG
};

struct MenuItemDef
{
  MenuItemId id;
  const char *label;
  bool allowedInValet;
};

static constexpr MenuItemDef kMainMenuItems[] = {
    {MENU_ITEM_EXIT, "EXIT", true},
    {MENU_ITEM_AUTO_LOCK, "AUTO-LOCK", false},
    {MENU_ITEM_RESET_TRIP, "RESET TRIP", false},
    {MENU_ITEM_VALET_MODE, "VALET MODE", false},
    {MENU_ITEM_AUTO_STOP, "AUTO STOP", false},
    {MENU_ITEM_SLEEP_6H, "SLEEP 6 HRS", false},
    {MENU_ITEM_PAIR_PHONE, "PAIR PHONE", false},
    {MENU_ITEM_DIAGNOSTICS, "DIAGNOSTICS", true},
};

static constexpr MenuItemDef kDiagMenuItems[] = {
    {MENU_ITEM_BACK, "BACK", true},
    {MENU_ITEM_SYS_DIAG, "SYSTEM DIAG", true},
    {MENU_ITEM_SENSORS, "LIVE SENSORS", true},
    {MENU_ITEM_START_DIAG, "START DIAG", true},
    {MENU_ITEM_CHARGE_DIAG, "CHARGE DIAG", true},
    {MENU_ITEM_EXIT, "EXIT", true},
};

static constexpr uint8_t MAIN_MENU_ITEM_COUNT =
    (uint8_t)(sizeof(kMainMenuItems) / sizeof(kMainMenuItems[0]));
static constexpr uint8_t DIAG_MENU_ITEM_COUNT =
    (uint8_t)(sizeof(kDiagMenuItems) / sizeof(kDiagMenuItems[0]));

static const MenuItemDef *getActiveMenuItems(uint8_t &outCount);

static bool isMenuItemAllowed(const MenuItemDef *items, uint8_t count, uint8_t idx)
{
  if (idx >= count)
  {
    return false;
  }
  return (!setting_valet_mode) || isOwnerAuthenticated() || items[idx].allowedInValet;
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
static unsigned long chargeDiagNoBrakeUntilMs = 0;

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

bool isStartDiagActive()
{
  return menuMode == MENU_START_DIAG;
}

bool isChargeDiagActive()
{
  return menuMode == MENU_CHARGE_DIAG;
}

bool isSensorDiagActive()
{
  return menuMode == MENU_SENSOR_DIAG;
}

void notifyChargeDiagNoBrake(unsigned long now)
{
  chargeDiagNoBrakeUntilMs = now + 2500UL;
  lastDiagDrawMs = 0;
}

bool consumeMenuJustClosed()
{
  bool closed = menuJustClosed;
  menuJustClosed = false;
  return closed;
}

static const MenuItemDef *getActiveMenuItems(uint8_t &outCount)
{
  if (menuMode == MENU_DIAG_LIST)
  {
    outCount = DIAG_MENU_ITEM_COUNT;
    return kDiagMenuItems;
  }
  outCount = MAIN_MENU_ITEM_COUNT;
  return kMainMenuItems;
}

static void enterListMode(MenuMode mode, unsigned long now)
{
  menuMode = mode;
  selectedIndex = 0;
  scrollOffset = 0;
  selectStartMs = now;
  needsFullRedraw = true;
  lastCountdownSec = -1;
  lastBarFillW = -1;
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
  enterListMode(MENU_LIST, now);
  menuJustClosed = false;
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
  if (menuMode == MENU_LIST || menuMode == MENU_DIAG_LIST)
  {
    uint8_t count = 0;
    const MenuItemDef *items = getActiveMenuItems(count);
    for (uint8_t step = 0; step < count; step++)
    {
      selectedIndex = (uint8_t)((selectedIndex + 1) % count);
      if (isMenuItemAllowed(items, count, selectedIndex))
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
  else if (menuMode == MENU_DIAGNOSTICS || menuMode == MENU_CONFIRM || menuMode == MENU_PAIRING || menuMode == MENU_START_DIAG || menuMode == MENU_CHARGE_DIAG || menuMode == MENU_SENSOR_DIAG)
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
  case STATE_CRANKING:
    return "CRANK";
  case STATE_RUNNING:
    return "RUN";
  case STATE_AUTO_STOP:
    return "AUTO";
  default:
    return "STBY";
  }
}

static void getItemValueStr(MenuItemId id, char *out, size_t outSize, uint8_t &outColor)
{
  switch (id)
  {
  case MENU_ITEM_EXIT:
    snprintf(out, outSize, "ESC");
    outColor = COLOR_CYAN;
    break;
  case MENU_ITEM_BACK:
    snprintf(out, outSize, " < ");
    outColor = COLOR_CYAN;
    break;
  case MENU_ITEM_AUTO_LOCK:
    snprintf(out, outSize, setting_auto_lock ? "ON " : "OFF");
    outColor = setting_auto_lock ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_RESET_TRIP:
    snprintf(out, outSize, "RUN");
    outColor = COLOR_CYAN;
    break;
  case MENU_ITEM_VALET_MODE:
    snprintf(out, outSize, setting_valet_mode ? "ON " : "OFF");
    outColor = setting_valet_mode ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_AUTO_STOP:
    snprintf(out, outSize, setting_auto_stop ? "ON " : "OFF");
    outColor = setting_auto_stop ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_SLEEP_6H:
    snprintf(out, outSize, extendedSleepActive ? "ON " : "OFF");
    outColor = extendedSleepActive ? COLOR_GREEN : COLOR_GRAY;
    break;
  case MENU_ITEM_PAIR_PHONE:
  case MENU_ITEM_DIAGNOSTICS:
  case MENU_ITEM_SYS_DIAG:
  case MENU_ITEM_SENSORS:
  case MENU_ITEM_START_DIAG:
  case MENU_ITEM_CHARGE_DIAG:
    snprintf(out, outSize, " > ");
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
  uint8_t count = 0;
  const MenuItemDef *items = getActiveMenuItems(count);
  if (!isMenuItemAllowed(items, count, selectedIndex))
  {
    playMenuTone(2, 100, 100, now);
    showConfirmScreen("LOCKED: VALET MODE", now);
    return;
  }

  MenuItemId id = items[selectedIndex].id;
  switch (id)
  {
  case MENU_ITEM_EXIT:
    playMenuTone(1, 50, 0, now);
    closeMenu(now);
    break;

  case MENU_ITEM_BACK:
    playMenuTone(1, 50, 0, now);
    enterListMode(MENU_LIST, now);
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
    enterListMode(MENU_DIAG_LIST, now);
    break;

  case MENU_ITEM_SYS_DIAG:
    playMenuTone(1, 60, 0, now);
    menuMode = MENU_DIAGNOSTICS;
    subScreenStartMs = now;
    lastDiagDrawMs = 0;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    break;

  case MENU_ITEM_SENSORS:
    playMenuTone(1, 60, 0, now);
    menuMode = MENU_SENSOR_DIAG;
    subScreenStartMs = now;
    lastDiagDrawMs = 0;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    break;

  case MENU_ITEM_START_DIAG:
    resetStartDiagSession();
    playMenuTone(1, 60, 0, now);
    menuMode = MENU_START_DIAG;
    subScreenStartMs = now;
    lastDiagDrawMs = 0;
    needsFullRedraw = true;
    lastCountdownSec = -1;
    break;

  case MENU_ITEM_CHARGE_DIAG:
    playMenuTone(1, 60, 0, now);
    chargeDiagNoBrakeUntilMs = 0;
    menuMode = MENU_CHARGE_DIAG;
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
    MenuMode prevMode = menuMode;
    activateSelectedItem(now);
    if (menuMode != prevMode)
    {
      return;
    }
  }

  uint8_t itemCount = 0;
  const MenuItemDef *items = getActiveMenuItems(itemCount);

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    // Header
    tv.setCursor(16, 18);
    if (menuMode == MENU_DIAG_LIST)
    {
      tv.setTextColor(COLOR_CYAN);
      tv.print("DIAGNOSTICS");
    }
    else
    {
      tv.setTextColor(setting_valet_mode ? COLOR_YELLOW : COLOR_WHITE);
      tv.print(setting_valet_mode ? "MENU (VALET)" : "SETTINGS MENU");
    }

    char hdrRight[20];
    snprintf(hdrRight, sizeof(hdrRight), "%s %u/%u",
             getStateTag(), (unsigned)(selectedIndex + 1), (unsigned)itemCount);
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
      if (idx >= itemCount)
        break;

      int16_t y = (int16_t)(38 + row * 16);
      bool selected = (idx == selectedIndex);
      bool allowed = isMenuItemAllowed(items, itemCount, idx);

      char valStr[10];
      uint8_t valColor = COLOR_WHITE;
      if (!allowed)
      {
        snprintf(valStr, sizeof(valStr), "LCK");
        valColor = COLOR_GRAY;
      }
      else
      {
        getItemValueStr(items[idx].id, valStr, sizeof(valStr), valColor);
      }

      if (selected)
      {
        tv.fillRect(14, y - 2, 228, 13, COLOR_YELLOW);
        tv.setTextColor(COLOR_BLACK);
        tv.setCursor(18, y);
        tv.print(">");
        tv.setCursor(28, y);
        tv.print(items[idx].label);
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
        tv.print(items[idx].label);
        if (valStr[0] != '\0')
        {
          tv.setTextColor(valColor);
          tv.setCursor(204, y);
          tv.print(valStr);
        }
      }
    }

    // Scroll-down indicator if needed
    if (scrollOffset + MENU_VISIBLE_ROWS < itemCount)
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

  MenuItemId selId = items[selectedIndex].id;
  unsigned long remainingMs = (elapsed < MENU_ACTIVATE_MS) ? (MENU_ACTIVATE_MS - elapsed) : 0;
  int8_t remSec = (int8_t)((remainingMs + 999UL) / 1000UL);
  if (remSec < 1)
    remSec = 1;
  if (remSec != lastCountdownSec)
  {
    lastCountdownSec = remSec;
    char cdBuf[12];
    const char *verb = (selId == MENU_ITEM_EXIT) ? "EXIT"
                       : ((selId == MENU_ITEM_BACK) ? "BACK" : "ACT");
    snprintf(cdBuf, sizeof(cdBuf), "%s: %ds", verb, (int)remSec);
    tv.fillRect(178, 184, 64, 8, COLOR_BLACK);
    tv.setCursor(184, 184);
    tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    tv.print(cdBuf);
  }

  uint8_t barColor = (selId == MENU_ITEM_EXIT || selId == MENU_ITEM_BACK) ? COLOR_CYAN : COLOR_YELLOW;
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
  case CHARGE_DIAG_LOCKOUT:   return "LOCK";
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

static const char *startDiagGateStr(int8_t gate)
{
  if (gate == 1)
    return "OK";
  if (gate == 0)
    return "NO";
  return "--";
}

static void drawStartDiagTextLine(int16_t y, const char *text, uint8_t color)
{
  tv.fillRect(14, y, 228, 8, COLOR_BLACK);
  tv.setCursor(14, y);
  tv.setTextColor(color, COLOR_BLACK);
  tv.print(text);
}

static void getStartDiagExplanation(const StartDiagState &sd,
                                    char *banner, size_t bannerSz,
                                    char *reason1, size_t r1Sz,
                                    char *reason2, size_t r2Sz,
                                    uint8_t &bannerBg, uint8_t &bannerFg)
{
  bannerBg = COLOR_RED;
  bannerFg = COLOR_WHITE;

  switch (sd.stage)
  {
  case START_DIAG_IDLE:
    bannerBg = COLOR_BLACK;
    bannerFg = COLOR_CYAN;
    snprintf(banner, bannerSz, "READY - PRESS BRAKE & START");
    snprintf(reason1, r1Sz, "HOLD BRAKE & TAP START BUTTON");
    snprintf(reason2, r2Sz, "DIAG REPORTS WHY START FAILED");
    return;

  case START_DIAG_BRAKE_CHECK:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "CHECKING BRAKE (100ms)...");
    snprintf(reason1, r1Sz, "IGN ENERGIZED TO READ PIN36");
    snprintf(reason2, r2Sz, "HOLD BRAKE PEDAL STEADY");
    return;

  case START_DIAG_PRIMING:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "PRIMING ECU / FUEL...");
    snprintf(reason1, r1Sz, "BRAKE & KEY OK - WAITING PRIME");
    snprintf(reason2, r2Sz, "STARTER ENGAGES NEXT");
    return;

  case START_DIAG_WAIT_SPINDOWN:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "HOLD: RPM > 50 (SPINNING)");
    snprintf(reason1, r1Sz, "CAN RPM:%u (>%u), STARTER OFF",
             (unsigned)sd.finalRpm, (unsigned)ENGINE_SPINDOWN_RPM_THRESHOLD);
    snprintf(reason2, r2Sz, "WAITING ENGINE TO STOP");
    return;

  case START_DIAG_CRANKING:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "CRANKING (STARTER ON)...");
    snprintf(reason1, r1Sz, "MONITORING Ipk, Vmin & CAN RPM");
    snprintf(reason2, r2Sz, "AUTO CUTOFF AT 5.0s IF NO START");
    return;

  case START_DIAG_WAIT_RESULT:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "ANALYZING CRANK DATA...");
    snprintf(reason1, r1Sz, "READING STARTER ADC WAVEFORM");
    snprintf(reason2, r2Sz, "PLEASE WAIT...");
    return;

  case START_DIAG_DONE:
  default:
    break;
  }

  switch (sd.outcome)
  {
  case START_DIAG_NO_BRAKE:
    snprintf(banner, bannerSz, "NO BRAKE SIGNAL");
    snprintf(reason1, r1Sz, "PIN36 HIGH AFTER 100ms IGN");
    snprintf(reason2, r2Sz, "PRESS PEDAL OR CHK BRAKE SW");
    break;

  case START_DIAG_NO_KEY:
    snprintf(banner, bannerSz, "NO KEY / NOT AUTHORIZED");
    snprintf(reason1, r1Sz, "BLE PHONE KEY NOT DETECTED");
    snprintf(reason2, r2Sz, "BRING PHONE NEAR OR PAIR/BYPASS");
    break;

  case START_DIAG_ALREADY_RUNNING:
    bannerBg = COLOR_GREEN;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "ENGINE ALREADY RUNNING");
    snprintf(reason1, r1Sz, "CAN RPM:%u (>=%u)",
             (unsigned)sd.finalRpm, (unsigned)ENGINE_STARTED_RPM);
    snprintf(reason2, r2Sz, "STARTER BLOCKED FOR SAFETY");
    break;

  case START_DIAG_AUTH_LOST:
    snprintf(banner, bannerSz, "KEY AUTH LOST MID-CRANK");
    snprintf(reason1, r1Sz, "PHONE/BYPASS DROPPED DURING TRY");
    snprintf(reason2, r2Sz, "KEEP PHONE IN RANGE & RETRY");
    break;

  case START_DIAG_SPINDOWN_BLOCKED:
    snprintf(banner, bannerSz, "RPM > 50 BLOCKED START");
    snprintf(reason1, r1Sz, "CAN RPM:%u HELD STARTER OFF", (unsigned)sd.finalRpm);
    snprintf(reason2, r2Sz, "CHK CKP NOISE OR WAIT STOP");
    break;

  case START_DIAG_NO_CRANK:
    snprintf(banner, bannerSz, "START SENT - NO CRANK");
    snprintf(reason1, r1Sz, "ST RLY ON, Ipk:%3.0fA (<40A)",
             sd.starterRes.peak_starter_a);
    snprintf(reason2, r2Sz, "CHK RELAY/FUSE/SOLENOID/P-N");
    break;

  case START_DIAG_BATT_COLLAPSE:
    snprintf(banner, bannerSz, "BATTERY COLLAPSED");
    snprintf(reason1, r1Sz, "Vmin:%4.1fV (<8.5V), Ipk:%3.0fA",
             sd.starterRes.min_crank_v, sd.starterRes.peak_starter_a);
    snprintf(reason2, r2Sz, "CHARGE/TEST BATT & TERMINALS");
    break;

  case START_DIAG_STARTER_SLIP:
    snprintf(banner, bannerSz, "STARTER SLIP (NO ENGAGE)");
    snprintf(reason1, r1Sz, "Ipk:%3.0fA Ist:%3.0fA RPM:%u",
             sd.starterRes.peak_starter_a, sd.starterRes.steady_i_a,
             (unsigned)sd.maxRpmSeen);
    snprintf(reason2, r2Sz, "BENDIX/SOLENOID NOT ENGAGING");
    break;

  case START_DIAG_WEAK_BATTERY:
    snprintf(banner, bannerSz, "WEAK BATTERY (LOW V)");
    snprintf(reason1, r1Sz, "Vmin:%4.1fV (<9.0V) TIMED OUT",
             sd.starterRes.min_crank_v);
    snprintf(reason2, r2Sz, "CHARGE BATTERY / CHK CABLES");
    break;

  case START_DIAG_CRANK_NO_RPM:
    snprintf(banner, bannerSz, "CRANKED - NO RPM SIGNAL");
    snprintf(reason1, r1Sz, "Ipk:%3.0fA BUT CAN RPM = 0",
             sd.starterRes.peak_starter_a);
    snprintf(reason2, r2Sz, "CHK CRANK SENSOR (CKP) / ECU");
    break;

  case START_DIAG_CRANK_NO_FIRE:
    snprintf(banner, bannerSz, "CRANKED - NO FIRE");
    snprintf(reason1, r1Sz, "MAX %uRPM, DID NOT CATCH",
             (unsigned)sd.maxRpmSeen);
    snprintf(reason2, r2Sz, "CHK FUEL PUMP / SPARK / ECU");
    break;

  case START_DIAG_CRANK_STALLED:
    snprintf(banner, bannerSz, "CRANKED - STALLED");
    snprintf(reason1, r1Sz, "HIT %uRPM THEN DROPPED OUT",
             (unsigned)sd.maxRpmSeen);
    snprintf(reason2, r2Sz, "CHK FUEL PRESSURE / IDLE / MAF");
    break;

  case START_DIAG_TIMEOUT_ADC_ERR:
    snprintf(banner, bannerSz, "CRANK TIMED OUT (ADC ERR)");
    snprintf(reason1, r1Sz, "5.0s TIMEOUT, ADC DATA INVALID");
    snprintf(reason2, r2Sz, "CHK ADS1115 & STARTER/FUEL");
    break;

  case START_DIAG_BLIND_NO_CRANK:
    snprintf(banner, bannerSz, "BLIND CRANK - NO CURRENT");
    snprintf(reason1, r1Sz, "CAN OFF, ST ON, Ipk:%3.0fA (<40A)",
             sd.starterRes.peak_starter_a);
    snprintf(reason2, r2Sz, "CHK CAN BUS & RELAY/SOLENOID");
    break;

  case START_DIAG_BLIND_CRANK_OK:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "ENGINE STARTED (CAN OFF)");
    snprintf(reason1, r1Sz, "BLIND 1.2s CRANK Ipk:%3.0fA",
             sd.starterRes.peak_starter_a);
    snprintf(reason2, r2Sz, "CRANKED OK - CHECK FRONT MCU");
    break;

  case START_DIAG_STARTED:
    bannerBg = COLOR_GREEN;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bannerSz, "ENGINE STARTED!");
    snprintf(reason1, r1Sz, "REACHED %uRPM IN %ums",
             (unsigned)sd.finalRpm, (unsigned)sd.crankDurMs);
    snprintf(reason2, r2Sz, "ALL START GATES PASSED");
    break;

  default:
    bannerBg = COLOR_BLACK;
    bannerFg = COLOR_CYAN;
    snprintf(banner, bannerSz, "READY - PRESS BRAKE & START");
    snprintf(reason1, r1Sz, "HOLD BRAKE & TAP START BUTTON");
    snprintf(reason2, r2Sz, "DIAG REPORTS WHY START FAILED");
    break;
  }
}

static void renderStartDiagScreen(unsigned long now)
{
  static uint16_t lastAttemptSeen = 0;
  static uint8_t lastStageDrawn = 255;
  static uint8_t lastOutcomeDrawn = 255;
  static uint8_t lastStateDrawn = 255;
  static unsigned long successStartMs = 0;

  const StartDiagState &sd = getStartDiagState();

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.setCursor(14, 18);
    tv.setTextColor(COLOR_CYAN);
    tv.print("PUSH START DIAG");

    tv.drawFastHLine(14, 31, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 73, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 174, 228, COLOR_GRAY);

    needsFullRedraw = false;
    lastDiagDrawMs = 0;
    lastCountdownSec = -1;
    lastAttemptSeen = sd.attemptCount;
    lastStageDrawn = 255;
    lastOutcomeDrawn = 255;
    lastStateDrawn = 255;
    successStartMs = 0;
  }

  bool attemptBusy = (sd.stage != START_DIAG_IDLE && sd.stage != START_DIAG_DONE);
  if (attemptBusy || sd.attemptCount != lastAttemptSeen)
  {
    subScreenStartMs = now;
    lastAttemptSeen = sd.attemptCount;
  }

  bool isSuccessDone = (currentState == STATE_RUNNING &&
                        sd.stage == START_DIAG_DONE &&
                        (sd.outcome == START_DIAG_STARTED ||
                         sd.outcome == START_DIAG_ALREADY_RUNNING ||
                         sd.outcome == START_DIAG_BLIND_CRANK_OK));

  unsigned long elapsed = 0;
  unsigned long activeTimeout = MENU_START_DIAG_TIMEOUT_MS;
  if (isSuccessDone)
  {
    if (successStartMs == 0)
    {
      successStartMs = now;
    }
    elapsed = now - successStartMs;
    activeTimeout = MENU_START_DIAG_SUCCESS_HOLD_MS;
    if (elapsed >= MENU_START_DIAG_SUCCESS_HOLD_MS)
    {
      closeMenu(now);
      return;
    }
  }
  else
  {
    successStartMs = 0;
    elapsed = now - subScreenStartMs;
    if (elapsed >= MENU_START_DIAG_TIMEOUT_MS)
    {
      closeMenu(now);
      return;
    }
  }

  bool stateChanged = ((uint8_t)sd.stage != lastStageDrawn) ||
                      ((uint8_t)sd.outcome != lastOutcomeDrawn) ||
                      ((uint8_t)currentState != lastStateDrawn);

  if (lastDiagDrawMs == 0 || stateChanged || (now - lastDiagDrawMs >= 200UL))
  {
    lastDiagDrawMs = now;
    lastStageDrawn = (uint8_t)sd.stage;
    lastOutcomeDrawn = (uint8_t)sd.outcome;
    lastStateDrawn = (uint8_t)currentState;

    // Header state tag
    const char *stTag = getStateTag();
    tv.fillRect(190, 16, 52, 12, COLOR_BLACK);
    int16_t rx = 240 - (int16_t)(strlen(stTag) * 6);
    tv.setCursor(rx, 18);
    tv.setTextColor((currentState == STATE_CRANKING) ? COLOR_YELLOW
                    : ((currentState == STATE_RUNNING) ? COLOR_GREEN : COLOR_CYAN),
                    COLOR_BLACK);
    tv.print(stTag);

    portENTER_CRITICAL(&dataMux);
    float vFilt = voltage_filtered;
    float iFilt = current_A_filtered;
    uint16_t rpmSnap = rpm;
    unsigned long lastFastSnap = lastFastPacketTime;
    portEXIT_CRITICAL(&dataMux);

    bool btnHeldNow = (digitalRead(PIN_BTN_START) == LOW);
    bool brakePinLow = (digitalRead(PIN_INPUT_BRAKE) == LOW);
    bool accOn = false;
    bool ignOn = false;
    bool startOn = false;
    getRelayCommandStates(accOn, ignOn, startOn);

    bool canActive = isCanActiveState(currentState);
    bool canFresh = canActive && isCanPacketFresh(now, lastFastSnap, FRONT_MCU_CAN_TIMEOUT_MS);

    // Row 1 (y = 37): Button & Brake live inputs
    tv.fillRect(14, 37, 228, 8, COLOR_BLACK);
    tv.setCursor(14, 37);
    tv.setTextColor(btnHeldNow ? COLOR_CYAN : COLOR_WHITE, COLOR_BLACK);
    tv.print(btnHeldNow ? "BTN:HELD" : "BTN:IDLE");

    tv.setCursor(124, 37);
    if (!ignOn)
    {
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("BRK:IGN OFF");
    }
    else if (brakePinLow)
    {
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print("BRK:PRESSED");
    }
    else
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("BRK:OFF");
    }

    // Row 2 (y = 49): Auth Key & CAN live status
    tv.fillRect(14, 49, 228, 8, COLOR_BLACK);
    tv.setCursor(14, 49);
    if (setting_valet_mode)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("KEY:VALET");
    }
    else if (phoneAuthBypassed)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("KEY:BYPASS");
    }
    else if (phoneAuthorized)
    {
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print("KEY:PHONE OK");
    }
    else
    {
      tv.setTextColor(COLOR_RED, COLOR_BLACK);
      tv.print("KEY:NONE");
    }

    char canBuf[20];
    tv.setCursor(124, 49);
    if (!canActive)
    {
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("CAN:IGN OFF");
    }
    else if (canFresh)
    {
      snprintf(canBuf, sizeof(canBuf), "CAN:%uRPM", (unsigned)rpmSnap);
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print(canBuf);
    }
    else
    {
      tv.setTextColor(COLOR_RED, COLOR_BLACK);
      tv.print("CAN:TIMEOUT");
    }

    // Row 3 (y = 61): Battery & Relay states
    char batBuf[40];
    snprintf(batBuf, sizeof(batBuf), "BAT:%4.1fV %+4.0fA  RLY:A%u I%u S%u",
             vFilt, iFilt, accOn ? 1U : 0U, ignOn ? 1U : 0U, startOn ? 1U : 0U);
    drawStartDiagTextLine(61, batBuf, startOn ? COLOR_YELLOW : COLOR_WHITE);

    // Diagnosis banner + reasons
    char banner[40];
    char reason1[40];
    char reason2[40];
    uint8_t bannerBg = COLOR_BLACK;
    uint8_t bannerFg = COLOR_CYAN;
    getStartDiagExplanation(sd, banner, sizeof(banner),
                            reason1, sizeof(reason1),
                            reason2, sizeof(reason2),
                            bannerBg, bannerFg);

    tv.fillRect(14, 79, 228, 15, bannerBg);
    tv.setCursor(18, 83);
    tv.setTextColor(bannerFg, bannerBg);
    tv.print(banner);

    uint8_t r1Color = (sd.stage == START_DIAG_IDLE) ? COLOR_WHITE
                      : (attemptBusy ? COLOR_YELLOW
                         : (bannerBg == COLOR_GREEN ? COLOR_GREEN : COLOR_WHITE));
    drawStartDiagTextLine(100, reason1, r1Color);
    drawStartDiagTextLine(113, reason2, COLOR_GRAY);

    // Electrical / Crank metrics
    char m1[40];
    char m2[40];
    if (sd.starterSent && sd.hasStarterRes && !sd.starterRes.sensor_err)
    {
      snprintf(m1, sizeof(m1), "Ipk:%3.0fA Vmin:%4.1fV Lat:%3ums",
               sd.starterRes.peak_starter_a,
               sd.starterRes.min_crank_v,
               (unsigned)sd.starterRes.engage_latency_ms);
      snprintf(m2, sizeof(m2), "Dur:%4ums MaxRPM:%4u CAN:%s",
               (unsigned)sd.crankDurMs,
               (unsigned)sd.maxRpmSeen,
               sd.canFreshDuringCrank ? "OK" : "OFF");
    }
    else if (sd.starterSent)
    {
      snprintf(m1, sizeof(m1), "Ipk:---  Vmin:---   ADC:%s",
               (sd.hasStarterRes && sd.starterRes.sensor_err) ? "ERR" : "WAIT");
      snprintf(m2, sizeof(m2), "Dur:%4ums MaxRPM:%4u CAN:%s",
               (unsigned)sd.crankDurMs,
               (unsigned)sd.maxRpmSeen,
               sd.canFreshDuringCrank ? "OK" : "OFF");
    }
    else if (sd.attemptCount > 0)
    {
      snprintf(m1, sizeof(m1), "ATTEMPT #%u  STARTER: NOT SENT",
               (unsigned)sd.attemptCount);
      snprintf(m2, sizeof(m2), "BLOCKED BEFORE SOLENOID STAGE");
    }
    else
    {
      snprintf(m1, sizeof(m1), "ATTEMPTS: 0  NO CRANK DATA YET");
      m2[0] = '\0';
    }
    drawStartDiagTextLine(130, m1, COLOR_CYAN);
    drawStartDiagTextLine(143, m2, COLOR_WHITE);

    // Gate trace line
    const char *crkStr = !sd.starterSent ? "--"
                         : ((sd.hasStarterRes && !sd.starterRes.sensor_err)
                                ? (sd.starterRes.engaged ? "OK" : "NO")
                                : "??");
    char gateLine[40];
    snprintf(gateLine, sizeof(gateLine), "BRK:%s KEY:%s PRM:%s ST:%s CRK:%s",
             startDiagGateStr(sd.gateBrake),
             startDiagGateStr(sd.gateKey),
             startDiagGateStr(sd.gatePrime),
             sd.starterSent ? "ON" : "--",
             crkStr);
    drawStartDiagTextLine(156, gateLine, COLOR_GRAY);

    // Footer instruction
    tv.fillRect(14, 182, 200, 12, COLOR_BLACK);
    tv.setCursor(14, 184);
    if (attemptBusy)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("CRANKING / TESTING...");
    }
    else if (isSuccessDone)
    {
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print("TAP/HOLD: EXIT NOW");
    }
    else
    {
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("TAP:START  HOLD:EXIT");
    }
  }

  unsigned long remainingMs = (elapsed < activeTimeout) ? (activeTimeout - elapsed) : 0;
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
    tv.setTextColor(isSuccessDone ? COLOR_GREEN : COLOR_CYAN, COLOR_BLACK);
    tv.print(cdBuf);
  }
}

static const char *adcErrShortStr(uint8_t code)
{
  switch (code)
  {
  case ADC_ERR_I2C_WR:  return "WR";
  case ADC_ERR_TIMEOUT: return "TO";
  case ADC_ERR_CFG_MUX: return "MX";
  case ADC_ERR_I2C_RD:  return "RD";
  case ADC_ERR_NONPOS:  return "0V";
  default:              return "OK";
  }
}

static const char *chargeRegModeShortStr(uint8_t mode)
{
  switch (mode)
  {
  case CHG_MODE_OFF_ENG_STOP: return "ENG OFF";
  case CHG_MODE_SOFT_DELAY:   return "2S SOFT DELAY";
  case CHG_MODE_TRIP_RELAY:   return "RELAY TRIPPED";
  case CHG_MODE_SENSOR_ERR:   return "ADC/I2C ERR";
  case CHG_MODE_OV_CUT:       return "OV FIELD CUT";
  case CHG_MODE_ACCEL_CUT:    return "ACCEL CUTOFF";
  case CHG_MODE_AC_ZERO_CHG:  return "AC 0A LOAD CAP";
  case CHG_MODE_OV_GUARD:     return "OV GUARD TRIM";
  case CHG_MODE_DFCO_REGEN:   return "DFCO REGEN";
  case CHG_MODE_REGULATING:   return "REGULATING";
  case CHG_MODE_LOCKOUT:      return "LOCKED OUT";
  default:                    return "UNKNOWN";
  }
}

static void fillChargeFaultDetails(uint8_t cause, bool isActive,
                                   float v, float c, uint16_t pwm,
                                   uint8_t vErr, uint8_t cErr, uint8_t fails,
                                   uint16_t i2cRec, uint16_t rpmVal,
                                   char *banner, size_t bSz,
                                   char *reason1, size_t r1Sz,
                                   char *reason2, size_t r2Sz,
                                   uint8_t &bannerBg, uint8_t &bannerFg)
{
  bannerBg = isActive ? COLOR_RED : COLOR_YELLOW;
  bannerFg = isActive ? COLOR_WHITE : COLOR_BLACK;

  switch (cause)
  {
  case CHARGE_DIAG_TRIP_OV:
    if (isActive) {
      snprintf(banner, bSz, "TRIP: OVERVOLT (>=%.2fV)", REGULATOR_V_EMERGENCY);
      snprintf(reason1, r1Sz, "V:%4.1fV I:%+4.0fA PWM:%u RLY OPEN", v, c, (unsigned)pwm);
    } else {
      snprintf(banner, bSz, "LAST: OVERVOLT TRIP");
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    }
    snprintf(reason2, r2Sz, "CHK FIELD MOSFET / SENSE WIRE");
    break;

  case CHARGE_DIAG_TRIP_OC:
    snprintf(banner, bSz, isActive ? "TRIP: OVERCURRENT (>40A)" : "LAST: OVERCURRENT TRIP");
    if (isActive)
      snprintf(reason1, r1Sz, "I:%+4.0fA V:%4.1fV PWM:%u RLY OPEN", c, v, (unsigned)pwm);
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK BATT/ALT LOAD OR SHUNT CAL");
    break;

  case CHARGE_DIAG_TRIP_OVOC:
    snprintf(banner, bSz, isActive ? "TRIP: OVERVOLT + OVERCURR" : "LAST: OV + OC TRIP");
    if (isActive)
      snprintf(reason1, r1Sz, "V:%4.1fV I:%+4.0fA RLY OPEN", v, c);
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK FIELD SHORT & HEAVY LOAD");
    break;

  case CHARGE_DIAG_TRIP_ADC:
    snprintf(banner, bSz, isActive ? "TRIP: ADC / I2C FAULT" : "LAST: ADC / I2C TRIP");
    if (isActive)
      snprintf(reason1, r1Sz, "V:%s I:%s FAIL:%u I2C:%u",
               adcErrShortStr(vErr), adcErrShortStr(cErr),
               (unsigned)fails, (unsigned)i2cRec);
    else
      snprintf(reason1, r1Sz, "V:%s I:%s FAIL:%u @%uRPM",
               adcErrShortStr(vErr), adcErrShortStr(cErr),
               (unsigned)fails, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK ADS1115 SDA/SCL & 3V3 RAIL");
    break;

  case CHARGE_DIAG_SUST_OV:
    snprintf(banner, bSz, isActive ? "SUSTAINED OVERVOLT (>=14.0V)" : "LAST: SUSTAINED OVERVOLT");
    if (isActive)
      snprintf(reason1, r1Sz, "V:%4.1fV >= 14.0V FOR >2.0s", v);
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK FIELD MOSFET / EXCITATION");
    break;

  case CHARGE_DIAG_UNRESP:
    snprintf(banner, bSz, isActive ? "NO ALT OUTPUT (FIELD SAT)" : "LAST: NO ALT OUTPUT");
    if (isActive)
      snprintf(reason1, r1Sz, "PWM:%u RPM:%u V:%4.1fV I:%+3.0fA",
               (unsigned)pwm, (unsigned)rpmVal, v, c);
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK BELT / BRUSHES / FIELD / D+");
    break;

  case CHARGE_DIAG_LOCKOUT:
    snprintf(banner, bSz, isActive ? "LOCKOUT: 3 FAULTS IN 15s" : "LAST: PROTECTION LOCKOUT");
    if (isActive)
      snprintf(reason1, r1Sz, "RELAY OPEN UNTIL MCU RESTART");
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK FIELD MOSFET / ADC / WIRING");
    break;

  case CHARGE_DIAG_BATT_LOW:
  default:
    snprintf(banner, bSz, isActive ? "BATTERY LOW (<12.2V RUNNING)" : "LAST: BATTERY LOW (<12.2V)");
    if (isActive)
      snprintf(reason1, r1Sz, "V:%4.1fV I:%+4.0fA PWM:%u RPM:%u",
               v, c, (unsigned)pwm, (unsigned)rpmVal);
    else
      snprintf(reason1, r1Sz, "CAPTURED %4.1fV %+4.0fA P%u @%u", v, c, (unsigned)pwm, (unsigned)rpmVal);
    snprintf(reason2, r2Sz, "CHK ALT OUTPUT / LOAD / BATTERY");
    break;
  }
}

static void getChargeDiagExplanation(const ChargeLiveDiag &live,
                                     const ChargeDiagInfo &chgSnap,
                                     float vFilt, float iFilt, uint16_t rpmSnap,
                                     bool hbOk,
                                     char *banner, size_t bSz,
                                     char *reason1, size_t r1Sz,
                                     char *reason2, size_t r2Sz,
                                     uint8_t &bannerBg, uint8_t &bannerFg)
{
  if (!hbOk)
  {
    bannerBg = COLOR_RED;
    bannerFg = COLOR_WHITE;
    snprintf(banner, bSz, "REGULATOR TASK HALTED!");
    snprintf(reason1, r1Sz, "CORE 0 HEARTBEAT TIMED OUT");
    snprintf(reason2, r2Sz, "CHECK I2C / REBOOT SYSTEM");
    return;
  }

  if (live.active_cause != CHARGE_DIAG_NONE || live.relay_open || live.fault_flags != 0)
  {
    uint8_t cause = live.active_cause;
    if (cause == CHARGE_DIAG_NONE)
    {
      if ((live.fault_flags & CHG_FLT_LOCKOUT) != 0)
        cause = CHARGE_DIAG_LOCKOUT;
      else if ((live.fault_flags & CHG_FLT_SENSOR_ERR) != 0)
        cause = CHARGE_DIAG_TRIP_ADC;
      else if (live.relay_open)
        cause = (chgSnap.cause != CHARGE_DIAG_NONE && chgSnap.cause <= CHARGE_DIAG_TRIP_ADC)
                    ? chgSnap.cause
                    : CHARGE_DIAG_TRIP_OV;
      else if ((live.fault_flags & CHG_FLT_SUST_OV) != 0)
        cause = CHARGE_DIAG_SUST_OV;
      else if ((live.fault_flags & CHG_FLT_UNRESP) != 0)
        cause = CHARGE_DIAG_UNRESP;
      else
        cause = CHARGE_DIAG_BATT_LOW;
    }

    float useV = (cause <= CHARGE_DIAG_TRIP_ADC && chgSnap.cause == cause) ? chgSnap.voltage_v : vFilt;
    float useC = (cause <= CHARGE_DIAG_TRIP_ADC && chgSnap.cause == cause) ? chgSnap.current_a : iFilt;
    uint16_t usePwm = (cause <= CHARGE_DIAG_TRIP_ADC && chgSnap.cause == cause) ? chgSnap.field_pwm : live.field_pwm;
    uint8_t useVErr = (live.adc_v_err != ADC_ERR_NONE) ? live.adc_v_err : chgSnap.adc_v_err;
    uint8_t useCErr = (live.adc_c_err != ADC_ERR_NONE) ? live.adc_c_err : chgSnap.adc_c_err;
    uint8_t useFails = (live.adc_fails > 0) ? live.adc_fails : chgSnap.raw_fails;

    fillChargeFaultDetails(cause, true, useV, useC, usePwm,
                           useVErr, useCErr, useFails,
                           live.i2c_recoveries, rpmSnap,
                           banner, bSz, reason1, r1Sz, reason2, r2Sz,
                           bannerBg, bannerFg);
    return;
  }

  if (currentState != STATE_RUNNING)
  {
    if (currentState == STATE_CRANKING)
    {
      bannerBg = COLOR_YELLOW;
      bannerFg = COLOR_BLACK;
      snprintf(banner, bSz, "CRANKING ENGINE...");
      snprintf(reason1, r1Sz, "CHARGING STARTS 2s AFTER START");
      snprintf(reason2, r2Sz, "WAIT FOR ENGINE TO RUN");
      return;
    }
    if (chgSnap.cause != CHARGE_DIAG_NONE)
    {
      fillChargeFaultDetails(chgSnap.cause, false,
                             chgSnap.voltage_v, chgSnap.current_a, chgSnap.field_pwm,
                             chgSnap.adc_v_err, chgSnap.adc_c_err, chgSnap.raw_fails,
                             live.i2c_recoveries, chgSnap.rpm,
                             banner, bSz, reason1, r1Sz, reason2, r2Sz,
                             bannerBg, bannerFg);
      return;
    }
    bannerBg = COLOR_BLACK;
    bannerFg = COLOR_CYAN;
    snprintf(banner, bSz, "ENGINE OFF - NO ACTIVE FAULT");
    snprintf(reason1, r1Sz, "ADC & RELAY OK - NO FAULT LOG");
    snprintf(reason2, r2Sz, "BRAKE + TAP START TO LIVE TEST");
    return;
  }

  switch (live.mode)
  {
  case CHG_MODE_SOFT_DELAY:
    bannerBg = COLOR_BLACK;
    bannerFg = COLOR_CYAN;
    snprintf(banner, bSz, "SOFT-START DELAY (2s)");
    snprintf(reason1, r1Sz, "WAITING POST-START STABILIZE");
    snprintf(reason2, r2Sz, "EXCITATION RAMPS UP NEXT");
    break;

  case CHG_MODE_OV_CUT:
    bannerBg = COLOR_RED;
    bannerFg = COLOR_WHITE;
    snprintf(banner, bSz, "OV FIELD CUT (>=14.2V)");
    snprintf(reason1, r1Sz, "V:%4.1fV - FIELD CUT TO 0 PWM", vFilt);
    snprintf(reason2, r2Sz, "CHECKING TRANSIENT RECOVERY");
    break;

  case CHG_MODE_OV_GUARD:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bSz, "OV GUARD TRIMMING (>14.0V)");
    snprintf(reason1, r1Sz, "V:%4.1fV - REDUCING FIELD PWM", vFilt);
    snprintf(reason2, r2Sz, "PREVENTING OVERVOLTAGE TRIP");
    break;

  case CHG_MODE_ACCEL_CUT:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bSz, "HIGH LOAD - FIELD CUT (0%%)");
    snprintf(reason1, r1Sz, "LOW VACUUM: ALT DRAG DISABLED");
    snprintf(reason2, r2Sz, "RESUMES ON THROTTLE LIFT");
    break;

  case CHG_MODE_AC_ZERO_CHG:
    bannerBg = COLOR_YELLOW;
    bannerFg = COLOR_BLACK;
    snprintf(banner, bSz, "HIGH LOAD - A/C 0A CAP");
    snprintf(reason1, r1Sz, "ALTERNATOR SUPPLYING A/C ONLY");
    snprintf(reason2, r2Sz, "BATT CHARGE AT 0A LIMIT");
    break;

  case CHG_MODE_DFCO_REGEN:
    bannerBg = COLOR_BLACK;
    bannerFg = COLOR_CYAN;
    snprintf(banner, bSz, "DFCO REGEN BOOST (28A MAX)");
    snprintf(reason1, r1Sz, "OVERRUN DECEL ENERGY RECOVERY");
    snprintf(reason2, r2Sz, "V:%4.1fV I:%+4.1fA PWM:%u",
             vFilt, iFilt, (unsigned)live.field_pwm);
    break;

  case CHG_MODE_REGULATING:
  default:
    if (live.undercharge_pct > 0)
    {
      bannerBg = COLOR_YELLOW;
      bannerFg = COLOR_BLACK;
      snprintf(banner, bSz, "LOW OUTPUT - CHECKING ALT...");
      snprintf(reason1, r1Sz, "SAT PWM:%u NO CHARGE (%u%%)",
               (unsigned)live.field_pwm, (unsigned)live.undercharge_pct);
      snprintf(reason2, r2Sz, "CHK BELT / BRUSHES / FIELD");
    }
    else if (live.field_pwm >= 900 && vFilt < 13.2f && rpmSnap < 1200)
    {
      bannerBg = COLOR_YELLOW;
      bannerFg = COLOR_BLACK;
      snprintf(banner, bSz, "IDLE SATURATED (LOW OUTPUT)");
      snprintf(reason1, r1Sz, "PWM:%u V:%4.1fV AT %uRPM",
               (unsigned)live.field_pwm, vFilt, (unsigned)rpmSnap);
      snprintf(reason2, r2Sz, "REV >1200RPM TO TEST ALT/BELT");
    }
    else
    {
      bannerBg = COLOR_GREEN;
      bannerFg = COLOR_BLACK;
      snprintf(banner, bSz, "CHARGING OK");
      snprintf(reason1, r1Sz, "V:%4.1fV I:%+4.1fA PWM:%u",
               vFilt, iFilt, (unsigned)live.field_pwm);
      snprintf(reason2, r2Sz, "REGULATING TO 13.6V TARGET");
    }
    break;
  }
}

static void renderChargeDiagScreen(unsigned long now)
{
  static uint32_t lastSeqSeen = 0;

  portENTER_CRITICAL(&dataMux);
  float vFilt = voltage_filtered;
  float iFilt = current_A_filtered;
  uint16_t rpmSnap = rpm;
  unsigned long lastFastSnap = lastFastPacketTime;
  ChargeDiagInfo chgSnap = lastChargeDiag;
  ChargeLiveDiag live = liveChargeDiag;
  uint32_t hbSnap = last_regulator_heartbeat;
  portEXIT_CRITICAL(&dataMux);

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.setCursor(14, 18);
    tv.setTextColor(COLOR_CYAN);
    tv.print("CHARGE SYS DIAG");

    tv.drawFastHLine(14, 31, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 73, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 174, 228, COLOR_GRAY);

    needsFullRedraw = false;
    lastDiagDrawMs = 0;
    lastCountdownSec = -1;
    lastSeqSeen = chgSnap.seq;
  }

  if (currentState == STATE_CRANKING || chgSnap.seq != lastSeqSeen)
  {
    subScreenStartMs = now;
    lastSeqSeen = chgSnap.seq;
  }

  unsigned long elapsed = now - subScreenStartMs;
  if (elapsed >= MENU_CHARGE_DIAG_TIMEOUT_MS)
  {
    closeMenu(now);
    return;
  }

  if (lastDiagDrawMs == 0 || (now - lastDiagDrawMs >= 200UL))
  {
    lastDiagDrawMs = now;

    // Header state tag
    const char *stTag = getStateTag();
    tv.fillRect(190, 16, 52, 12, COLOR_BLACK);
    int16_t rx = 240 - (int16_t)(strlen(stTag) * 6);
    tv.setCursor(rx, 18);
    tv.setTextColor((currentState == STATE_CRANKING) ? COLOR_YELLOW
                    : ((currentState == STATE_RUNNING) ? COLOR_GREEN : COLOR_CYAN),
                    COLOR_BLACK);
    tv.print(stTag);

    bool hbOk = ((uint32_t)(now - hbSnap) < REGULATOR_HEARTBEAT_TIMEOUT_MS);
    uint16_t pwmPct = (uint16_t)((live.field_pwm * 100UL + 511UL) / 1023UL);

    char rowBuf[40];
    snprintf(rowBuf, sizeof(rowBuf), "V:%4.1fV(13.6) I:%+5.1fA C:%+3.0fA",
             vFilt, iFilt, live.i_cmd);
    drawStartDiagTextLine(37, rowBuf, COLOR_WHITE);

    snprintf(rowBuf, sizeof(rowBuf), "PWM:%4u(%3u%%) RPM:%4u RLY:%s",
             (unsigned)live.field_pwm, (unsigned)pwmPct, (unsigned)rpmSnap,
             live.relay_open ? "TRIP" : "OK");
    drawStartDiagTextLine(49, rowBuf, live.relay_open ? COLOR_RED : COLOR_WHITE);

    snprintf(rowBuf, sizeof(rowBuf), "ADC:%s/%s TRP:%u I2C:%u HB:%s",
             adcErrShortStr(live.adc_v_err), adcErrShortStr(live.adc_c_err),
             (unsigned)live.trip_count, (unsigned)live.i2c_recoveries,
             hbOk ? "OK" : "DEAD");
    uint8_t row3Color = (!hbOk || (live.fault_flags & CHG_FLT_SENSOR_ERR) != 0)
                            ? COLOR_RED
                            : ((live.trip_count > 0 || live.i2c_recoveries > 0) ? COLOR_YELLOW : COLOR_WHITE);
    drawStartDiagTextLine(61, rowBuf, row3Color);

    // Highlighted diagnosis banner + explanation
    char banner[40];
    char reason1[40];
    char reason2[40];
    uint8_t bannerBg = COLOR_BLACK;
    uint8_t bannerFg = COLOR_CYAN;
    getChargeDiagExplanation(live, chgSnap, vFilt, iFilt, rpmSnap, hbOk,
                             banner, sizeof(banner),
                             reason1, sizeof(reason1),
                             reason2, sizeof(reason2),
                             bannerBg, bannerFg);

    tv.fillRect(14, 79, 228, 15, bannerBg);
    tv.setCursor(18, 83);
    tv.setTextColor(bannerFg, bannerBg);
    tv.print(banner);

    uint8_t r1Color = (bannerBg == COLOR_GREEN) ? COLOR_GREEN
                      : ((bannerBg == COLOR_YELLOW) ? COLOR_YELLOW : COLOR_WHITE);
    drawStartDiagTextLine(100, reason1, r1Color);
    drawStartDiagTextLine(113, reason2, COLOR_GRAY);

    // Last latched fault snapshot
    if (chgSnap.cause == CHARGE_DIAG_NONE)
    {
      drawStartDiagTextLine(130, "LAST FAULT: NONE THIS SESSION", COLOR_GRAY);
    }
    else if (chgSnap.cause == CHARGE_DIAG_TRIP_ADC)
    {
      snprintf(rowBuf, sizeof(rowBuf), "LAST:ADC V:%s I:%s F:%u @%uRPM",
               adcErrShortStr(chgSnap.adc_v_err),
               adcErrShortStr(chgSnap.adc_c_err),
               (unsigned)chgSnap.raw_fails,
               (unsigned)chgSnap.rpm);
      drawStartDiagTextLine(130, rowBuf, COLOR_YELLOW);
    }
    else
    {
      snprintf(rowBuf, sizeof(rowBuf), "LAST:%-4s %4.1fV %+3.0fA P%u @%u",
               chargeCauseShortStr(chgSnap.cause),
               chgSnap.voltage_v, chgSnap.current_a,
               (unsigned)chgSnap.field_pwm, (unsigned)chgSnap.rpm);
      drawStartDiagTextLine(130, rowBuf, COLOR_YELLOW);
    }

    // Mode + Unresponsive accumulator
    snprintf(rowBuf, sizeof(rowBuf), "MODE:%-14s UNRESP:%3u%%",
             chargeRegModeShortStr(live.mode),
             (unsigned)live.undercharge_pct);
    drawStartDiagTextLine(143, rowBuf, (live.undercharge_pct > 0) ? COLOR_YELLOW : COLOR_CYAN);

    // Permission gate trace
    bool engOn = (currentState == STATE_RUNNING);
    bool dlyOk = engOn && (live.mode != CHG_MODE_SOFT_DELAY);
    bool adcOk = live.raw_valid && ((live.fault_flags & CHG_FLT_SENSOR_ERR) == 0);
    bool rlyOk = !live.relay_open;
    bool canOk = isCanActiveState(currentState) &&
                 isCanPacketFresh(now, lastFastSnap, FRONT_MCU_CAN_TIMEOUT_MS);
    snprintf(rowBuf, sizeof(rowBuf), "ENG:%s DLY:%s ADC:%s RLY:%s CAN:%s",
             engOn ? "ON" : "OF",
             !engOn ? "--" : (dlyOk ? "OK" : "WT"),
             adcOk ? "OK" : "NO",
             rlyOk ? "OK" : "OP",
             canOk ? "OK" : "OF");
    drawStartDiagTextLine(156, rowBuf, COLOR_GRAY);

    // Footer instruction
    tv.fillRect(14, 182, 200, 12, COLOR_BLACK);
    tv.setCursor(14, 184);
    bool showNoBrake = (chargeDiagNoBrakeUntilMs != 0 &&
                        (int32_t)(now - chargeDiagNoBrakeUntilMs) < 0);
    if (currentState == STATE_CRANKING)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("CRANKING ENGINE...");
    }
    else if (showNoBrake)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("HOLD BRAKE TO START!");
    }
    else if (currentState == STATE_RUNNING)
    {
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print("TAP/HOLD:EXIT  DRV:AUTO");
    }
    else
    {
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("BRK+TAP:START HOLD:EXIT");
    }
  }

  unsigned long remainingMs = (elapsed < MENU_CHARGE_DIAG_TIMEOUT_MS)
                                  ? (MENU_CHARGE_DIAG_TIMEOUT_MS - elapsed)
                                  : 0;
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

static void renderSensorDiagScreen(unsigned long now)
{
  static uint8_t lastStateDrawn = 255;

  if (needsFullRedraw)
  {
    tv.fillScreen(COLOR_BLACK);
    tv.setFont();
    tv.setTextSize(1);

    tv.setCursor(14, 18);
    tv.setTextColor(COLOR_CYAN);
    tv.print("LIVE SENSORS");

    tv.drawFastHLine(14, 29, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 82, 228, COLOR_GRAY);
    tv.drawFastHLine(14, 174, 228, COLOR_GRAY);

    needsFullRedraw = false;
    lastDiagDrawMs = 0;
    lastCountdownSec = -1;
    lastStateDrawn = 255;
  }

  bool stateChanged = (lastStateDrawn != 255) && ((uint8_t)currentState != lastStateDrawn);
  if (currentState == STATE_CRANKING || stateChanged)
  {
    subScreenStartMs = now;
  }

  unsigned long elapsed = now - subScreenStartMs;
  if (elapsed >= MENU_SENSOR_DIAG_TIMEOUT_MS)
  {
    closeMenu(now);
    return;
  }

  if (lastDiagDrawMs == 0 || stateChanged || (now - lastDiagDrawMs >= 200UL))
  {
    lastDiagDrawMs = now;
    lastStateDrawn = (uint8_t)currentState;

    // Header state tag
    const char *stTag = getStateTag();
    tv.fillRect(190, 16, 52, 12, COLOR_BLACK);
    int16_t rx = 240 - (int16_t)(strlen(stTag) * 6);
    tv.setCursor(rx, 18);
    tv.setTextColor((currentState == STATE_CRANKING) ? COLOR_YELLOW
                    : ((currentState == STATE_RUNNING) ? COLOR_GREEN : COLOR_CYAN),
                    COLOR_BLACK);
    tv.print(stTag);

    portENTER_CRITICAL(&dataMux);
    float vFilt = voltage_filtered;
    float iFilt = current_A_filtered;
    int16_t vRawSnap = ads_v_raw;
    int16_t iRawSnap = ads_i_raw;
    int16_t fuelRawSnap = ads_fuel;
    ChargeLiveDiag live = liveChargeDiag;
    uint16_t rpmSnap = rpm;
    uint16_t spdSnap = spd_t;
    uint8_t thSnap = th_switch_state;
    uint8_t dfcoSnap = dfco_cut_state;
    uint8_t ecoCutSnap = eco_cut_state;
    int16_t tempSnap = temp_out;
    uint16_t tempAdcSnap = front_temp_adc;
    uint8_t oilSnap = oil_level_t;
    uint8_t acSnap = ac_switch_state;
    uint8_t fanDutySnap = front_fan_duty;
    float vacSnap = vacuum_psi;
    float baroSnap = baro_psi;
    uint16_t mapAdcSnap = front_map_adc;
    bool mapFaultSnap = map_sensor_fault;
    float netPulseSnap = live_net_pulse_us;
    float injDutySnap = live_inj_duty_cycle;
    float injPerPsiSnap = live_inj_us_per_psi;
    unsigned long lastPktSnap = lastPacketTime;
    unsigned long lastFastSnap = lastFastPacketTime;
    unsigned long lastVacSnap = lastVacPacketTime;
    unsigned long lastEnvSnap = lastEnvPacketTime;
    unsigned long lastInjSnap = lastInjPacketTime;
    uint32_t canDropSnap = can_rx_dropped_frames;
    uint32_t canDupSnap = can_rx_duplicate_frames;
    uint16_t frontRstSnap = front_mcu_reset_count;
    portEXIT_CRITICAL(&dataMux);

    bool btnHeldNow = (digitalRead(PIN_BTN_START) == LOW);
    bool brakePinLow = (digitalRead(PIN_INPUT_BRAKE) == LOW);
    bool unlockActive = (digitalRead(PIN_WAKE_UNLOCK) == LOW);
    bool coolOk = coolant_level;
    uint8_t fuelPctSnap = percent;
    bool fuelValidSnap = fuel_level_valid;
    bool accOn = false;
    bool ignOn = false;
    bool startOn = false;
    getRelayCommandStates(accOn, ignOn, startOn);

    bool canActive = isCanActiveState(currentState);
    bool canAnyFresh = canActive && isCanPacketFresh(now, lastPktSnap, FRONT_MCU_TIMEOUT_MS);
    bool fastFresh = canActive && isCanPacketFresh(now, lastFastSnap, FRONT_MCU_CAN_TIMEOUT_MS);
    bool vacFresh = canActive && isCanPacketFresh(now, lastVacSnap, FRONT_MCU_CAN_TIMEOUT_MS);
    bool envFresh = canActive && isCanPacketFresh(now, lastEnvSnap, FRONT_MCU_TIMEOUT_MS);
    bool injFresh = canActive && isCanPacketFresh(now, lastInjSnap, FRONT_MCU_CAN_TIMEOUT_MS);

    char buf[40];

    // Cabin / Dashboard MCU sensors (y = 34..70)
    bool adcErr = (live.adc_v_err != ADC_ERR_NONE || live.adc_c_err != ADC_ERR_NONE);
    snprintf(buf, sizeof(buf), "V:%5.2fV(%5d) I:%+5.1fA(%5d)",
             vFilt, (int)vRawSnap, iFilt, (int)iRawSnap);
    drawStartDiagTextLine(34, buf, adcErr ? COLOR_RED : COLOR_WHITE);

    if (fuelValidSnap)
    {
      snprintf(buf, sizeof(buf), "FUEL:%3u%%(%5d)  COOL LVL:%s",
               (unsigned)fuelPctSnap, (int)fuelRawSnap, coolOk ? "OK" : "LOW");
    }
    else
    {
      snprintf(buf, sizeof(buf), "FUEL:---%%(%5d)  COOL LVL:%s",
               (int)fuelRawSnap, coolOk ? "OK" : "LOW");
    }
    uint8_t fuelCoolColor = !coolOk ? COLOR_RED : (!fuelValidSnap ? COLOR_YELLOW : COLOR_WHITE);
    drawStartDiagTextLine(46, buf, fuelCoolColor);

    const char *brkStr = !ignOn ? "---" : (brakePinLow ? "ON" : "OFF");
    snprintf(buf, sizeof(buf), "BRK:%-3s  BTN:%-3s  UNLK:%-3s  ADC:%s/%s",
             brkStr,
             btnHeldNow ? "HLD" : "OFF",
             unlockActive ? "ACT" : "OFF",
             adcErrShortStr(live.adc_v_err),
             adcErrShortStr(live.adc_c_err));
    drawStartDiagTextLine(58, buf, (adcErr || brakePinLow || unlockActive) ? COLOR_YELLOW : COLOR_WHITE);

    uint16_t fldPct = (uint16_t)((live.field_pwm * 100UL + 511UL) / 1023UL);
    snprintf(buf, sizeof(buf), "RLY:A%u I%u S%u  FLD:%4u(%3u%%) FR:%s",
             accOn ? 1U : 0U, ignOn ? 1U : 0U, startOn ? 1U : 0U,
             (unsigned)live.field_pwm, (unsigned)fldPct,
             live.relay_open ? "TRIP" : "OK");
    drawStartDiagTextLine(70, buf, live.relay_open ? COLOR_RED : (startOn ? COLOR_YELLOW : COLOR_GRAY));

    // Front MCU CAN status & sensors (y = 87..159)
    if (!canActive)
    {
      snprintf(buf, sizeof(buf), "FRONT:OFF(%s)  D:%lu R:%lu RST:%u",
               getStateTag(), (unsigned long)canDropSnap, (unsigned long)canDupSnap,
               (unsigned)frontRstSnap);
      drawStartDiagTextLine(87, buf, COLOR_GRAY);
    }
    else if (canAnyFresh)
    {
      snprintf(buf, sizeof(buf), "FRONT:LIVE  D:%lu R:%lu RST:%u",
               (unsigned long)canDropSnap, (unsigned long)canDupSnap,
               (unsigned)frontRstSnap);
      drawStartDiagTextLine(87, buf, (frontRstSnap > 0) ? COLOR_YELLOW : COLOR_GREEN);
    }
    else
    {
      snprintf(buf, sizeof(buf), "FRONT:TIMEOUT D:%lu R:%lu RST:%u",
               (unsigned long)canDropSnap, (unsigned long)canDupSnap,
               (unsigned)frontRstSnap);
      drawStartDiagTextLine(87, buf, COLOR_RED);
    }

    if (fastFresh)
    {
      snprintf(buf, sizeof(buf), "RPM:%4u  SPD:%3ukmh  TH:%s",
               (unsigned)rpmSnap, (unsigned)spdSnap, thSnap ? "IDLE" : "OPEN");
      drawStartDiagTextLine(99, buf, COLOR_WHITE);
    }
    else
    {
      drawStartDiagTextLine(99, "RPM:----  SPD:---kmh  TH:----", COLOR_GRAY);
    }

    if (envFresh)
    {
      uint16_t fanPct = (uint16_t)((fanDutySnap * 100UL + 127UL) / 255UL);
      snprintf(buf, sizeof(buf), "TMP:%3dC(%4u)  FAN:%3u%%(%3u)",
               (int)tempSnap, (unsigned)tempAdcSnap, (unsigned)fanPct, (unsigned)fanDutySnap);
      bool tempAlert = (tempSnap >= OVERHEAT_TEMP_C || tempAdcSnap >= 990U);
      drawStartDiagTextLine(111, buf, tempAlert ? COLOR_RED : COLOR_WHITE);
    }
    else
    {
      drawStartDiagTextLine(111, "TMP:---C(----)  FAN:---%(---)", COLOR_GRAY);
    }

    bool baroOk = isBaroValid(baroSnap);
    if (vacFresh && mapFaultSnap)
    {
      snprintf(buf, sizeof(buf), "MAP:FAULT  ADC:%4u  BARO:--.-", (unsigned)mapAdcSnap);
      drawStartDiagTextLine(123, buf, COLOR_RED);
    }
    else if (vacFresh)
    {
      if (baroOk)
      {
        snprintf(buf, sizeof(buf), "VAC:%4.1f  BARO:%4.1f  MAP:%4u",
                 vacSnap, baroSnap, (unsigned)mapAdcSnap);
      }
      else
      {
        snprintf(buf, sizeof(buf), "VAC:%4.1f  BARO:--.-  MAP:%4u",
                 vacSnap, (unsigned)mapAdcSnap);
      }
      drawStartDiagTextLine(123, buf, COLOR_WHITE);
    }
    else
    {
      if (baroOk)
      {
        snprintf(buf, sizeof(buf), "VAC:--.-  BARO:%4.1f  MAP:----", baroSnap);
      }
      else
      {
        snprintf(buf, sizeof(buf), "VAC:--.-  BARO:--.-  MAP:----");
      }
      drawStartDiagTextLine(123, buf, COLOR_GRAY);
    }

    if (injFresh)
    {
      float pulseMs = netPulseSnap * 0.001f;
      if (pulseMs < 0.0f)
        pulseMs = 0.0f;
      if (pulseMs > 99.99f)
        pulseMs = 99.99f;
      const char *cutStr = dfcoSnap ? "DFCO" : (ecoCutSnap ? "ECO" : "OFF");
      snprintf(buf, sizeof(buf), "INJ:%4.2fms DTY:%4.1f%% CUT:%-4s",
               pulseMs, injDutySnap, cutStr);
      drawStartDiagTextLine(135, buf, (dfcoSnap || ecoCutSnap) ? COLOR_CYAN : COLOR_WHITE);
    }
    else
    {
      drawStartDiagTextLine(135, "INJ:-.--ms DTY:--.-% CUT:----", COLOR_GRAY);
    }

    if (envFresh)
    {
      if (injFresh)
      {
        snprintf(buf, sizeof(buf), "OIL:%-3s  A/C:%-3s  INJ/P:%4.0f",
                 oilSnap ? "LOW" : "OK", acSnap ? "ON" : "OFF", injPerPsiSnap);
      }
      else
      {
        snprintf(buf, sizeof(buf), "OIL:%-3s  A/C:%-3s  INJ/P:----",
                 oilSnap ? "LOW" : "OK", acSnap ? "ON" : "OFF");
      }
      drawStartDiagTextLine(147, buf, oilSnap ? COLOR_RED : COLOR_WHITE);
    }
    else
    {
      drawStartDiagTextLine(147, "OIL:---  A/C:---  INJ/P:----", COLOR_GRAY);
    }

    const char *keyStr = setting_valet_mode ? "VALET"
                         : (phoneAuthBypassed ? "BYP"
                            : (phoneAuthorized ? "PHONE" : "NONE"));
    if (vacFresh && !mapFaultSnap && baroOk)
    {
      float mapAbs = baroSnap - vacSnap;
      if (mapAbs < 0.0f)
        mapAbs = 0.0f;
      int loadPct = (int)lroundf((mapAbs / baroSnap) * 100.0f);
      if (loadPct < 0)
        loadPct = 0;
      if (loadPct > 100)
        loadPct = 100;
      snprintf(buf, sizeof(buf), "MAP:%4.1fpsi LD:%3d%% KEY:%-5s",
               mapAbs, loadPct, keyStr);
      drawStartDiagTextLine(159, buf, COLOR_WHITE);
    }
    else
    {
      snprintf(buf, sizeof(buf), "MAP:--.-psi LD:---%% KEY:%-5s", keyStr);
      drawStartDiagTextLine(159, buf, COLOR_GRAY);
    }

    // Footer instruction
    tv.fillRect(14, 182, 200, 12, COLOR_BLACK);
    tv.setCursor(14, 184);
    if (currentState == STATE_CRANKING)
    {
      tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
      tv.print("CRANKING ENGINE...");
    }
    else if (currentState == STATE_RUNNING)
    {
      tv.setTextColor(COLOR_GREEN, COLOR_BLACK);
      tv.print("TAP/HOLD:EXIT  DRV:AUTO");
    }
    else
    {
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("TAP:IGN/ST  HOLD:EXIT");
    }
  }

  unsigned long remainingMs = (elapsed < MENU_SENSOR_DIAG_TIMEOUT_MS)
                                  ? (MENU_SENSOR_DIAG_TIMEOUT_MS - elapsed)
                                  : 0;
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

void updateAndRenderMenu(unsigned long now)
{
  if (menuMode == MENU_CLOSED)
    return;

  // Safety auto-exit if engine starts or vehicle moves
  if (spd > 0 ||
      currentState == STATE_AUTO_STOP ||
      (menuMode != MENU_START_DIAG && menuMode != MENU_CHARGE_DIAG &&
       menuMode != MENU_SENSOR_DIAG &&
       (currentState == STATE_RUNNING || currentState == STATE_CRANKING)))
  {
    closeMenu(now);
    return;
  }

  // Keep sleep timeout deferred while actively interacting with the menu
  standbyStartTime = now;

  switch (menuMode)
  {
  case MENU_LIST:
  case MENU_DIAG_LIST:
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
  case MENU_START_DIAG:
    renderStartDiagScreen(now);
    break;
  case MENU_CHARGE_DIAG:
    renderChargeDiagScreen(now);
    break;
  case MENU_SENSOR_DIAG:
    renderSensorDiagScreen(now);
    break;
  default:
    closeMenu(now);
    break;
  }
}
