#include "acc_display.h"
#include "config.h"
#include "display.h"
#include "globals.h"
#include "pushstart.h"
#include "security.h"
#include <ESP_8_BIT_GFX.h>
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
static constexpr uint8_t COLOR_DARK_GRAY = 0x49;

static constexpr uint8_t SPARK_N = 64;

// Session state
static bool accStaticDrawn = false;
static SystemState prevObservedState = STATE_SLEEP;
static unsigned long accEnterMs = 0;
static unsigned long lastAhMs = 0;
static float accAhUsed = 0.0f;
static float accMinV = 99.0f;
static bool accMinVInit = false;

// Rolling voltage sparkline buffer
static float sparkBuf[SPARK_N] = {};
static uint8_t sparkCount = 0;
static uint8_t sparkHead = 0;
static unsigned long lastSparkMs = 0;

// Rotating smart info deck
static uint8_t activeCard = 0; // 0 = FUEL & TANK, 1 = LAST DRIVE / TRIP
static unsigned long cardSwitchMs = 0;
static int8_t drawnCard = -1;

// Differential render caches
static unsigned long lastUpdateMs = 0;
static bool lastBlinkDrawn = false;
static uint8_t lastScanDots = 255;

static char lastHeaderTitle[16] = "";
static char lastAuthStr[20] = "";
static uint8_t lastAuthColor = 0;

static char lastVoltStr[10] = "";
static uint8_t lastVoltColor = 0;
static char lastCurrStr[10] = "";
static uint8_t lastCurrColor = 0;
static char lastPwrStr[14] = "";
static uint8_t lastPwrColor = 0;
static char lastAhStr[14] = "";
static uint8_t lastAhColor = 0;

static int16_t lastVBarW = -1;
static uint8_t lastVBarColor = 0;

static char lastMinVStr[18] = "";
static uint8_t lastMinVColor = 0;
static char lastBatRStr[18] = "";
static uint8_t lastBatRColor = 0;
static char lastStrStatStr[18] = "";
static uint8_t lastStrStatColor = 0;

static int16_t lastFuelBarW = -1;
static uint8_t lastFuelBarColor = 0;
static char lastCardHeaderStr[24] = "";
static uint8_t lastCardHeaderColor = 0;
static char lastCardLine1[40] = "";
static uint8_t lastCardLine1Color = 0;
static char lastCardLine2[40] = "";
static uint8_t lastCardLine2Color = 0;
static char lastCardLine3[40] = "";
static uint8_t lastCardLine3Color = 0;
static char lastCardLine4[40] = "";
static uint8_t lastCardLine4Color = 0;

static char lastSleepLblStr[24] = "";
static uint8_t lastSleepLblColor = 0;
static char lastSleepTimeStr[12] = "";
static uint8_t lastSleepTimeColor = 0;
static int16_t lastSleepBarW = -1;
static uint8_t lastSleepBarColor = 0;

static char lastFooter1Str[42] = "";
static uint8_t lastFooter1Color = 0;
static char lastFooter2RightStr[20] = "";
static uint8_t lastFooter2RightColor = 0;

static void clearCardCaches()
{
  lastFuelBarW = -1;
  lastFuelBarColor = 0;
  lastCardHeaderStr[0] = '\0';
  lastCardHeaderColor = 0;
  lastCardLine1[0] = '\0';
  lastCardLine1Color = 0;
  lastCardLine2[0] = '\0';
  lastCardLine2Color = 0;
  lastCardLine3[0] = '\0';
  lastCardLine3Color = 0;
  lastCardLine4[0] = '\0';
  lastCardLine4Color = 0;
}

void resetAccDisplayCache(bool resetSession)
{
  accStaticDrawn = false;
  drawnCard = -1;
  lastUpdateMs = 0;
  lastBlinkDrawn = false;
  lastScanDots = 255;

  lastHeaderTitle[0] = '\0';
  lastAuthStr[0] = '\0';
  lastAuthColor = 0;

  lastVoltStr[0] = '\0';
  lastVoltColor = 0;
  lastCurrStr[0] = '\0';
  lastCurrColor = 0;
  lastPwrStr[0] = '\0';
  lastPwrColor = 0;
  lastAhStr[0] = '\0';
  lastAhColor = 0;

  lastVBarW = -1;
  lastVBarColor = 0;

  lastMinVStr[0] = '\0';
  lastMinVColor = 0;
  lastBatRStr[0] = '\0';
  lastBatRColor = 0;
  lastStrStatStr[0] = '\0';
  lastStrStatColor = 0;

  clearCardCaches();

  lastSleepLblStr[0] = '\0';
  lastSleepLblColor = 0;
  lastSleepTimeStr[0] = '\0';
  lastSleepTimeColor = 0;
  lastSleepBarW = -1;
  lastSleepBarColor = 0;

  lastFooter1Str[0] = '\0';
  lastFooter1Color = 0;
  lastFooter2RightStr[0] = '\0';
  lastFooter2RightColor = 0;

  if (resetSession)
  {
    accEnterMs = 0;
    lastAhMs = 0;
    accAhUsed = 0.0f;
    accMinV = 99.0f;
    accMinVInit = false;
    sparkCount = 0;
    sparkHead = 0;
    lastSparkMs = 0;
    cardSwitchMs = 0;
    activeCard = (stoppedToAcc || session_distance_km > 0.01 || session_fuel_liters > 0.001) ? 1 : 0;
  }
}

static uint8_t getVoltageColor(float v, bool adcLive, bool blink)
{
  if (!adcLive)
  {
    return COLOR_RED;
  }
  if (v >= ACC_BATT_GOOD_V)
  {
    return COLOR_GREEN;
  }
  if (v >= ACC_BATT_WARN_V)
  {
    return COLOR_WHITE;
  }
  if (v >= ACC_BATT_LOW_WARN_V)
  {
    return COLOR_YELLOW;
  }
  return blink ? COLOR_RED : COLOR_YELLOW;
}

static void drawStaticAccFrame()
{
  tv.setFont();
  tv.setTextSize(1);

  // Top [ACC] badge
  tv.fillRect(12, 14, 26, 11, COLOR_CYAN);
  tv.setCursor(16, 16);
  tv.setTextColor(COLOR_BLACK);
  tv.print("ACC");

  // Section dividers
  tv.drawFastHLine(12, 28, 232, COLOR_GRAY);
  tv.drawFastHLine(12, 93, 232, COLOR_GRAY);
  tv.drawFastHLine(12, 157, 232, COLOR_GRAY);
  tv.drawFastHLine(12, 184, 232, COLOR_GRAY);

  // Frames for voltage bar, sparkline, and auto-sleep countdown bar
  tv.drawRect(14, 53, 228, 7, COLOR_GRAY);
  tv.drawRect(14, 64, 134, 26, COLOR_DARK_GRAY);
  tv.drawRect(14, 172, 228, 7, COLOR_GRAY);

  // Static footer left hint
  tv.setCursor(14, 200);
  tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
  tv.print("HOLD 2S:MENU");
}

static void pushSparkSample(float v)
{
  sparkBuf[sparkHead] = v;
  sparkHead = (uint8_t)((sparkHead + 1U) % SPARK_N);
  if (sparkCount < SPARK_N)
  {
    sparkCount++;
  }
}

static void drawSparkline(float currentV, bool adcLive, bool blink)
{
  tv.fillRect(15, 65, 132, 24, COLOR_BLACK);

  if (sparkCount == 0)
  {
    tv.setCursor(38, 73);
    tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
    tv.print("WAITING ADC...");
    return;
  }

  float minV = 99.0f;
  float maxV = -99.0f;
  uint8_t oldestIdx = (sparkCount < SPARK_N) ? 0 : sparkHead;

  for (uint8_t i = 0; i < sparkCount; i++)
  {
    uint8_t idx = (uint8_t)((oldestIdx + i) % SPARK_N);
    float s = sparkBuf[idx];
    if (s < minV) minV = s;
    if (s > maxV) maxV = s;
  }

  float lo = minV - 0.12f;
  float hi = maxV + 0.12f;
  if (hi - lo < 0.60f)
  {
    float mid = 0.5f * (lo + hi);
    lo = mid - 0.30f;
    hi = mid + 0.30f;
  }
  if (lo < 10.5f) lo = 10.5f;
  if (hi > 14.6f) hi = 14.6f;
  if (hi - lo < 0.30f) hi = lo + 0.30f;

  // Reference line at 12.5V if in range, otherwise midpoint
  float refV = (12.5f >= lo && 12.5f <= hi) ? 12.5f : (0.5f * (lo + hi));
  int16_t refY = (int16_t)(87 - lroundf(((refV - lo) / (hi - lo)) * 21.0f));
  if (refY < 66) refY = 66;
  if (refY > 87) refY = 87;
  tv.drawFastHLine(16, refY, 130, COLOR_DARK_GRAY);

  uint8_t traceColor = COLOR_CYAN;
  if (!adcLive)
  {
    traceColor = COLOR_RED;
  }
  else if (currentV >= ACC_BATT_GOOD_V)
  {
    traceColor = COLOR_GREEN;
  }
  else if (currentV >= ACC_BATT_WARN_V)
  {
    traceColor = COLOR_CYAN;
  }
  else if (currentV >= ACC_BATT_LOW_WARN_V)
  {
    traceColor = COLOR_YELLOW;
  }
  else
  {
    traceColor = blink ? COLOR_RED : COLOR_YELLOW;
  }

  int16_t prevX = 0;
  int16_t prevY = 0;
  for (uint8_t i = 0; i < sparkCount; i++)
  {
    uint8_t idx = (uint8_t)((oldestIdx + i) % SPARK_N);
    float s = sparkBuf[idx];
    float norm = (s - lo) / (hi - lo);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;

    int16_t x = (int16_t)(144 - (int16_t)((sparkCount - 1U - i) * 2U));
    int16_t y = (int16_t)(87 - lroundf(norm * 21.0f));
    if (y < 66) y = 66;
    if (y > 87) y = 87;

    if (i > 0)
    {
      tv.drawLine(prevX, prevY, x, y, traceColor);
    }
    prevX = x;
    prevY = y;
  }

  // Highlight latest sample point
  tv.fillRect(prevX - 1, prevY - 1, 2, 2, COLOR_WHITE);
}

static void drawCachedTextLine(int16_t x, int16_t y, const char *text, uint8_t color,
                               char *cacheBuf, size_t cacheSize, uint8_t &cacheColor,
                               bool force)
{
  if (force || strcmp(text, cacheBuf) != 0 || color != cacheColor)
  {
    tv.setCursor(x, y);
    tv.setTextColor(color, COLOR_BLACK);
    tv.print(text);
    snprintf(cacheBuf, cacheSize, "%s", text);
    cacheColor = color;
  }
}

void renderAccDisplay(unsigned long now, float voltageV, float currentA,
                      float fuelPercentF, const char *resetLabel)
{
  // Keep boot chime active and ensure buzzer never stays stuck on ACC entry
  bool chime = stepBootChime(now);
  if (!isTonePlaying())
  {
    digitalWrite(buzzer_pin, chime ? HIGH : LOW);
  }

  // Detect fresh entry into STATE_ACC
  if (currentState == STATE_ACC && prevObservedState != STATE_ACC)
  {
    resetAccDisplayCache(true);
    accEnterMs = (now != 0) ? now : 1;
    lastAhMs = now;
    cardSwitchMs = now;
  }
  else if (accEnterMs == 0)
  {
    accEnterMs = (now != 0) ? now : 1;
    lastAhMs = now;
    cardSwitchMs = now;
  }
  prevObservedState = currentState;

  // Snapshot shared Core 0 diagnostics safely
  portENTER_CRITICAL(&dataMux);
  ChargeLiveDiag snapLiveDiag = liveChargeDiag;
  ChargeDiagInfo snapLastDiag = lastChargeDiag;
  uint32_t snapRegHeartbeat = last_regulator_heartbeat;
  portEXIT_CRITICAL(&dataMux);

  bool adcLive = (snapRegHeartbeat != 0) && (snapLiveDiag.mode != CHG_MODE_SENSOR_ERR);

  // Rotate smart info deck every ACC_CARD_CYCLE_MS while in ACC
  if (currentState == STATE_ACC && (now - cardSwitchMs >= ACC_CARD_CYCLE_MS))
  {
    activeCard = (activeCard == 0) ? 1 : 0;
    cardSwitchMs = now;
  }

  bool force = false;
  if (!accStaticDrawn)
  {
    drawStaticAccFrame();
    accStaticDrawn = true;
    force = true;
  }

  uint8_t scanDots = (uint8_t)((now / 500UL) % 3UL);
  bool blinkChanged = (lowBlinkState != lastBlinkDrawn);
  bool scanChanged = (!isPhoneAuthorized() && isBLEScanning() && scanDots != lastScanDots);
  bool cardChanged = (activeCard != drawnCard);
  bool due = (lastUpdateMs == 0) || (now - lastUpdateMs >= ACC_DISPLAY_UPDATE_MS);

  if (!force && !due && !blinkChanged && !scanChanged && !cardChanged)
  {
    return;
  }

  tv.setFont();
  tv.setTextSize(1);

  if (due || force)
  {
    // Integrate ACC discharge Ah & session min voltage when ADC is healthy
    if (currentState == STATE_ACC && adcLive)
    {
      if (lastAhMs != 0 && now > lastAhMs)
      {
        float dt = (float)(now - lastAhMs) / 1000.0f;
        if (dt > 0.0f && dt <= 2.0f && currentA < -0.15f)
        {
          accAhUsed += (-currentA) * (dt / 3600.0f);
        }
      }
      lastAhMs = now;

      if (voltageV > 5.0f && voltageV < 18.0f)
      {
        if (!accMinVInit || voltageV < accMinV)
        {
          accMinV = voltageV;
          accMinVInit = true;
        }
      }
    }
    else
    {
      lastAhMs = now;
    }

    lastUpdateMs = now;
  }

  // Update sparkline on seed or interval
  bool sparkUpdated = false;
  if (currentState == STATE_ACC && adcLive && voltageV > 5.0f && voltageV < 18.0f)
  {
    if (sparkCount == 0 || (now - lastSparkMs >= ACC_SPARKLINE_INTERVAL_MS))
    {
      pushSparkSample(voltageV);
      lastSparkMs = now;
      sparkUpdated = true;
    }
  }

  // --- Zone 1: Header (y = 16) ---
  const char *hdrTitle = (stoppedToAcc || session_distance_km > 0.01) ? "POST-DRIVE" : "ACCESSORY ";
  if (force || strcmp(hdrTitle, lastHeaderTitle) != 0)
  {
    tv.setCursor(42, 16);
    tv.setTextColor(COLOR_WHITE, COLOR_BLACK);
    tv.print(hdrTitle);
    snprintf(lastHeaderTitle, sizeof(lastHeaderTitle), "%s", hdrTitle);
  }

  const char *prefix = extendedSleepActive ? "6H " : "";
  char authTag[12];
  uint8_t authColor = COLOR_WHITE;
  if (setting_valet_mode)
  {
    snprintf(authTag, sizeof(authTag), "VALET");
    authColor = COLOR_YELLOW;
  }
  else if (phoneAuthBypassed)
  {
    snprintf(authTag, sizeof(authTag), "BYPASS");
    authColor = COLOR_YELLOW;
  }
  else if (isPhoneAuthorized())
  {
    snprintf(authTag, sizeof(authTag), "KEY:OK");
    authColor = COLOR_GREEN;
  }
  else if (isBLEScanning())
  {
    snprintf(authTag, sizeof(authTag), "SCAN%s",
             (scanDots == 0) ? "." : ((scanDots == 1) ? ".." : "..."));
    authColor = COLOR_CYAN;
  }
  else
  {
    snprintf(authTag, sizeof(authTag), "NO KEY");
    authColor = lowBlinkState ? COLOR_RED : COLOR_GRAY;
  }

  char fullAuth[20];
  snprintf(fullAuth, sizeof(fullAuth), "%s%s", prefix, authTag);
  if (force || strcmp(fullAuth, lastAuthStr) != 0 || authColor != lastAuthColor)
  {
    tv.fillRect(120, 16, 124, 8, COLOR_BLACK);
    int16_t rx = (int16_t)(244 - (int16_t)(strlen(fullAuth) * 6));
    if (rx < 120) rx = 120;
    tv.setCursor(rx, 16);
    if (extendedSleepActive)
    {
      tv.setTextColor(COLOR_CYAN, COLOR_BLACK);
      tv.print(prefix);
    }
    tv.setTextColor(authColor, COLOR_BLACK);
    tv.print(authTag);
    snprintf(lastAuthStr, sizeof(lastAuthStr), "%s", fullAuth);
    lastAuthColor = authColor;
  }

  // --- Zone 2: Live Battery Power Hero (y = 33..89) ---
  char vBuf[10];
  if (!adcLive)
  {
    snprintf(vBuf, sizeof(vBuf), "--.--V");
  }
  else
  {
    snprintf(vBuf, sizeof(vBuf), "%5.2fV", constrain(voltageV, 0.0f, 99.99f));
  }
  uint8_t vColor = getVoltageColor(voltageV, adcLive, lowBlinkState);

  if (force || strcmp(vBuf, lastVoltStr) != 0 || vColor != lastVoltColor)
  {
    tv.setCursor(14, 33);
    tv.setTextSize(2);
    tv.setTextColor(vColor, COLOR_BLACK);
    tv.print(vBuf);
    tv.setTextSize(1);
    snprintf(lastVoltStr, sizeof(lastVoltStr), "%s", vBuf);
    lastVoltColor = vColor;
  }

  char cBuf[10];
  uint8_t cColor = COLOR_WHITE;
  if (!adcLive)
  {
    snprintf(cBuf, sizeof(cBuf), " ---A ");
    cColor = COLOR_RED;
  }
  else
  {
    float clampedI = constrain(currentA, -999.0f, 999.0f);
    if (fabsf(clampedI) >= 99.95f)
    {
      snprintf(cBuf, sizeof(cBuf), "%+5.0fA", clampedI);
    }
    else
    {
      snprintf(cBuf, sizeof(cBuf), "%+5.1fA", clampedI);
    }
    if (clampedI < -15.0f)
    {
      cColor = COLOR_YELLOW;
    }
    else if (clampedI < -0.5f)
    {
      cColor = COLOR_CYAN;
    }
    else if (clampedI > 0.5f)
    {
      cColor = COLOR_GREEN;
    }
    else
    {
      cColor = COLOR_WHITE;
    }
  }

  if (force || strcmp(cBuf, lastCurrStr) != 0 || cColor != lastCurrColor)
  {
    tv.setCursor(94, 33);
    tv.setTextSize(2);
    tv.setTextColor(cColor, COLOR_BLACK);
    tv.print(cBuf);
    tv.setTextSize(1);
    snprintf(lastCurrStr, sizeof(lastCurrStr), "%s", cBuf);
    lastCurrColor = cColor;
  }

  // Watts & ACC Session Ah
  char pBuf[14];
  uint8_t pColor = COLOR_GRAY;
  if (!adcLive)
  {
    snprintf(pBuf, sizeof(pBuf), "PWR: ---W ");
  }
  else
  {
    float watts = constrain(voltageV * currentA, -999.0f, 999.0f);
    snprintf(pBuf, sizeof(pBuf), "PWR:%+4.0fW ", watts);
    if (watts <= -100.0f) pColor = COLOR_YELLOW;
    else if (watts <= -10.0f) pColor = COLOR_CYAN;
    else if (watts >= 10.0f) pColor = COLOR_GREEN;
    else pColor = COLOR_WHITE;
  }
  drawCachedTextLine(174, 33, pBuf, pColor, lastPwrStr, sizeof(lastPwrStr), lastPwrColor, force);

  char ahBuf[14];
  uint8_t ahColor = (accAhUsed >= 0.01f) ? COLOR_CYAN : COLOR_GRAY;
  if (accAhUsed < 10.0f)
  {
    snprintf(ahBuf, sizeof(ahBuf), "USE:%4.2fAh", accAhUsed);
  }
  else
  {
    snprintf(ahBuf, sizeof(ahBuf), "USE:%4.1fAh", constrain(accAhUsed, 0.0f, 99.9f));
  }
  drawCachedTextLine(174, 43, ahBuf, ahColor, lastAhStr, sizeof(lastAhStr), lastAhColor, force);

  // LiFePO4 Voltage Health Bar (11.50V .. 13.60V -> 0 .. 226 px)
  int16_t vBarW = 0;
  uint8_t vBarColor = COLOR_RED;
  if (adcLive)
  {
    float norm = (voltageV - 11.50f) / (13.60f - 11.50f);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    vBarW = (int16_t)lroundf(norm * 226.0f);

    if (voltageV >= ACC_BATT_GOOD_V) vBarColor = COLOR_GREEN;
    else if (voltageV >= ACC_BATT_WARN_V) vBarColor = COLOR_CYAN;
    else if (voltageV >= ACC_BATT_LOW_WARN_V) vBarColor = COLOR_YELLOW;
    else vBarColor = COLOR_RED;
  }

  if (force || vBarW != lastVBarW || vBarColor != lastVBarColor)
  {
    if (vBarW > 0)
    {
      tv.fillRect(15, 54, vBarW, 5, vBarColor);
    }
    if (vBarW < 226)
    {
      tv.fillRect(15 + vBarW, 54, 226 - vBarW, 5, COLOR_BLACK);
    }
    // Reference ticks at 12.0V (54 px) and 13.0V (161 px)
    tv.drawFastVLine(15 + 54, 54, 5, (54 < vBarW) ? COLOR_BLACK : COLOR_DARK_GRAY);
    tv.drawFastVLine(15 + 161, 54, 5, (161 < vBarW) ? COLOR_BLACK : COLOR_DARK_GRAY);
    lastVBarW = vBarW;
    lastVBarColor = vBarColor;
  }

  // Sparkline
  if (force || sparkUpdated || (adcLive && voltageV < ACC_BATT_LOW_WARN_V && blinkChanged))
  {
    drawSparkline(voltageV, adcLive, lowBlinkState);
  }

  // Right-side Health Stats (x = 154, y = 64 / 73 / 82)
  char minBuf[18];
  uint8_t minColor = COLOR_GRAY;
  if (accMinVInit)
  {
    snprintf(minBuf, sizeof(minBuf), "MIN:%5.2fV     ", accMinV);
    if (accMinV < 12.0f) minColor = COLOR_RED;
    else if (accMinV < 12.4f) minColor = COLOR_YELLOW;
    else minColor = COLOR_WHITE;
  }
  else
  {
    snprintf(minBuf, sizeof(minBuf), "MIN: --.--V    ");
  }
  drawCachedTextLine(154, 64, minBuf, minColor, lastMinVStr, sizeof(lastMinVStr), lastMinVColor, force);

  char batBuf[18];
  uint8_t batColor = COLOR_GRAY;
  if (compounded_r_int >= 0.5f && !isnan(compounded_r_int) && !isinf(compounded_r_int))
  {
    snprintf(batBuf, sizeof(batBuf), "BAT:%4.1fmO     ", constrain(compounded_r_int, 0.5f, 99.9f));
    if (compounded_r_int < 12.0f) batColor = COLOR_GREEN;
    else if (compounded_r_int < 20.0f) batColor = COLOR_YELLOW;
    else batColor = COLOR_RED;
  }
  else
  {
    snprintf(batBuf, sizeof(batBuf), "BAT: ---       ");
  }
  drawCachedTextLine(154, 73, batBuf, batColor, lastBatRStr, sizeof(lastBatRStr), lastBatRColor, force);

  char strBuf[18];
  uint8_t strColor = COLOR_GRAY;
  if (starter_fault_code != STARTER_OK)
  {
    snprintf(strBuf, sizeof(strBuf), "STR:FAULT!     ");
    strColor = COLOR_RED;
  }
  else if (starter_base_samples >= STARTER_LEARN_MIN_STARTS)
  {
    snprintf(strBuf, sizeof(strBuf), "STR:OK %3.0fms   ", constrain(starter_base_lat_ms, 0.0f, 999.0f));
    strColor = COLOR_GREEN;
  }
  else if (starter_base_samples > 0)
  {
    snprintf(strBuf, sizeof(strBuf), "STR:LRN %u/%u    ",
             (unsigned)starter_base_samples, (unsigned)STARTER_LEARN_MIN_STARTS);
    strColor = COLOR_WHITE;
  }
  else
  {
    snprintf(strBuf, sizeof(strBuf), "STR:READY      ");
  }
  drawCachedTextLine(154, 82, strBuf, strColor, lastStrStatStr, sizeof(lastStrStatStr), lastStrStatColor, force);

  // --- Zone 3: Dynamic Rotating Info Deck (y = 97..153) ---
  bool deckFullRedraw = force || cardChanged;
  if (deckFullRedraw)
  {
    tv.fillRect(12, 95, 232, 60, COLOR_BLACK);
    clearCardCaches();
    drawnCard = (int8_t)activeCard;
  }

  if (activeCard == 0)
  {
    // Card 0: FUEL & TANK
    drawCachedTextLine(14, 97, "FUEL & TANK", COLOR_CYAN,
                       lastCardHeaderStr, sizeof(lastCardHeaderStr), lastCardHeaderColor, deckFullRedraw);
    if (deckFullRedraw)
    {
      tv.setCursor(224, 97);
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("1/2");
      tv.drawRect(14, 110, 136, 11, COLOR_WHITE);
    }

    int16_t fBarW = 0;
    uint8_t fBarColor = COLOR_GRAY;
    if (fuel_level_valid)
    {
      fBarW = (int16_t)lroundf((constrain(fuelPercentF, 0.0f, 100.0f) / 100.0f) * 132.0f);
      if (percent <= LOW_FUEL_LEVEL) fBarColor = COLOR_RED;
      else if (percent >= 25) fBarColor = COLOR_GREEN;
      else fBarColor = COLOR_YELLOW;
    }
    if (deckFullRedraw || fBarW != lastFuelBarW || fBarColor != lastFuelBarColor)
    {
      if (fBarW > 0)
      {
        tv.fillRect(16, 112, fBarW, 7, fBarColor);
      }
      if (fBarW < 132)
      {
        tv.fillRect(16 + fBarW, 112, 132 - fBarW, 7, COLOR_BLACK);
      }
      lastFuelBarW = fBarW;
      lastFuelBarColor = fBarColor;
    }

    float eff_l_100km = (last_known_avg_l_100km >= 3.0f && last_known_avg_l_100km <= 25.0f)
                            ? last_known_avg_l_100km
                            : DEFAULT_CONSUMPTION_L_100KM;
    if (session_distance_km > 0.001)
    {
      float sessAvg = (float)((session_fuel_liters / session_distance_km) * 100.0);
      if (sessAvg >= 3.0f && sessAvg <= 25.0f)
      {
        eff_l_100km = sessAvg;
      }
    }

    char line1[40];
    uint8_t line1Color = COLOR_WHITE;
    if (fuel_level_valid)
    {
      float remL = (constrain(fuelPercentF, 0.0f, 100.0f) / 100.0f) * FUEL_TANK_CAPACITY_LITERS;
      snprintf(line1, sizeof(line1), "%3u%% %5.1fL ", (unsigned)percent, remL);
      if (percent <= LOW_FUEL_LEVEL) line1Color = COLOR_RED;
    }
    else
    {
      snprintf(line1, sizeof(line1), "---%%  --.-L");
      line1Color = COLOR_GRAY;
    }
    drawCachedTextLine(156, 112, line1, line1Color,
                       lastCardLine1, sizeof(lastCardLine1), lastCardLine1Color, deckFullRedraw);

    char line2[40];
    if (fuel_level_valid)
    {
      float remL = (constrain(fuelPercentF, 0.0f, 100.0f) / 100.0f) * FUEL_TANK_CAPACITY_LITERS;
      float remKm = constrain((remL / eff_l_100km) * 100.0f, 0.0f, 999.0f);
      snprintf(line2, sizeof(line2), "RANGE:%4.0f km", remKm);
    }
    else
    {
      snprintf(line2, sizeof(line2), "RANGE: --- km");
    }
    drawCachedTextLine(14, 127, line2, COLOR_WHITE,
                       lastCardLine2, sizeof(lastCardLine2), lastCardLine2Color, deckFullRedraw);

    char line3[40];
    snprintf(line3, sizeof(line3), "AVG:%4.1f L/100", eff_l_100km);
    drawCachedTextLine(132, 127, line3, COLOR_CYAN,
                       lastCardLine3, sizeof(lastCardLine3), lastCardLine3Color, deckFullRedraw);

    char line4[40];
    uint8_t c4Color = coolant_level ? COLOR_GREEN : COLOR_RED;
    const char *coolStr = coolant_level ? "COOLANT:OK  " : "COOLANT:LOW!";
    drawCachedTextLine(14, 141, coolStr, c4Color,
                       lastCardLine4, sizeof(lastCardLine4), lastCardLine4Color, deckFullRedraw);

    // Right status on row y=141
    if (deckFullRedraw)
    {
      if (snapLastDiag.cause != CHARGE_DIAG_NONE)
      {
        snprintf(line4, sizeof(line4), "LAST:CHG FLT   ");
        tv.setCursor(132, 141);
        tv.setTextColor(COLOR_YELLOW, COLOR_BLACK);
        tv.print(line4);
      }
      else
      {
        snprintf(line4, sizeof(line4), "LCK:%s STP:%s",
                 setting_auto_lock ? "ON " : "OFF",
                 setting_auto_stop ? "ON " : "OFF");
        tv.setCursor(132, 141);
        tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
        tv.print(line4);
      }
    }
  }
  else
  {
    // Card 1: LAST DRIVE SUMMARY / TRIP & EFFICIENCY
    bool hasSession = (session_distance_km > 0.01 || session_fuel_liters > 0.001);
    const char *cHdr = hasSession ? "LAST DRIVE SUMMARY" : "TRIP & EFFICIENCY ";
    uint8_t cHdrColor = hasSession ? COLOR_GREEN : COLOR_CYAN;
    drawCachedTextLine(14, 97, cHdr, cHdrColor,
                       lastCardHeaderStr, sizeof(lastCardHeaderStr), lastCardHeaderColor, deckFullRedraw);
    if (deckFullRedraw)
    {
      tv.setCursor(224, 97);
      tv.setTextColor(COLOR_GRAY, COLOR_BLACK);
      tv.print("2/2");
    }

    char l1[40], l2[40], l3[40], l4[40];
    uint8_t l2Color = COLOR_CYAN;
    uint8_t l3Color = COLOR_GREEN;

    if (hasSession)
    {
      float sessAvg = (session_distance_km > 0.001)
                          ? (float)((session_fuel_liters / session_distance_km) * 100.0)
                          : 0.0f;
      if (sessAvg > 99.9f) sessAvg = 99.9f;
      snprintf(l1, sizeof(l1), "DRIVE:%6.1fkm  USED:%5.2fL   ", session_distance_km, session_fuel_liters);
      snprintf(l2, sizeof(l2), "DRIVE AVG: %4.1f L/100km       ", sessAvg);
      if (sessAvg > 0.1f && sessAvg < 8.5f) l2Color = COLOR_GREEN;
      else if (sessAvg > 11.5f) l2Color = COLOR_YELLOW;
      else l2Color = COLOR_WHITE;
      snprintf(l3, sizeof(l3), "TRIP:%7.1fkm SAVED:%5.2fL   ", total_distance_km, total_fuel_saved_liters);
      l3Color = COLOR_CYAN;
    }
    else
    {
      snprintf(l1, sizeof(l1), "TRIP:%7.1fkm  USED:%5.1fL   ", total_distance_km, total_fuel_liters);
      snprintf(l2, sizeof(l2), "LAST AVG:  %4.1f L/100km       ", last_known_avg_l_100km);
      l2Color = COLOR_CYAN;
      snprintf(l3, sizeof(l3), "FUEL SAVED:%6.2f L           ", total_fuel_saved_liters);
      l3Color = COLOR_GREEN;
    }
    snprintf(l4, sizeof(l4), "IDLE:%4.2f L/h   CRANKS:%4lu   ",
             measured_idle_l_per_hr, (unsigned long)starter_total_cranks);

    drawCachedTextLine(14, 110, l1, COLOR_WHITE, lastCardLine1, sizeof(lastCardLine1), lastCardLine1Color, deckFullRedraw);
    drawCachedTextLine(14, 122, l2, l2Color, lastCardLine2, sizeof(lastCardLine2), lastCardLine2Color, deckFullRedraw);
    drawCachedTextLine(14, 134, l3, l3Color, lastCardLine3, sizeof(lastCardLine3), lastCardLine3Color, deckFullRedraw);
    drawCachedTextLine(14, 146, l4, COLOR_GRAY, lastCardLine4, sizeof(lastCardLine4), lastCardLine4Color, deckFullRedraw);
  }

  // --- Zone 4: Auto-Sleep Countdown & Critical Cabin Alert Bar (y = 161..179) ---
  unsigned long timeoutMs = extendedSleepActive
                                ? EXTENDED_SLEEP_TIMEOUT_MS
                                : ((currentState == STATE_STANDBY) ? STANDBY_TIMEOUT_MS : ACCESSORY_TIMEOUT_MS);
  unsigned long elapsed = (now >= standbyStartTime) ? (now - standbyStartTime) : 0UL;
  unsigned long remMs = (elapsed < timeoutMs) ? (timeoutMs - elapsed) : 0UL;
  unsigned long remSec = remMs / 1000UL;

  const char *sleepLbl = nullptr;
  uint8_t sleepLblColor = COLOR_WHITE;
  if (!coolant_level)
  {
    sleepLbl = "!! COOLANT LOW !!   ";
    sleepLblColor = lowBlinkState ? COLOR_RED : COLOR_YELLOW;
  }
  else if (adcLive && voltageV < ACC_BATT_LOW_WARN_V)
  {
    sleepLbl = "!! LOW BATTERY !!   ";
    sleepLblColor = lowBlinkState ? COLOR_RED : COLOR_YELLOW;
  }
  else if (extendedSleepActive)
  {
    sleepLbl = "EXT SLEEP (6H) IN   ";
    sleepLblColor = COLOR_CYAN;
  }
  else
  {
    sleepLbl = "AUTO-SLEEP IN       ";
    sleepLblColor = COLOR_WHITE;
  }
  drawCachedTextLine(14, 161, sleepLbl, sleepLblColor,
                     lastSleepLblStr, sizeof(lastSleepLblStr), lastSleepLblColor, force);

  char tBuf[12];
  if (remSec >= 3600UL)
  {
    snprintf(tBuf, sizeof(tBuf), "%2lu:%02lu:%02lu",
             remSec / 3600UL, (remSec % 3600UL) / 60UL, remSec % 60UL);
  }
  else
  {
    snprintf(tBuf, sizeof(tBuf), "   %02lu:%02lu", remSec / 60UL, remSec % 60UL);
  }
  uint8_t tColor = (remSec <= 60UL) ? COLOR_RED : ((remSec <= 300UL) ? COLOR_YELLOW : COLOR_CYAN);
  drawCachedTextLine(194, 161, tBuf, tColor,
                     lastSleepTimeStr, sizeof(lastSleepTimeStr), lastSleepTimeColor, force);

  int16_t sleepBarW = (timeoutMs > 0) ? (int16_t)(((uint64_t)remMs * 226ULL) / (uint64_t)timeoutMs) : 0;
  if (sleepBarW < 0) sleepBarW = 0;
  if (sleepBarW > 226) sleepBarW = 226;
  if (force || sleepBarW != lastSleepBarW || tColor != lastSleepBarColor)
  {
    if (sleepBarW > 0)
    {
      tv.fillRect(15, 173, sleepBarW, 5, tColor);
    }
    if (sleepBarW < 226)
    {
      tv.fillRect(15 + sleepBarW, 173, 226 - sleepBarW, 5, COLOR_BLACK);
    }
    lastSleepBarW = sleepBarW;
    lastSleepBarColor = tColor;
  }

  // --- Zone 5: Contextual Action Footer (y = 189..207) ---
  const char *f1 = nullptr;
  uint8_t f1Color = COLOR_WHITE;
  if (!isPhoneAuthorized())
  {
    f1 = "KEY REQUIRED TO START ENGINE          ";
    f1Color = COLOR_YELLOW;
  }
  else if (stoppedToAcc)
  {
    f1 = "BRAKE+TAP:START        TAP:POWER OFF  ";
    f1Color = COLOR_GREEN;
  }
  else
  {
    f1 = "BRAKE+TAP:START        TAP:IGN (POS2) ";
    f1Color = COLOR_WHITE;
  }
  drawCachedTextLine(14, 189, f1, f1Color,
                     lastFooter1Str, sizeof(lastFooter1Str), lastFooter1Color, force);

  char f2Right[20];
  uint8_t f2Color = COLOR_GRAY;
  if (resetLabel != nullptr)
  {
    snprintf(f2Right, sizeof(f2Right), "%s", resetLabel);
    f2Color = COLOR_RED;
  }
  else
  {
    unsigned long accSec = (now >= accEnterMs) ? ((now - accEnterMs) / 1000UL) : 0UL;
    if (accSec >= 3600UL)
    {
      snprintf(f2Right, sizeof(f2Right), "ACC %lu:%02lu:%02lu",
               accSec / 3600UL, (accSec % 3600UL) / 60UL, accSec % 60UL);
    }
    else
    {
      snprintf(f2Right, sizeof(f2Right), "ACC %02lu:%02lu", accSec / 60UL, accSec % 60UL);
    }
  }
  if (force || strcmp(f2Right, lastFooter2RightStr) != 0 || f2Color != lastFooter2RightColor)
  {
    tv.fillRect(148, 200, 96, 8, COLOR_BLACK);
    int16_t rx = (int16_t)(244 - (int16_t)(strlen(f2Right) * 6));
    if (rx < 148) rx = 148;
    tv.setCursor(rx, 200);
    tv.setTextColor(f2Color, COLOR_BLACK);
    tv.print(f2Right);
    snprintf(lastFooter2RightStr, sizeof(lastFooter2RightStr), "%s", f2Right);
    lastFooter2RightColor = f2Color;
  }

  lastBlinkDrawn = lowBlinkState;
  lastScanDots = scanDots;
}
