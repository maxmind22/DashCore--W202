#include "pushstart.h"
#include "globals.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#define IMMO_BYPASS 0
#endif
#include "menu.h"
#include "security.h"
#include "fuel.h" // For resetFuelTripData
#include "regulator.h"
#include "can_comm.h"
#include <ESP_8_BIT_GFX.h>
#include <Wire.h>
#include <driver/dac.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <soc/i2s_struct.h>

enum ToneState : uint8_t
{
  TONE_IDLE,
  TONE_ON,
  TONE_OFF
};
enum LockRelayState : uint8_t
{
  LOCK_IDLE,
  LOCK_PULSE_ACTIVE
};

static unsigned long lastButtonPressTime = 0;
static unsigned long autoStopStartTime = 0;
static unsigned long standstillStartTime = 0;

static LockRelayState lockRelayState = LOCK_IDLE;
static unsigned long lockRelayStartTime = 0;

static unsigned long wakeSigStartMs = 0;
static unsigned long wakeSigLastMs = 0;
static uint8_t wakeSigAcc = 0;
static bool lastWakePinState = HIGH; // Ignore initial wake state on boot/wake
static unsigned long lastWakeEdgeMs = 0;

static ToneState toneState = TONE_IDLE;
static unsigned long tonePhaseStart = 0;
static int8_t toneBeepsRemaining = 0;
static uint16_t toneOnMs = 0;
static uint16_t toneOffMs = 0;

static void triggerLockPulse(unsigned long now = 0)
{
  if (lockRelayState == LOCK_IDLE && setting_auto_lock)
  {
    pinMode(PIN_RELAY_LOCK, OUTPUT);
    digitalWrite(PIN_RELAY_LOCK, HIGH);
    lockRelayStartTime = (now != 0) ? now : millis();
    lockRelayState = LOCK_PULSE_ACTIVE;
  }
}

static void updateLockRelay(unsigned long now = 0)
{
  if (now == 0)
    now = millis();
  if (lockRelayState == LOCK_PULSE_ACTIVE &&
      (now - lockRelayStartTime >= 200))
  {
    digitalWrite(PIN_RELAY_LOCK, LOW);
    pinMode(PIN_RELAY_LOCK, INPUT); // Float pin to save power
    lockRelayState = LOCK_IDLE;
  }
}

static void queueTone(int8_t beeps, uint16_t onMs, uint16_t offMs, unsigned long now = 0)
{
  toneBeepsRemaining = beeps;
  toneOnMs = onMs;
  toneOffMs = offMs;
  digitalWrite(buzzer_pin, HIGH);
  tonePhaseStart = (now != 0) ? now : millis();
  toneState = TONE_ON;
}

static void updateToneStateMachine(unsigned long now = 0)
{
  if (toneState == TONE_IDLE)
    return;
  unsigned long currentMs = (now != 0) ? now : millis();
  if ((int32_t)(currentMs - tonePhaseStart) < 0)
    currentMs = millis();
  if ((int32_t)(currentMs - tonePhaseStart) < 0)
    return;

  if (toneState == TONE_ON && (currentMs - tonePhaseStart >= toneOnMs))
  {
    digitalWrite(buzzer_pin, LOW);
    toneBeepsRemaining--;
    if (toneBeepsRemaining <= 0)
    {
      toneState = TONE_IDLE;
    }
    else
    {
      tonePhaseStart = currentMs;
      toneState = TONE_OFF;
    }
  }
  else if (toneState == TONE_OFF && (currentMs - tonePhaseStart >= toneOffMs))
  {
    digitalWrite(buzzer_pin, HIGH);
    tonePhaseStart = currentMs;
    toneState = TONE_ON;
  }
}

bool isTonePlaying() { return toneState != TONE_IDLE; }

void playMenuTone(int8_t beeps, uint16_t onMs, uint16_t offMs, unsigned long now)
{
  queueTone(beeps, onMs, offMs, now);
}

void playAuthSuccessTone()
{
  queueTone(1, AUTH_SUCCESS_BEEP_MS, 0); // 1 single confirmation chime
}

static void playAuthWarningTone()
{
  queueTone(2, 100, 100); // 2 quick beeps
}

static void processWakeSignals(unsigned long now = 0)
{
  if (now == 0)
    now = millis();
  bool wakePinState = digitalRead(PIN_WAKE_UNLOCK);

  // Optocoupler output goes HIGH on active input
  if (wakePinState == HIGH && lastWakePinState == LOW)
  {
    if (now - lastWakeEdgeMs >= 150) // 150ms debounce
    {
      lastWakeEdgeMs = now;
      wakeSigLastMs = now;

      if (wakeSigAcc == 0)
      {
        wakeSigStartMs = now;
      }
      wakeSigAcc++;
    }
  }
  lastWakePinState = wakePinState;

  // Evaluate signal window after 1.5 seconds of inactivity
  if (wakeSigAcc > 0 && (now - wakeSigLastMs >= 1500))
  {
    unsigned long sigWindowMs = wakeSigLastMs - wakeSigStartMs;
    if (sigWindowMs <= 10000)
    {
      if (IMMO_BYPASS > 0 && wakeSigAcc == IMMO_BYPASS && !phoneAuthorized && !isMenuActive())
      {
        setPhoneAuthBypass(!phoneAuthBypassed);
        if (phoneAuthBypassed)
        {
          queueTone(1, 800, 0, now); // 1 long beep (800ms) = phone auth bypassed
        }
        else
        {
          queueTone(4, 150, 100, now); // 4 short beeps = bypass disabled
        }
      }
    }

    // Reset signal state
    wakeSigAcc = 0;
    wakeSigStartMs = 0;
    wakeSigLastMs = 0;
  }
}

static bool isEngineRunning(unsigned long now = 0)
{
  if (now == 0)
    now = millis();

  if (currentState == STATE_RUNNING)
    return true;

  if (isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
  {
    if (rpm >= ENGINE_STARTED_RPM)
      return true;
  }

  return false;
}

static bool lastAccRelay = false;
static bool lastIgnRelay = false;
static bool lastStartRelay = false;
static StartDiagState startDiag = {};

void resetStartDiagSession()
{
  startDiag = {};
  startDiag.gateBrake = -1;
  startDiag.gateKey = -1;
  startDiag.gatePrime = -1;
}

const StartDiagState &getStartDiagState()
{
  return startDiag;
}

void getRelayCommandStates(bool &acc, bool &ign, bool &start)
{
  acc = lastAccRelay;
  ign = lastIgnRelay;
  start = lastStartRelay;
}

static void beginStartDiagAttempt(unsigned long now)
{
  startDiag.attemptCount++;
  startDiag.attemptStartMs = now;
  startDiag.crankEndMs = 0;
  startDiag.preCrankStarterSeq = 0;
  startDiag.stage = START_DIAG_IDLE;
  startDiag.outcome = START_DIAG_NONE;
  startDiag.gateBrake = -1;
  startDiag.gateKey = -1;
  startDiag.gatePrime = -1;
  startDiag.starterSent = false;
  startDiag.canFreshDuringCrank = false;
  startDiag.canFreshAtEnd = false;
  startDiag.rawCrankOutcome = CRANK_OUTCOME_NONE;
  startDiag.maxRpmSeen = 0;
  startDiag.finalRpm = 0;
  startDiag.crankDurMs = 0;
  startDiag.hasStarterRes = false;
  startDiag.starterRes = {};
}

static StartDiagOutcome classifyStartDiagCrank()
{
  if (startDiag.rawCrankOutcome == CRANK_OUTCOME_SUCCESS)
  {
    if (!startDiag.canFreshAtEnd && !startDiag.canFreshDuringCrank)
    {
      if (startDiag.hasStarterRes && !startDiag.starterRes.sensor_err && !startDiag.starterRes.engaged)
      {
        return START_DIAG_BLIND_NO_CRANK;
      }
      return START_DIAG_BLIND_CRANK_OK;
    }
    return START_DIAG_STARTED;
  }

  if (!startDiag.hasStarterRes || startDiag.starterRes.sensor_err)
  {
    return START_DIAG_TIMEOUT_ADC_ERR;
  }

  const StarterCrankResult &sr = startDiag.starterRes;
  if (!sr.engaged || sr.peak_starter_a < STARTER_ENGAGE_CURRENT_A)
  {
    return (sr.min_crank_v < 8.5f) ? START_DIAG_BATT_COLLAPSE : START_DIAG_NO_CRANK;
  }

  if (sr.min_crank_v < 9.0f)
  {
    return START_DIAG_WEAK_BATTERY;
  }

  if (sr.peak_starter_a < STARTER_SLIP_MAX_PEAK_A &&
      sr.valid_r_eff &&
      sr.steady_samples >= STARTER_MIN_STEADY_SAMPLES &&
      sr.steady_i_a >= STARTER_STEADY_MIN_CURRENT_A &&
      sr.steady_i_a <= STARTER_SLIP_MAX_STEADY_A &&
      startDiag.maxRpmSeen < ENGINE_SPINDOWN_RPM_THRESHOLD)
  {
    return START_DIAG_STARTER_SLIP;
  }

  if (startDiag.maxRpmSeen == 0)
  {
    return START_DIAG_CRANK_NO_RPM;
  }
  if (startDiag.maxRpmSeen < ENGINE_STARTED_RPM)
  {
    return START_DIAG_CRANK_NO_FIRE;
  }
  return START_DIAG_CRANK_STALLED;
}

static void updateStartDiagPendingResult(unsigned long now)
{
  if (startDiag.stage != START_DIAG_WAIT_RESULT)
  {
    return;
  }
  StarterCrankResult snap;
  portENTER_CRITICAL(&dataMux);
  snap = lastStarterResult;
  portEXIT_CRITICAL(&dataMux);

  if (snap.seq != startDiag.preCrankStarterSeq)
  {
    startDiag.starterRes = snap;
    startDiag.hasStarterRes = true;
    startDiag.outcome = classifyStartDiagCrank();
    startDiag.stage = START_DIAG_DONE;
  }
  else if (now - startDiag.crankEndMs >= 250UL)
  {
    startDiag.hasStarterRes = false;
    startDiag.outcome = classifyStartDiagCrank();
    startDiag.stage = START_DIAG_DONE;
  }
}

static void setRelays(bool acc, bool ign, bool start, uint8_t crankOutcome = CRANK_OUTCOME_NONE)
{
  // HARDWARE SAFETY INTERLOCK:
  // Strictly prevent starter engagement if system state is not actively in STATE_CRANKING
  // (e.g. prevent engagement if already RUNNING, STANDBY, ACC, IGNITION).
  if (start)
  {
    if (currentState != STATE_CRANKING || currentState == STATE_RUNNING)
    {
      start = false;
      // Serial.println("[SAFETY] Starter engagement blocked: Engine running or invalid state!");
    }
  }

  digitalWrite(PIN_RELAY_ACC, acc ? HIGH : LOW);
  digitalWrite(PIN_RELAY_IGN, ign ? HIGH : LOW);
  digitalWrite(PIN_RELAY_START, start ? HIGH : LOW);

  if (start && !lastStartRelay)
  {
    unsigned long relayNow = millis();
    portENTER_CRITICAL(&dataMux);
    starterRelayActive = true;
    starterRelayOnMs = relayNow;
    lastCrankOutcome = CRANK_OUTCOME_NONE;
    portEXIT_CRITICAL(&dataMux);
  }
  else if (!start && lastStartRelay)
  {
    unsigned long relayNow = millis();
    portENTER_CRITICAL(&dataMux);
    starterRelayActive = false;
    starterRelayOffMs = relayNow;
    lastCrankOutcome = crankOutcome;
    portEXIT_CRITICAL(&dataMux);
  }
  lastAccRelay = acc;
  lastIgnRelay = ign;
  lastStartRelay = start;
}

static void stopTVDisplay()
{
  tv.waitForFrame();       // Let any in-flight DMA frame complete first
  I2S0.out_link.start = 0; // Stop DMA linked list (must stop before tx)
  delay(1);
  I2S0.conf.tx_start = 0; // Stop I2S TX
  delay(1);
  dac_output_disable(DAC_CHANNEL_1);
  dac_i2s_disable();
}

static void sleepCANController()
{
  stopCanRxTask();
  canEnd();
} // Stop Core 0 CAN RX task, uninstall TWAI driver, park CTX recessive

static void enterPowerDownSleep()
{
  // --- ORDERED SHUTDOWN: Stop everything safely before deep sleep ---

  // 1. Safely stop Core 0 FreeRTOS tasks FIRST (regulator I2C task + CAN RX task)
  // This prevents SPI flash cache panics and concurrent state updates when writing to Preferences below!
  stopRegulatorTask();
  stopCanRxTask();

  // 2. Save trip stats to NVS Flash memory (safe now that Core 0 task is stopped)
  esp_task_wdt_reset();
  saveTripDataToNVS();
  esp_task_wdt_reset();

  // 3. Turn off field coil PWM and detach LEDC
  ledcWrite(0, 0);
  ledcDetachPin(FIELD_PIN);

  // 4. Stop TV display (I2S DMA) — must stop before deep sleep or DMA crash
  stopTVDisplay();
  delay(10); // Let DMA finish any in-flight transfer
  esp_task_wdt_reset();

  if (isMenuActive())
  {
    closeMenu(millis());
  }

  // 4.1 Ensure BLE scanner is completely shut down and reset session auth
  esp_task_wdt_reset();
  teardownBLESecurity();
  esp_task_wdt_reset();
  phoneAuthorized = false;
  phoneAuthBypassed = false;
  extendedSleepActive = false;

  // 5. Stop the ESP32 TWAI CAN controller and put SN65HVD230 into Standby BEFORE relay/rail shutdown
  sleepCANController();

  // Pre-load HIGH before enabling OUTPUT so RS transitions High-Z -> 3.3V with zero LOW glitch
  // (~370µA IC standby + ~330µA via module's 10k pull-down = ~700µA total)
  gpio_set_level((gpio_num_t)PIN_CAN_RS, 1);
  pinMode(PIN_CAN_RS, OUTPUT);
  gpio_hold_en((gpio_num_t)PIN_CAN_RS);

  // Transceiver stays on permanent 3.3V: hold CTX (D) solidly recessive (3.3V -> 0µA leakage,
  // immune to harness EMI in sleep, and stays recessive throughout wakeup bootloader)
  gpio_set_level((gpio_num_t)PIN_CAN_TX, 1);
  pinMode(PIN_CAN_TX, OUTPUT);
  gpio_hold_en((gpio_num_t)PIN_CAN_TX);

  // 6. Close communication buses
  Wire.end();
  esp_task_wdt_reset();

  // 6.1 Put communication pins into high-impedance (floating) mode
  // This prevents leakage through I2C pull-ups to the unpowered switched 3.3V rail
  pinMode(21, INPUT); // SDA
  pinMode(22, INPUT); // SCL
  pinMode(PIN_CAN_RX, INPUT); // CAN RX (SN65HVD230 R push-pull output idles at 3.3V in standby)

  // 7. Turn off and de-energize all relays and peripherals
  setRelays(false, false, false);
  digitalWrite(PIN_5V_GATE, LOW); // Disable 5V Relay
  digitalWrite(field_relay_pin, LOW);
  digitalWrite(buzzer_pin, LOW);

  // Hold relay pins LOW during deep sleep to prevent ghost-engagement
  // from noise/moisture on floating pins in the automotive environment
  gpio_hold_en((gpio_num_t)PIN_RELAY_ACC);
  gpio_hold_en((gpio_num_t)PIN_RELAY_IGN);
  gpio_hold_en((gpio_num_t)PIN_RELAY_START);
  gpio_hold_en((gpio_num_t)PIN_5V_GATE);
  gpio_hold_en((gpio_num_t)field_relay_pin);
  gpio_hold_en((gpio_num_t)buzzer_pin);

  // Allow relay switching and vehicle state to settle completely (prevent transient unlock)
  esp_task_wdt_reset();
  delay(200);

  // 7.1 Activate vehicle locking relay briefly to ensure it remains locked
  // after sleep (if auto-lock is enabled), and always drive pin LOW before holding.
  pinMode(PIN_RELAY_LOCK, OUTPUT);
  digitalWrite(PIN_RELAY_LOCK, LOW);
  if (setting_auto_lock)
  {
    digitalWrite(PIN_RELAY_LOCK, HIGH); // Ground the lock wire via relay
    delay(200);                         // Ground pulse duration of 200ms
    digitalWrite(PIN_RELAY_LOCK, LOW);
  }
  esp_task_wdt_reset();
  gpio_hold_en((gpio_num_t)PIN_RELAY_LOCK);

  // 8. Turn off the switched 3.3V rail (must happen after locking relay is pulsed)
  digitalWrite(PIN_3V3_DIGITAL_GATE, LOW); // Cut power to ADS1115 & IR2110 VDD rail
  gpio_hold_en((gpio_num_t)PIN_3V3_DIGITAL_GATE);

  // Enable global deep-sleep pad hold for all held non-RTC digital GPIOs
  gpio_deep_sleep_hold_en();

  // 10. Disarm WDT before deep sleep
  esp_task_wdt_delete(NULL);
  esp_task_wdt_deinit();

  // 11. Configure RTC wakeup: Wake on HIGH because unlock pulses to 0V (opto output goes HIGH)
  esp_sleep_enable_ext1_wakeup(1ULL << PIN_WAKE_UNLOCK,
                               ESP_EXT1_WAKEUP_ANY_HIGH);

  // 12. Enter deep sleep — CPU halts here, wakes up via reset
  currentState = STATE_SLEEP;
  rtc_run_marker = 0;
  rtc_run_marker_inv = 0;
  esp_deep_sleep_start();
}

void setupPushStartPins(bool keepRunningRelays)
{
  pinMode(PIN_RELAY_ACC, OUTPUT);
  pinMode(PIN_RELAY_IGN, OUTPUT);
  pinMode(PIN_RELAY_START, OUTPUT);
  setRelays(keepRunningRelays, keepRunningRelays, false);

  pinMode(PIN_RELAY_LOCK, OUTPUT);
  digitalWrite(PIN_RELAY_LOCK, LOW);

  pinMode(PIN_BTN_START, INPUT);
  pinMode(PIN_INPUT_BRAKE, INPUT);
  pinMode(PIN_WAKE_UNLOCK, INPUT);

  // Initialize HIGH to ignore the wake state that booted the MCU
  lastWakePinState = HIGH;
}

void processPushStart(unsigned long now)
{
  if (now == 0)
    now = millis();
  updateStartDiagPendingResult(now);
  processBLEEvents();
  updateLockRelay(now);
  updateToneStateMachine(now);

  static enum { CRANK_PRIME,
                CRANK_SOLENOID } crankStage = CRANK_PRIME;
  static unsigned long crankStageTime = 0;
  static unsigned long lastEngineStopTime = 0;
  // Set by the long-press emergency stop. While latched, auto-sync must NOT re-enable IGN:
  // at speed the wheels keep the engine turning (> ENGINE_STARTED_RPM) after ignition is cut.
  // Cleared when the vehicle is confirmed stationary (live CAN) or the button is pressed again.
  static bool emergencyStopLatched = false;

  // Auto-synchronize to STATE_RUNNING if engine is detected running while in standby/acc/ign
  // (e.g. after MCU reset while driving, or manual push/roll start)
  if (currentState != STATE_RUNNING && currentState != STATE_CRANKING && currentState != STATE_AUTO_STOP && !emergencyStopLatched)
  {
    if (isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS) &&
        rpm >= ENGINE_STARTED_RPM)
    {
      // Only auto-sync if not in the middle of an intentional shutdown
      if (lastEngineStopTime == 0 || now - lastEngineStopTime >= ENGINE_SPINDOWN_SAFETY_MS)
      {
        currentState = STATE_RUNNING;
        setRelays(true, true, false); // Keep ACC & IGN ON, START OFF
        lastEngineStartTime = now;
        standstillStartTime = 0;
        isEcoRestart = false;
        ecoInjCutActive = false;
      }
    }
  }

  // Monitor wake input while engine is not running.
  if (currentState != STATE_RUNNING)
  {
    processWakeSignals(now);
  }

  // Edge detection for push button (Active Low, Pull-Up)
  static bool lastBtnState = HIGH;
  bool currentBtnState = digitalRead(PIN_BTN_START);
  bool btnEdgeDown = (currentBtnState == LOW && lastBtnState == HIGH);
  bool btnEdgeUp = (currentBtnState == HIGH && lastBtnState == LOW);
  lastBtnState = currentBtnState;

  bool brakeHeld = (digitalRead(PIN_INPUT_BRAKE) == LOW);
  int currentRpm = rpm;

  static unsigned long buttonDownTime = 0;
  static bool buttonLongPressHandled = false;
  static bool buttonPressedInMenu = false;
  static bool standbyBrakeCheckPending = false;
  static unsigned long standbyBrakeCheckTime = 0;
  static bool accBrakeCheckPending = false;
  static unsigned long accBrakeCheckTime = 0;
  bool btnShortPressed = false;
  bool menuOpen = isMenuActive();
  bool startDiagMode = isStartDiagActive();
  bool chargeDiagMode = isChargeDiagActive();
  bool sensorDiagMode = isSensorDiagActive();
  bool diagAllowStart = (startDiagMode || chargeDiagMode || sensorDiagMode);
  bool diagBusy = (startDiagMode &&
                   (currentState == STATE_CRANKING ||
                    startDiag.stage == START_DIAG_BRAKE_CHECK ||
                    startDiag.stage == START_DIAG_PRIMING ||
                    startDiag.stage == START_DIAG_WAIT_SPINDOWN ||
                    startDiag.stage == START_DIAG_CRANKING ||
                    startDiag.stage == START_DIAG_WAIT_RESULT)) ||
                  ((chargeDiagMode || sensorDiagMode) &&
                   (currentState == STATE_CRANKING ||
                    standbyBrakeCheckPending ||
                    accBrakeCheckPending));

  if (currentBtnState == LOW)
  {
    if (buttonDownTime == 0)
    {
      buttonDownTime = now;
      buttonLongPressHandled = false;
      buttonPressedInMenu = menuOpen;
    }
    else if (!buttonLongPressHandled)
    {
      if (menuOpen)
      {
        if (!diagBusy && (now - buttonDownTime >= MENU_CANCEL_HOLD_MS))
        {
          buttonLongPressHandled = true;
          lastButtonPressTime = now;
          onMenuLongPress(now);
        }
      }
      else if (currentState == STATE_RUNNING)
      {
        if (now - buttonDownTime >= BUTTON_LONGPRESS_ESTOP_MS)
        {
          // Emergency Engine Stop: Long press (3s) forces engine shutdown regardless of speed
          buttonLongPressHandled = true;
          lastButtonPressTime = now;
          lastEngineStopTime = now;
          standstillStartTime = 0;
          isEcoRestart = false;
          ecoInjCutActive = false;
          setRelays(true, false, false); // Keep ACC ON, cut IGN and START
          currentState = STATE_ACC;
          stoppedToAcc = true;
          standbyStartTime = now;
          emergencyStopLatched = true;   // Prevent auto-sync from re-enabling IGN while rolling
          queueTone(3, 100, 100, now); // 3 rapid beeps confirm emergency shutdown
        }
      }
      else if (currentState != STATE_CRANKING && currentState != STATE_AUTO_STOP && spd == 0)
      {
        if (now - buttonDownTime >= MENU_OPEN_HOLD_MS)
        {
          buttonLongPressHandled = true;
          lastButtonPressTime = now; // avoid immediate short-press transition on release
          if (isPhoneAuthorized())
          {
            openMenu(now);
          }
          else
          {
            if (!isBLEScanning())
            {
              triggerBLERescan();
            }
            playAuthWarningTone();
          }
        }
      }
    }
  }
  else
  {
    if (btnEdgeUp)
    {
      // Fired on release: only accept as a tap if held for at least 50ms (debounce)
      // and not already handled by long-press
      if (!buttonLongPressHandled && buttonDownTime != 0 && (now - buttonDownTime >= 50))
      {
        if (isMenuActive() && (!diagAllowStart || currentState == STATE_RUNNING))
        {
          if (now - lastButtonPressTime >= MENU_BTN_COOLDOWN_MS)
          {
            lastButtonPressTime = now;
            onMenuShortPress(now);
          }
        }
        else if (!buttonPressedInMenu || diagAllowStart)
        {
          if (!(startDiagMode && startDiag.stage == START_DIAG_WAIT_RESULT))
          {
            btnShortPressed = true;
          }
        }
      }
    }
    buttonDownTime = 0;
    buttonLongPressHandled = false;
    buttonPressedInMenu = false;
  }

  static bool brakeHeldOnPress = false;
  if (btnEdgeDown)
  {
    brakeHeldOnPress = (digitalRead(PIN_INPUT_BRAKE) == LOW);
    standbyStartTime = now;
  }
  else if (currentBtnState == LOW && digitalRead(PIN_INPUT_BRAKE) == LOW)
  {
    brakeHeldOnPress = true;
  }

  // Release the emergency-stop latch once the driver presses the button again (explicit intent)
  // or the vehicle is confirmed stationary with the engine stopped over a live CAN link.
  if (emergencyStopLatched)
  {
    bool canAlive = isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS);
    if (btnEdgeDown || (canAlive && spd == 0 && rpm < ENGINE_STARTED_RPM))
    {
      emergencyStopLatched = false;
    }
  }


  // Boot-lock: Lock 2 minute after booting when in ACC or IGN state
  static bool bootLockDone = false;
  if (currentState == STATE_RUNNING)
  {
    bootLockDone = true;
  }
  else if (!bootLockDone &&
           (currentState == STATE_ACC || currentState == STATE_IGNITION))
  {
    if (now >= 120000) // 2 minutes after booting
    {
      triggerLockPulse(now);
      bootLockDone = true;
    }
  }

  // Drive-lock: Lock after 10 sec every time the vehicle is started & moving
  static bool driveLockTriggered = false;
  static bool driveLockDone = false;
  static unsigned long driveLockTime = 0;

  if (currentState == STATE_RUNNING)
  {
    if (spd > 0 && !driveLockTriggered)
    {
      driveLockTriggered = true;
      driveLockTime = now;
    }

    if (driveLockTriggered && !driveLockDone &&
        (now - driveLockTime >= 10000))
    {
      triggerLockPulse(now);
      driveLockDone = true;
    }
  }
  else
  {
    // Reset drive-lock flags when not in running state
    driveLockTriggered = false;
    driveLockDone = false;
  }

  // Handle sleep timeouts when system is in Standby (OFF) or ACC/Ignition
  if (!isMenuActive())
  {
    if (currentState == STATE_STANDBY)
    {
      unsigned long activeTimeout = extendedSleepActive ? EXTENDED_SLEEP_TIMEOUT_MS : STANDBY_TIMEOUT_MS;
      if (now - standbyStartTime > activeTimeout)
      {
        enterPowerDownSleep();
        return;
      }
    }
    else if (currentState == STATE_ACC || currentState == STATE_IGNITION)
    {
      unsigned long activeTimeout = extendedSleepActive ? EXTENDED_SLEEP_TIMEOUT_MS : ACCESSORY_TIMEOUT_MS;
      if (now - standbyStartTime > activeTimeout)
      {
        enterPowerDownSleep();
        return;
      }
    }
  }

  // Handle state transitions
  static unsigned long zeroRpmStartTime = 0;

  if (currentState != STATE_STANDBY)
  {
    standbyBrakeCheckPending = false;
  }
  if (currentState != STATE_ACC)
  {
    accBrakeCheckPending = false;
  }
  if (currentState != STATE_RUNNING)
  {
    zeroRpmStartTime = 0;
  }

  switch (currentState)
  {
  case STATE_SLEEP:
  case STATE_STANDBY:
  {
    // Relays: ACC OFF, IGN OFF, START OFF
    if (isMenuActive() && !diagAllowStart)
    {
      standbyBrakeCheckPending = false;
      setRelays(false, false, false);
    }
    else if (standbyBrakeCheckPending)
    {
      setRelays(true, true, false); // Turn on ACC & IGN to power brake circuit
      if (digitalRead(PIN_INPUT_BRAKE) == LOW)
      {
        standbyBrakeCheckPending = false;
        if (startDiagMode)
        {
          startDiag.gateBrake = 1;
        }
        if (isEngineRunning(now))
        {
          if (startDiagMode)
          {
            startDiag.outcome = START_DIAG_ALREADY_RUNNING;
            startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
            startDiag.stage = START_DIAG_DONE;
          }
          currentState = STATE_RUNNING;
          setRelays(true, true, false);
          break;
        }
        if (isPhoneAuthorized())
        {
          if (startDiagMode)
          {
            startDiag.gateKey = 1;
            startDiag.stage = START_DIAG_PRIMING;
          }
          currentState = STATE_CRANKING;
        }
        else
        {
          if (!isBLEScanning())
          {
            triggerBLERescan();
          }
          if (startDiagMode)
          {
            startDiag.gateKey = 0;
            startDiag.outcome = START_DIAG_NO_KEY;
            startDiag.stage = START_DIAG_DONE;
          }
          // Serial.println("[SECURITY] Engine start blocked! PLZ AUTHENTICATE");
          playAuthWarningTone();
          currentState = STATE_STANDBY;
        }
      }
      else if (now - standbyBrakeCheckTime >= BRAKE_CHECK_SETTLE_MS)
      {
        standbyBrakeCheckPending = false;
        if (startDiagMode)
        {
          startDiag.gateBrake = 0;
          startDiag.outcome = START_DIAG_NO_BRAKE;
          startDiag.stage = START_DIAG_DONE;
          setRelays(false, false, false);
          playMenuTone(2, 80, 80, now);
        }
        else if (chargeDiagMode)
        {
          setRelays(false, false, false);
          notifyChargeDiagNoBrake(now);
          playMenuTone(2, 80, 80, now);
        }
        else
        {
          currentState = STATE_ACC; // 1st press (without brake) goes to ACC (POS1)
          standbyStartTime = now;   // Reset 2-min timeout
          stoppedToAcc = false;     // Reset flag as we didn't stop from a running engine to ACC
        }
      }
    }
    else
    {
      setRelays(false, false, false);

      if (btnShortPressed && (now - lastButtonPressTime >= BUTTON_COOLDOWN_MS))
      {
        lastButtonPressTime = now;
        if (!isPhoneAuthorized() && !isBLEScanning())
        {
          triggerBLERescan();
        }
        if (startDiagMode)
        {
          beginStartDiagAttempt(now);
          startDiag.stage = START_DIAG_BRAKE_CHECK;
        }
        // Temporarily turn on ACC & IGN to power the brake switch circuit
        setRelays(true, true, false);
        standbyBrakeCheckPending = true;
        standbyBrakeCheckTime = now;
      }
    }
    break;
  }


  case STATE_ACC:
  {
    // Serial.println("ACC");
    // Relays: ACC ON, IGN OFF, START OFF (POS1)
    // Non-blocking brake check: after button press, IGN turns on
    // to let relay/optocoupler settle, then brake is read continuously during BRAKE_CHECK_SETTLE_MS window
    if (isMenuActive() && !diagAllowStart)
    {
      accBrakeCheckPending = false;
      setRelays(true, false, false);
    }
    else if (accBrakeCheckPending)
    {
      setRelays(true, true, false); // Keep IGN on during settle wait
      if (digitalRead(PIN_INPUT_BRAKE) == LOW)
      {
        accBrakeCheckPending = false;
        if (startDiagMode)
        {
          startDiag.gateBrake = 1;
        }
        if (isEngineRunning(now))
        {
          if (startDiagMode)
          {
            startDiag.outcome = START_DIAG_ALREADY_RUNNING;
            startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
            startDiag.stage = START_DIAG_DONE;
          }
          currentState = STATE_RUNNING;
          setRelays(true, true, false);
          stoppedToAcc = false;
          break;
        }
        if (isPhoneAuthorized())
        {
          if (startDiagMode)
          {
            startDiag.gateKey = 1;
            startDiag.stage = START_DIAG_PRIMING;
          }
          currentState = STATE_CRANKING;
          stoppedToAcc = false;
        }
        else
        {
          if (!isBLEScanning())
          {
            triggerBLERescan();
          }
          if (startDiagMode)
          {
            startDiag.gateKey = 0;
            startDiag.outcome = START_DIAG_NO_KEY;
            startDiag.stage = START_DIAG_DONE;
          }
          Serial.println("[SECURITY] Engine start blocked! PLZ AUTHENTICATE");
          playAuthWarningTone();
          currentState = STATE_ACC;
        }
      }
      else if (now - accBrakeCheckTime >= BRAKE_CHECK_SETTLE_MS)
      {
        accBrakeCheckPending = false;
        if (startDiagMode)
        {
          startDiag.gateBrake = 0;
          startDiag.outcome = START_DIAG_NO_BRAKE;
          startDiag.stage = START_DIAG_DONE;
          setRelays(true, false, false);
          playMenuTone(2, 80, 80, now);
        }
        else if (chargeDiagMode)
        {
          setRelays(true, false, false);
          notifyChargeDiagNoBrake(now);
          playMenuTone(2, 80, 80, now);
        }
        else
        {
          if (stoppedToAcc)
          {
            // Serial.println("[DEBUG] Failed to start from ACC: Brake not detected within window. Going to STANDBY.");
            currentState = STATE_STANDBY; // Go to OFF (standby)
            stoppedToAcc = false;
          }
          else
          {
            currentState = STATE_IGNITION; // 2nd press (without brake) goes to POS2 (IGNITION)
          }
          standbyStartTime = now; // Reset 2-min timeout
        }
      }
    }
    else
    {
      setRelays(true, false, false);

      if (btnShortPressed && (now - lastButtonPressTime >= BUTTON_COOLDOWN_MS))
      {
        lastButtonPressTime = now;
        if (!isPhoneAuthorized() && !isBLEScanning())
        {
          triggerBLERescan();
        }
        if (startDiagMode)
        {
          beginStartDiagAttempt(now);
          startDiag.stage = START_DIAG_BRAKE_CHECK;
        }
        // Temporarily turn on IGN to power the brake switch circuit
        setRelays(true, true, false);
        accBrakeCheckPending = true;
        accBrakeCheckTime = now;
      }
    }
    break;
  }

  case STATE_IGNITION:
    // Relays: ACC ON, IGN ON, START OFF (POS2)
    setRelays(true, true, false);

    if (btnShortPressed && (now - lastButtonPressTime >= BUTTON_COOLDOWN_MS))
    {
      lastButtonPressTime = now;
      if (!isPhoneAuthorized() && !isBLEScanning())
      {
        triggerBLERescan();
      }
      if (startDiagMode)
      {
        beginStartDiagAttempt(now);
      }

      if (brakeHeld)
      {
        if (startDiagMode)
        {
          startDiag.gateBrake = 1;
        }
        if (isEngineRunning(now))
        {
          if (startDiagMode)
          {
            startDiag.outcome = START_DIAG_ALREADY_RUNNING;
            startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
            startDiag.stage = START_DIAG_DONE;
          }
          currentState = STATE_RUNNING;
          setRelays(true, true, false);
          break;
        }
        if (isPhoneAuthorized())
        {
          if (startDiagMode)
          {
            startDiag.gateKey = 1;
            startDiag.stage = START_DIAG_PRIMING;
          }
          currentState = STATE_CRANKING;
        }
        else
        {
          if (startDiagMode)
          {
            startDiag.gateKey = 0;
            startDiag.outcome = START_DIAG_NO_KEY;
            startDiag.stage = START_DIAG_DONE;
          }
          playAuthWarningTone();
        }
      }
      else
      {
        if (startDiagMode)
        {
          startDiag.gateBrake = 0;
          startDiag.outcome = START_DIAG_NO_BRAKE;
          startDiag.stage = START_DIAG_DONE;
          playMenuTone(2, 80, 80, now);
        }
        else if (chargeDiagMode)
        {
          notifyChargeDiagNoBrake(now);
          playMenuTone(2, 80, 80, now);
        }
        else
        {
          currentState = STATE_STANDBY; // 3rd press (without brake) goes to OFF (STANDBY)
          standbyStartTime = now;       // Reset 2-min timeout
        }
      }
    }
    break;

  case STATE_CRANKING:
    if (!isPhoneAuthorized())
    {
      // Serial.println("[DEBUG] Cranking aborted: Engine start not authorized");
      if (startDiagMode)
      {
        startDiag.gateKey = 0;
        startDiag.outcome = START_DIAG_AUTH_LOST;
        startDiag.stage = START_DIAG_DONE;
      }
      setRelays(true, false, false, CRANK_OUTCOME_ABORT); // Abort cranking immediately
      currentState = STATE_ACC;
      standbyStartTime = now;
      stoppedToAcc = false;
      playAuthWarningTone();
      crankStage = CRANK_PRIME;
      crankStageTime = 0;
      isEcoRestart = false;
      ecoInjCutActive = false;
      break;
    }

    // Non-blocking stage machine for cranking sequence

    if (crankStage == CRANK_PRIME)
    {
      // Step 1: Go to POS2 (ACC & IGN ON) for fuel pump/ECU prime
      setRelays(true, true, false);
      if (crankStageTime == 0)
      {
        crankStageTime = now;
      }
      if (startDiagMode && startDiag.stage != START_DIAG_WAIT_SPINDOWN)
      {
        startDiag.stage = START_DIAG_PRIMING;
      }

      // Safety check: If engine is already running (starter is OFF, so no starter electrical noise),
      // transition immediately to STATE_RUNNING without ever engaging the starter!
      if (isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS) && currentRpm >= ENGINE_STARTED_RPM)
      {
        if (startDiagMode)
        {
          startDiag.outcome = START_DIAG_ALREADY_RUNNING;
          startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
          startDiag.stage = START_DIAG_DONE;
        }
        currentState = STATE_RUNNING;
        lastEngineStartTime = now;
        standstillStartTime = 0;
        isEcoRestart = false;
        ecoInjCutActive = false;
        crankStage = CRANK_PRIME;
        crankStageTime = 0;
        break;
      }

      unsigned long requiredPrime = isEcoRestart ? ECO_CRANK_PRIME_MS : COLD_CRANK_PRIME_MS;
      if (now - crankStageTime >= requiredPrime)
      {
        // Starter protection: If engine is still rotating/spinning down (> 50 RPM),
        // hold in prime stage until stationary before engaging starter pinion, or abort if spin persists >= MAX_CRANK_TIME_MS
        if (isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS) && currentRpm > ENGINE_SPINDOWN_RPM_THRESHOLD)
        {
          if (now - crankStageTime < MAX_CRANK_TIME_MS)
          {
            if (startDiagMode)
            {
              startDiag.stage = START_DIAG_WAIT_SPINDOWN;
              startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
            }
            break; // Hold in CRANK_PRIME with starter OFF
          }
          if (startDiagMode)
          {
            startDiag.gatePrime = 0;
            startDiag.outcome = START_DIAG_SPINDOWN_BLOCKED;
            startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
            startDiag.stage = START_DIAG_DONE;
          }
          setRelays(true, false, false, CRANK_OUTCOME_ABORT);
          currentState = STATE_ACC;
          standbyStartTime = now;
          stoppedToAcc = false;
          isEcoRestart = false;
          ecoInjCutActive = false;
          crankStage = CRANK_PRIME;
          crankStageTime = 0;
          break;
        }
        if (startDiagMode)
        {
          portENTER_CRITICAL(&dataMux);
          startDiag.preCrankStarterSeq = lastStarterResult.seq;
          portEXIT_CRITICAL(&dataMux);
          startDiag.gatePrime = 1;
          startDiag.starterSent = true;
          startDiag.maxRpmSeen = 0;
          startDiag.canFreshDuringCrank = false;
          startDiag.stage = START_DIAG_CRANKING;
        }
        crankStage = CRANK_SOLENOID;
        crankStageTime = now; // Reset timer for max crank limit
      }
    }
    else if (crankStage == CRANK_SOLENOID)
    {
      // Step 2: Engage starter solenoid (ACC ON, IGN ON, START ON)
      setRelays(true, true, true);

      bool canFresh = isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS);
      if (startDiagMode && canFresh)
      {
        startDiag.canFreshDuringCrank = true;
        uint16_t rpmU16 = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
        if (rpmU16 > startDiag.maxRpmSeen)
        {
          startDiag.maxRpmSeen = rpmU16;
        }
      }

      // Evaluate start success:
      // - If Front MCU is live during starting, check RPM threshold strictly after MIN_CRANK_TIME_MS (600ms)
      //   to mitigate the noisy RPM signal during starter engagement that causes premature cutoff/starting failure.
      // - Else if Front MCU is offline, use 1.2s cranking time to transition into STATE_RUNNING
      bool startDetected = false;
      if (canFresh)
      {
        startDetected = (now - crankStageTime >= MIN_CRANK_TIME_MS) && (currentRpm > ENGINE_STARTED_RPM);
      }
      else
      {
        startDetected = (now - crankStageTime >= OFFLINE_CRANK_TIME_MS);
      }

      if (startDetected)
      {
        if (startDiagMode)
        {
          startDiag.rawCrankOutcome = CRANK_OUTCOME_SUCCESS;
          startDiag.canFreshAtEnd = canFresh;
          startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
          unsigned long dur = now - crankStageTime;
          startDiag.crankDurMs = (dur <= 65535UL) ? (uint16_t)dur : 65535U;
          startDiag.crankEndMs = now;
          startDiag.stage = START_DIAG_WAIT_RESULT;
        }
        // Engine started successfully
        currentState = STATE_RUNNING;
        setRelays(true, true, false, CRANK_OUTCOME_SUCCESS); // Disengage starter, keep ACC/IGN on
        lastEngineStartTime = now;    // Record start time for cooldown tracking
        standstillStartTime = 0;
        isEcoRestart = false;
        ecoInjCutActive = false;
        crankStage = CRANK_PRIME;     // Reset stages
        crankStageTime = 0;
      }
      else if (now - crankStageTime > MAX_CRANK_TIME_MS)
      {
        if (startDiagMode)
        {
          startDiag.rawCrankOutcome = CRANK_OUTCOME_TIMEOUT;
          startDiag.canFreshAtEnd = canFresh;
          startDiag.finalRpm = (currentRpm > 0) ? (uint16_t)currentRpm : 0;
          unsigned long dur = now - crankStageTime;
          startDiag.crankDurMs = (dur <= 65535UL) ? (uint16_t)dur : 65535U;
          startDiag.crankEndMs = now;
          startDiag.stage = START_DIAG_WAIT_RESULT;
          playMenuTone(2, 100, 80, now);
        }
        // Cranking failed or timed out (5s safety cutoff)
        Serial.println("[DEBUG] Cranking aborted: Timed out (exceeded MAX_CRANK_TIME_MS)");
        setRelays(true, false, false, CRANK_OUTCOME_TIMEOUT); // Disengage starter to ACC for another try (w202 prevent double starting)
        currentState = STATE_ACC;
        standbyStartTime = now; // Reset 2-min timeout
        isEcoRestart = false;
        ecoInjCutActive = false;
        crankStage = CRANK_PRIME;
        crankStageTime = 0;
        stoppedToAcc = false; // Reset flag on crank timeout
      }
    }
    break;

  case STATE_RUNNING:
    // Relays: ACC ON, IGN ON, START OFF (Engine running)
    setRelays(true, true, false);

    // Auto Start-Stop evaluation with wear-protection gates (controlled by menu setting_auto_stop)
    if (setting_auto_stop)
    {
      // Track continuous standstill duration (spd == 0 with brake held)
      if (spd == 0 && brakeHeld)
      {
        if (standstillStartTime == 0)
        {
          standstillStartTime = now;
        }
      }
      else
      {
        standstillStartTime = 0;
      }

      bool autoStopPermitted = isPhoneAuthorized() &&
                               (lastEngineStartTime != 0) &&
                               (now - lastEngineStartTime >= AUTO_STOP_COOLDOWN_MS) &&
                               (temp_out >= AUTO_STOP_MIN_TEMP_C) &&
                               (temp_out <= AUTO_STOP_MAX_TEMP_C) &&
                               (voltage_filtered >= AUTO_STOP_MIN_VOLTAGE) &&
                               (ac_switch_state == 0) &&
                               isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS) &&
                               isCanPacketFresh(now, lastEnvPacketTime, FRONT_MCU_TIMEOUT_MS);

      if (autoStopPermitted && standstillStartTime != 0 &&
          (now - standstillStartTime >= AUTO_STOP_STANDSTILL_DELAY_MS))
      {
        currentState = STATE_AUTO_STOP;
        autoStopStartTime = now;
        ecoInjCutActive = true; // Signal Front MCU over CAN 0x03 to cut injectors
        sendCanHealthFrame(now); // Immediately command Front MCU to cut injectors without waiting for 200ms periodic timer
        standstillStartTime = 0;
        break;
      }
    }
    else
    {
      standstillStartTime = 0;
    }

    // Handle Engine Stall Safety with confirmation debounce
    // Only treat rpm==0 as stall if CAN packets are currently actively being received from Front MCU
    // and 0 RPM persists for at least ENGINE_STALL_DEBOUNCE_MS (prevents ignition cut on transient glitches/stumbles)
    if (currentRpm == 0 && isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
    {
      if (zeroRpmStartTime == 0)
      {
        zeroRpmStartTime = now;
      }
      else if (now - zeroRpmStartTime >= ENGINE_STALL_DEBOUNCE_MS)
      {
        lastEngineStopTime = now;
        setRelays(true, false, false);
        currentState = STATE_ACC;
        standbyStartTime = now;
        stoppedToAcc = false;
        standstillStartTime = 0;
        isEcoRestart = false;
        ecoInjCutActive = false;
        zeroRpmStartTime = 0;
        break;
      }
    }
    else
    {
      zeroRpmStartTime = 0;
    }

    // Handle Engine Stop Button Press (Only if vehicle is confirmed stationary)
    // spd is forced to 0 when CAN times out, so a live link is required to trust it.
    // Without CAN, use the 3 s long-press emergency stop instead.
    if (btnShortPressed && (now - lastButtonPressTime >= BUTTON_COOLDOWN_MS))
    {
      bool canAlive = isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS);
      bool isBrakeHeld = (digitalRead(PIN_INPUT_BRAKE) == LOW) || brakeHeldOnPress;
      if ((spd == 0 && canAlive) || (!canAlive && isBrakeHeld))
      { // Safety check: speed must be zero or stationary with brake held
        lastButtonPressTime = now;
        lastEngineStopTime = now;
        standstillStartTime = 0;
        isEcoRestart = false;
        ecoInjCutActive = false;
        if (isBrakeHeld)
        {
          setRelays(true, false, false); // Keep ACC ON, kill IGN and START
          currentState = STATE_ACC;      // Go to ACC position
          stoppedToAcc = true;           // Mark that we just stopped the engine to ACC
        }
        else
        {
          setRelays(false, false, false); // Kill ACC, IGN, and START
          currentState = STATE_STANDBY;   // Go to Standby (OFF)
          stoppedToAcc = false;           // Reset flag on stop to standby
        }
        standbyStartTime = now; // Start sleep timeout timer
      }
    }
    break;

  case STATE_AUTO_STOP:
  {
    // Relays: ACC ON, IGN ON, START OFF (ECU awake, fuel cut via Front MCU CAN)
    setRelays(true, true, false);

    // Keep eco injector cut active over CAN
    ecoInjCutActive = true;

    // Check manual button press: Driver shuts down car completely
    if (btnShortPressed && (now - lastButtonPressTime >= BUTTON_COOLDOWN_MS))
    {
      lastButtonPressTime = now;
      lastEngineStopTime = now;
      ecoInjCutActive = false;
      isEcoRestart = false;
      sendCanHealthFrame(now);
      bool isBrakeHeld = (digitalRead(PIN_INPUT_BRAKE) == LOW) || brakeHeldOnPress;
      if (isBrakeHeld)
      {
        setRelays(true, false, false); // Keep ACC ON, kill IGN and START
        currentState = STATE_ACC;      // Go to ACC position
        stoppedToAcc = true;           // Mark that we just stopped the engine to ACC
      }
      else
      {
        setRelays(false, false, false); // Turn off all relays
        currentState = STATE_STANDBY;   // Go to Standby (OFF)
        stoppedToAcc = false;
      }
      standbyStartTime = now;
      break;
    }

    // Restart triggers:
    // 1. Primary restart trigger: Driver releases foot from brake
    bool brakeReleased = (digitalRead(PIN_INPUT_BRAKE) == HIGH);

    // 2. Safety restart triggers:
    // - Battery drops below restart threshold (11.6V)
    // - Engine coolant temp creeping high (> 98°C)
    // - Front MCU communication loss
    // - A/C requested / enabled (A/C compressor requires engine running)
    // - Stop duration timeout (if configured > 0)
    bool batteryLow = (voltage_filtered < AUTO_STOP_RESTART_VOLTAGE);
    bool tempCreep = (temp_out > AUTO_STOP_MAX_TEMP_C);
    bool canLoss = !isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_TIMEOUT_MS) ||
                   !isCanPacketFresh(now, lastEnvPacketTime, FRONT_MCU_TIMEOUT_MS);
    bool acRequested = (ac_switch_state != 0);
    bool maxDurationReached = (AUTO_STOP_MAX_DURATION_MS > 0 &&
                               autoStopStartTime != 0 &&
                               (now - autoStopStartTime >= AUTO_STOP_MAX_DURATION_MS));

    if (brakeReleased || batteryLow || tempCreep || canLoss || acRequested || maxDurationReached)
    {
      // Restore injectors immediately over CAN
      ecoInjCutActive = false;
      sendCanHealthFrame(now); // Immediately command Front MCU to restore injectors!

      // Safety check: If engine is already running (e.g. caught upon injector restore or didn't stall),
      // transition directly to STATE_RUNNING without engaging starter!
      if (isCanPacketFresh(now, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS) && currentRpm >= ENGINE_STARTED_RPM)
      {
        currentState = STATE_RUNNING;
        isEcoRestart = false;
        setRelays(true, true, false);
        break;
      }

      isEcoRestart = true;
      currentState = STATE_CRANKING;
      crankStage = CRANK_PRIME;
      crankStageTime = 0;
    }
    break;
  }
  }

  if (btnShortPressed)
  {
    brakeHeldOnPress = false;
  }
}
