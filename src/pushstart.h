#pragma once

#include "config.h"
#include <stdint.h>

enum StartDiagStage : uint8_t
{
  START_DIAG_IDLE = 0,
  START_DIAG_BRAKE_CHECK,
  START_DIAG_PRIMING,
  START_DIAG_WAIT_SPINDOWN,
  START_DIAG_CRANKING,
  START_DIAG_WAIT_RESULT,
  START_DIAG_DONE
};

enum StartDiagOutcome : uint8_t
{
  START_DIAG_NONE = 0,
  START_DIAG_NO_BRAKE,          // Brake signal not detected
  START_DIAG_NO_KEY,            // Phone / BLE not authorized
  START_DIAG_ALREADY_RUNNING,   // Engine already >= ENGINE_STARTED_RPM
  START_DIAG_AUTH_LOST,         // Authorization lost mid-crank
  START_DIAG_SPINDOWN_BLOCKED,  // RPM > spindown threshold persisted during prime
  START_DIAG_NO_CRANK,          // Starter relay sent, timed out, Ipk < 40A, Vmin >= 8.5V
  START_DIAG_BATT_COLLAPSE,     // Starter relay sent, !engaged and Vmin < 8.5V
  START_DIAG_STARTER_SLIP,      // Starter engaged, unloaded free-spin current, RPM < spindown threshold
  START_DIAG_WEAK_BATTERY,      // Starter engaged, Vmin < 9.0V, timed out
  START_DIAG_CRANK_NO_RPM,      // Starter engaged, CAN fresh during crank, maxRpmSeen == 0
  START_DIAG_CRANK_NO_FIRE,     // Starter engaged, 0 < maxRpmSeen < ENGINE_STARTED_RPM, timed out
  START_DIAG_CRANK_STALLED,     // Starter engaged, maxRpmSeen >= ENGINE_STARTED_RPM briefly, timed out
  START_DIAG_TIMEOUT_ADC_ERR,   // Starter sent, timed out, missing/error StarterCrankResult
  START_DIAG_BLIND_NO_CRANK,    // CAN offline 1.2s blind crank completed, !engaged
  START_DIAG_BLIND_CRANK_OK,    // CAN offline 1.2s blind crank completed, starter drew >= 40A
  START_DIAG_STARTED            // CAN live, engine reached start RPM
};

struct StartDiagState
{
  StartDiagStage stage;
  StartDiagOutcome outcome;
  uint16_t attemptCount;
  unsigned long attemptStartMs;
  unsigned long crankEndMs;
  uint32_t preCrankStarterSeq;
  int8_t gateBrake; // -1=untested, 0=fail, 1=pass
  int8_t gateKey;   // -1=untested, 0=fail, 1=pass
  int8_t gatePrime; // -1=untested, 0=fail, 1=pass
  bool starterSent;
  bool canFreshDuringCrank;
  bool canFreshAtEnd;
  uint8_t rawCrankOutcome;
  uint16_t maxRpmSeen;
  uint16_t finalRpm;
  uint16_t crankDurMs;
  bool hasStarterRes;
  StarterCrankResult starterRes;
};

void processPushStart(unsigned long now = 0);
void setupPushStartPins(bool keepRunningRelays = false);
bool isTonePlaying();
void playAuthSuccessTone();
void playMenuTone(int8_t beeps, uint16_t onMs, uint16_t offMs, unsigned long now = 0);

void resetStartDiagSession();
const StartDiagState &getStartDiagState();
void getRelayCommandStates(bool &acc, bool &ign, bool &start);
