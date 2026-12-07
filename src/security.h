#pragma once

#include <stdint.h>

enum BlePairingStatus : uint8_t
{
  BLE_PAIR_IDLE = 0,
  BLE_PAIR_WAITING,
  BLE_PAIR_SUCCESS,
  BLE_PAIR_ALREADY_KNOWN,
  BLE_PAIR_FAILED
};

// Initialize BLE scanner and start initial scan window (e.g., on boot/wake)
void setupBLESecurity();

// Gracefully stop scan/advertising, terminate GATT links, and deinitialize BLE stack & controller
void teardownBLESecurity();

// Returns true if phone has been authenticated, emergency bypass is active, or Valet mode is enabled
bool isPhoneAuthorized();

// Returns true only if the owner's phone or emergency bypass authenticated this session (excludes Valet mode)
bool isOwnerAuthenticated();

// Start/stop scan-only passive owner detection while the menu is open in Valet mode
void startOwnerPassiveScanForValet();
void stopOwnerPassiveScanForValet();

// Emergency bypass control (undisclosed central unlock sequence)
void setPhoneAuthBypass(bool bypass);

// Trigger on-demand quick BLE scan (e.g. on start button press if phone not yet found)
void triggerBLERescan();

// Check if a BLE scan is currently active
bool isBLEScanning();

// Process any deferred BLE events on Core 1 (audio tones, radio shutdown)
void processBLEEvents();

// On-demand BLE pairing mode (from interactive menu)
void startBLEPairingMode(unsigned long now = 0);
void stopBLEPairingMode();
bool isBLEPairingMode();
BlePairingStatus getBLEPairingStatus();
uint8_t getPersistedIRKCount();
uint8_t getMaxPersistedIRKs();
const char *getBLEDeviceName();
void syncAuthStateAfterValetChange();

