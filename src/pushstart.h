#pragma once

#include <stdint.h>

void processPushStart(unsigned long now = 0);
void setupPushStartPins(bool keepRunningRelays = false);
bool isTonePlaying();
void playAuthSuccessTone();
void playMenuTone(int8_t beeps, uint16_t onMs, uint16_t offMs, unsigned long now = 0);
