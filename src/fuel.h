#pragma once

float getFuelPercent(float rawValue);
float getInjectorDeadTime(float voltage);
void resetFuelTripData(unsigned long now = 0, bool showHudBanner = true);
void loadTripDataFromNVS();
void saveTripDataToNVS();
