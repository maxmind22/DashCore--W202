#pragma once

#include <stdint.h>

void resetAccDisplayCache(bool resetSession);
void renderAccDisplay(unsigned long now, float voltageV, float currentA,
                      float fuelPercentF, const char *resetLabel);
