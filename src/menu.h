#pragma once

void loadSettingsFromNVS();
void saveSettingsToNVS();

bool isMenuActive();
bool consumeMenuJustClosed();

void openMenu(unsigned long now);
void closeMenu(unsigned long now);
void onMenuShortPress(unsigned long now);
void onMenuLongPress(unsigned long now);
void updateAndRenderMenu(unsigned long now);
