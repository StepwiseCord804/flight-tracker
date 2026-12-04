#pragma once
// Keychain: battery and power button through the AXP2101 power chip.
#include <Arduino.h>

bool powerBegin();          // after Wire is started
int powerBatteryPercent();  // 0-100, or -1 if no battery is fitted
bool powerCharging();
bool powerOnUsb();
bool powerButtonPressed();  // short press of PWR since the last call
