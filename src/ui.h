#pragma once
#include <Arduino.h>

void uiBegin();
void uiSplash(const char* title, const char* line1, const char* line2 = nullptr);
void uiShowPortal(const char* apName);
bool uiIsTouched();
void uiLoop();
// Light sensor reading (smoothed), for the settings page / calibration.
int uiLightReading();
// Tell the radar whether map data is available (after mapBegin()).
void uiMapReady(bool ok);
