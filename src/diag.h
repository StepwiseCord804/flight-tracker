#pragma once
// "Breadcrumbs": what the network task and the screen were last doing, kept
// in RTC memory, which survives a crash or watchdog reset (not a power cut).
// After an unexpected restart the settings page shows them.
#include <Arduino.h>

void diagNet(const char* what);  // network task step
void diagUi(const char* what);   // screen / web step
void diagTick();                 // call about once a second (uptime)
// At start-up: describe the previous run if it ended unexpectedly, e.g.
// "network: route lookup (hexdb); screen: drawing radar; after 37 min".
void diagPrevious(char* buf, size_t len);
