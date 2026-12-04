#pragma once
// Keychain build: finds open (password-less) WiFi networks nearby, checks
// that they really reach the internet (skipping ones with a login page),
// stays on one while it works, and works out where the tracker is. It only
// makes outgoing connections; nothing listens for incoming ones.
#include <Arduino.h>

// tryFirst: a network to try before scanning (e.g. the one used before a deep sleep)
void openWifiBegin(const char* tryFirst = nullptr);
// Name of the network in use ("" if none)
void openWifiCurrent(char* ssid, size_t len);
// Short status for the screen, e.g. "WiFi: CoffeeShop" or "Looking for open WiFi".
void openWifiStatus(char* buf, size_t len);
// Pocket mode (screen asleep): check the connection and position less often.
void openWifiSetPocket(bool on);
// Returns true (once) when a new position has been found.
bool openWifiTakeLocation(float& lat, float& lon);
