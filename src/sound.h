#pragma once
// Keychain: short "ping" sounds through the ES8311 codec and speaker.
#include <Arduino.h>

void soundBegin();             // after Wire is started
void soundSetEnabled(bool on); // remembered across restarts
bool soundEnabled();
void soundPing(int note);      // note 0-7: a different pitch per plane colour
