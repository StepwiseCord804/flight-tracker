#pragma once
// Waveshare ESP32-S3-Touch-AMOLED-1.8: 368x448 AMOLED over QSPI and an I2C
// touch panel, without any display library (they need Arduino core 3).
//   V1 boards: SH8601 display + FT3168 touch (I2C 0x38)
//   V2 boards: CO5300 display + CST816/820 touch (I2C 0x15)
// The revision is detected from which touch chip answers.
#include <Arduino.h>

static const int AMOLED_W = 368, AMOLED_H = 448;

// Powers the panel (via the TCA9554 expander), detects the revision and
// starts the display. Returns 1 or 2 (board revision), or 0 on failure.
int amoledBegin();
// Copies a w*h block of RGB565 pixels, stored high byte first (as TFT_eSPI
// sprites store them), to the screen at x,y.
void amoledPush(const uint16_t* pixels, int x, int y, int w, int h);
void amoledBrightness(uint8_t level);  // 0-255
void amoledSleep(bool sleep);          // panel off (low power) / back on
// Before deep sleep: touch chip to low power with its interrupt line (GPIO 21)
// pulled low by a touch, so a touch can wake the board.
static const int AMOLED_TOUCH_INT_PIN = 21;
void amoledPrepareDeepSleep();
// Current touch position in screen pixels. Returns false if not touched.
bool amoledTouch(int& x, int& y);
