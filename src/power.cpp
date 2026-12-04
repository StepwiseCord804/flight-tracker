#ifdef BOARD_AMOLED18
#define XPOWERS_CHIP_AXP2101
#include "power.h"
#include <Wire.h>
#include <XPowersLib.h>

static XPowersPMU pmu;
static bool ok = false;

bool powerBegin() {
  ok = pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, 15, 14);
  if (!ok) {
    Serial.println("[power] AXP2101 not found");
    return false;
  }
  pmu.enableBattDetection();
  pmu.enableBattVoltageMeasure();
  pmu.enableVbusVoltageMeasure();
  pmu.enableSystemVoltageMeasure();
  pmu.fuelGaugeControl(false, true);  // battery percentage
  pmu.disableIRQ(XPOWERS_AXP2101_ALL_IRQ);
  pmu.clearIrqStatus();
  pmu.enableIRQ(XPOWERS_AXP2101_PKEY_SHORT_IRQ);
  return true;
}

int powerBatteryPercent() {
  if (!ok || !pmu.isBatteryConnect()) return -1;
  int p = pmu.getBatteryPercent();
  return p < 0 ? -1 : p > 100 ? 100 : p;
}

bool powerCharging() { return ok && pmu.isCharging(); }
bool powerOnUsb() { return ok && pmu.isVbusIn(); }

bool powerButtonPressed() {
  if (!ok) return false;
  pmu.getIrqStatus();
  bool pressed = pmu.isPekeyShortPressIrq();
  if (pressed) pmu.clearIrqStatus();
  return pressed;
}
#endif
