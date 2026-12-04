#include "diag.h"
#include <esp_attr.h>

static const uint32_t MAGIC = 0x46545243;  // "FTRC"

RTC_NOINIT_ATTR static struct {
  uint32_t magic;
  char net[28];
  char ui[28];
  uint32_t uptimeS;
} crumb;

static char previous[96] = "";
static bool captured = false;

static void capture() {
  if (captured) return;
  captured = true;
  if (crumb.magic == MAGIC) {
    crumb.net[sizeof(crumb.net) - 1] = crumb.ui[sizeof(crumb.ui) - 1] = 0;
    snprintf(previous, sizeof(previous), "network: %s; screen: %s; after %lu min",
             crumb.net[0] ? crumb.net : "-", crumb.ui[0] ? crumb.ui : "-",
             (unsigned long)(crumb.uptimeS / 60));
  }
  crumb.magic = MAGIC;
  crumb.net[0] = crumb.ui[0] = 0;
  crumb.uptimeS = 0;
}

void diagNet(const char* what) {
  capture();
  strlcpy(crumb.net, what, sizeof(crumb.net));
}

void diagUi(const char* what) {
  capture();
  strlcpy(crumb.ui, what, sizeof(crumb.ui));
}

void diagTick() {
  capture();
  crumb.uptimeS = millis() / 1000;
}

void diagPrevious(char* buf, size_t len) {
  capture();
  strlcpy(buf, previous, len);
}
