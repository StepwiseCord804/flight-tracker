#pragma once

// Settings page served on the home network at http://flighttracker.local/
// (or the board's IP address) for as long as the tracker is running.
#define WEB_HOSTNAME "flighttracker"

void webBegin();
void webLoop();
