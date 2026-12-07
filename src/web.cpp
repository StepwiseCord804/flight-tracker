#include "web.h"
#include "config.h"
#include "net.h"
#include "settings.h"
#include "ui.h"
#include "map.h"
#include "diag.h"
#include <ESPmDNS.h>
#include <WebServer.h>
#include <WiFi.h>

static WebServer server(80);
static uint32_t restartAt = 0;
static bool forgetWifi = false;

// HTTP Basic auth. Returns false (after asking the browser to log in) if the
// request doesn't carry the right user/password.
static bool authorized() {
  if (server.authenticate(WEB_USER, settingsWebPassword())) return true;
  server.requestAuthentication(BASIC_AUTH, "Flight Tracker",
                               "Log in as admin with the password shown on the tracker "
                               "(tap FLIGHTS on the radar).");
  return false;
}

static String esc(const char* s) {
  String o;
  for (; *s; s++) {
    switch (*s) {
      case '&': o += "&amp;"; break;
      case '<': o += "&lt;"; break;
      case '>': o += "&gt;"; break;
      case '"': o += "&quot;"; break;
      case '\'': o += "&#39;"; break;
      default: o += *s;
    }
  }
  return o;
}

static const char HEAD[] PROGMEM = R"(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Flight Tracker</title>
<style>
body{font-family:system-ui,sans-serif;background:#0b0f14;color:#e6e6e6;margin:0;padding:16px}
main{max-width:460px;margin:auto}h1{font-size:22px;color:#3dd6f5;margin:4px 0 16px}
h2{font-size:15px;color:#8a96a3;text-transform:uppercase;letter-spacing:.05em;margin:22px 0 8px}
.card{background:#151b23;border-radius:10px;padding:14px 16px}
label{display:block;font-size:14px;margin:12px 0 4px;color:#b8c2cc}
input,select{width:100%;box-sizing:border-box;padding:10px;font-size:16px;border-radius:7px;
border:1px solid #2b3540;background:#0b0f14;color:#fff}
.row{display:flex;gap:10px}.row>div{flex:1}
small{color:#7d8894;font-size:12px}
button{width:100%;padding:12px;font-size:16px;border:0;border-radius:8px;margin-top:16px;
background:#1f8fff;color:#fff;cursor:pointer}
button.alt{background:#2b3540}button.danger{background:#5a1d1d}
.msg{padding:10px 12px;border-radius:8px;margin-bottom:12px}.ok{background:#12391f}.err{background:#4a1515}
table{width:100%;font-size:14px;border-collapse:collapse}td{padding:4px 0}td+td{text-align:right;color:#fff}
a{color:#3dd6f5}
label.chk{display:flex;align-items:center;gap:10px;color:#e6e6e6;font-size:15px;margin:10px 0}
label.chk input{width:22px;height:22px;margin:0}
textarea{width:100%;box-sizing:border-box;padding:10px;font-size:14px;border-radius:7px;
border:1px solid #2b3540;background:#0b0f14;color:#fff;font-family:monospace}
.two{display:flex;gap:10px}.two form{flex:1}
</style></head><body><main><h1>&#9992; Flight Tracker</h1>
)";

// Pages are sent in pieces (chunked) so a big page never needs a big buffer.
static void pageBegin() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");
  server.sendContent(FPSTR(HEAD));
}
static void pagePart(String& part) {  // sends and empties part
  if (part.length()) server.sendContent(part);
  part = "";
}
static void pageEnd() {
  server.sendContent(F("</main></body></html>"));
  server.sendContent("");  // end of chunked response
}
static void sendPage(const String& body) {
  pageBegin();
  String b = body;
  pagePart(b);
  pageEnd();
}

static String opt(const char* value, const char* label, const char* current) {
  String o = "<option value=\"";
  o += value;
  o += "\"";
  if (!strcmp(value, current)) o += " selected";
  o += ">";
  o += label;
  o += "</option>";
  return o;
}

static void handleRoot(const char* message = nullptr, bool error = false,
                       const char* formSource = nullptr) {
  NetStatus st = netGetStatus();
  pageBegin();
  String b;
  b.reserve(1200);
  if (message) {
    b += error ? "<div class='msg err'>" : "<div class='msg ok'>";
    b += esc(message);
    b += "</div>";
  }

  // Status
  b += F("<h2>Status</h2><div class='card'><table>");
  char buf[64];
  if (st.lastOkMs) snprintf(buf, sizeof(buf), "%lus ago", (millis() - st.lastOkMs) / 1000);
  else strcpy(buf, "not yet");
  b += "<tr><td>Aircraft in range</td><td>" + String(st.kept) + "</td></tr>";
  b += "<tr><td>Last update</td><td>" + String(buf) + "</td></tr>";
  snprintf(buf, sizeof(buf), "%.5f, %.5f", settings.lat, settings.lon);
  String how;
  if (settings.locSet) how = "entered by you";
  else {
    how = "automatic";
    if (settings.locMethod[0]) how += String(", from ") + settings.locMethod;
    if (settings.locAccuracyM) how += ", +-" + String(settings.locAccuracyM) + " m";
    else if (settings.locCity[0]) how += ", near " + esc(settings.locCity) + " (town level)";
  }
  b += "<tr><td>Centred on</td><td>" + String(buf) + "<br><small>" + how + "</small></td></tr>";
  if (st.error[0]) b += "<tr><td>Problem</td><td style='color:#ff7b7b'>" + esc(st.error) + "</td></tr>";
  if (st.source[0]) {
    b += "<tr><td>Data from</td><td>" + esc(st.source);
    if (st.onBackup) b += "<br><small style='color:#ffb36b'>backup: your source failed (" + esc(st.backupReason) + ")</small>";
    b += "</td></tr>";
  }
  {
    int rssi = WiFi.RSSI();
    const char* q = rssi > -60 ? "good" : rssi > -70 ? "OK" : rssi > -80 ? "weak" : "very weak";
    b += "<tr><td>WiFi</td><td>" + esc(WiFi.SSID().c_str()) + "<br><small>signal " + String(rssi) +
         " dBm (" + q + ")</small></td></tr>";
    String drops = String(st.wifiDrops);
    if (st.wifiDrops) {
      drops += "<br><small>last: " + esc(st.lastDropReason) + ", " +
               String((millis() - st.lastDropMs) / 60000) + " min ago</small>";
    }
    b += "<tr><td>WiFi drops since start</td><td>" + drops + "</td></tr>";
    String errs = String(st.fetchErrors);
    if (st.fetchErrors)
      errs += "<br><small>last: " + esc(st.lastFetchError) + ", " +
              String((millis() - st.lastFetchErrorMs) / 60000) + " min ago</small>";
    b += "<tr><td>Data errors since start</td><td>" + errs + "</td></tr>";
    if (settingsStartUnexpected()) {
      char prev[96];
      diagPrevious(prev, sizeof(prev));
      if (prev[0]) b += "<tr><td>Before it restarted</td><td><small>" + esc(prev) + "</small></td></tr>";
    }
    b += "<tr><td>This start</td><td>" + esc(settingsStartReason()) + "<br><small>" +
         String(settingsUnexpectedRestarts()) +
         " unexpected restarts so far (crash / power dip / froze)</small></td></tr>";
  }
  b += "<tr><td>Address</td><td>" + WiFi.localIP().toString() + "</td></tr>";
  snprintf(buf, sizeof(buf), "%lud %luh %lum", millis() / 86400000UL, (millis() / 3600000UL) % 24,
           (millis() / 60000UL) % 60);
  b += "<tr><td>Running for</td><td>" + String(buf) + "</td></tr>";
  b += F("<tr><td>Firmware built</td><td>" __DATE__ " " __TIME__ "</td></tr>");
  snprintf(buf, sizeof(buf), "%u KB free<br><small>largest block %u KB, lowest %u KB</small>",
           ESP.getFreeHeap() / 1024, ESP.getMaxAllocHeap() / 1024, ESP.getMinFreeHeap() / 1024);
  b += "<tr><td>Memory</td><td>" + String(buf) + "</td></tr>";
  snprintf(buf, sizeof(buf), "network %u bytes, screen %u bytes", netStackFree(),
           uxTaskGetStackHighWaterMark(nullptr));
  b += "<tr><td>Stack headroom</td><td>" + String(buf) + "</td></tr>";
  MapStats ms = mapStats();
  snprintf(buf, sizeof(buf), "%u airports, %u runways, %u coast pieces", ms.airports, ms.runways, ms.chunks);
  b += "<tr><td>Map</td><td>" + String(buf) + "</td></tr>";
  b += F("</table></div>");
  pagePart(b);

  // Settings form
  const char* src = formSource ? formSource : settings.source;
  bool custom = strncmp(src, "http", 4) == 0;
  b += F("<h2>Settings</h2><form class='card' method='post' action='/save'>");
  b += F("<div class='row'><div><label>Latitude</label>");
  snprintf(buf, sizeof(buf), "%.5f", settings.lat);
  b += "<input name='lat' inputmode='decimal' placeholder='automatic' value='" +
       (settings.locSet ? String(buf) : String()) + "'></div>";
  b += F("<div><label>Longitude</label>");
  snprintf(buf, sizeof(buf), "%.5f", settings.lon);
  b += "<input name='lon' inputmode='decimal' placeholder='automatic' value='" +
       (settings.locSet ? String(buf) : String()) + "'></div></div>";
  b += F("<small>Leave both empty to find your location automatically (from nearby WiFi "
         "networks, or your internet connection if that fails). For an exact spot, search "
         "below, or paste coordinates from Google Maps (right-click your home) into "
         "Latitude.</small>");
  // Address search: runs in the browser against OpenStreetMap, nothing on the tracker
  b += F("<label>Find an address or postcode</label><div class='row'>"
         "<div style='flex:3'><input id='q' placeholder='e.g. SW1A 2AA or 1 Main St, Springfield' "
         "onkeydown=\"if(event.key=='Enter'){findAddr();return false;}\"></div>"
         "<div style='flex:1'><button type='button' class='alt' style='margin-top:0' "
         "onclick='findAddr()'>Find</button></div></div><small id='qr'></small>"
         "<script>function findAddr(){var q=document.getElementById('q').value.trim(),"
         "r=document.getElementById('qr');if(!q)return;r.textContent='Searching...';"
         "fetch('https://nominatim.openstreetmap.org/search?format=jsonv2&limit=1&q='+"
         "encodeURIComponent(q)).then(function(x){return x.json()}).then(function(d){"
         "if(!d.length){r.textContent='Not found - try adding the town or country.';return;}"
         "document.getElementsByName('lat')[0].value=(+d[0].lat).toFixed(5);"
         "document.getElementsByName('lon')[0].value=(+d[0].lon).toFixed(5);"
         "r.textContent='Found: '+d[0].display_name+'. Now press Save & restart.';})"
         ".catch(function(){r.textContent='Search failed - is your phone online?';});}</script>");
  b += F("<div class='row'><div><label>Radius (nautical miles)</label>");
  b += "<input name='radius' type='number' min='1' max='250' value='" + String(settings.radiusNm) + "'></div>";
  b += F("<div><label>Refresh (seconds)</label>");
  b += "<input name='refresh' type='number' min='2' max='3600' value='" + String(settings.refreshSec) + "'></div></div>";
  b += F("<label>Data source</label><select name='src' id='src' onchange=\"document.getElementById('u').style.display=this.value=='custom'?'block':'none'\">");
  b += opt("adsblol", "adsb.lol (default)", src);
  b += opt("adsbfi", "adsb.fi", src);
  b += opt("airplaneslive", "airplanes.live", src);
  b += opt("custom", "My own receiver (URL)", custom ? "custom" : "");
  b += F("</select>");
  b += String("<div id='u' style='display:") + (custom ? "block" : "none") + "'>";
  b += "<label>Receiver URL</label><input name='url' placeholder='http://192.168.1.50/tar1090/data/aircraft.json' value='" +
       (custom ? esc(src) : String()) + "'></div>";
  b += String("<label class='chk'><input type='checkbox' name='backup'") +
       (settings.backupSource ? " checked" : "") +
       ">If this source fails, use adsb.lol / adsb.fi until it works again</label>";
  b += F("<button type='submit'>Save &amp; restart</button></form>");
  pagePart(b);

  // Alerts & display (applied straight away)
  auto chk = [&](const char* name, uint8_t bit, const char* text) {
    b += String("<label class='chk'><input type='checkbox' name='") + name + "'" +
         ((settings.alerts & bit) ? " checked" : "") + ">" + text + "</label>";
  };
  b += F("<h2>Alerts</h2><form class='card' method='post' action='/alerts'>"
         "<small>A banner on the radar and a coloured LED flash when:</small>");
  chk("oh", ALERT_OVERHEAD, "A plane is about to pass overhead (green)");
  b += "<div class='row'><div><label>Overhead = within (nm)</label><input name='ohnm' type='number' "
       "min='1' max='20' value='" + String(settings.overheadNm) + "'></div><div><label>and below (ft)"
       "</label><input name='ohft' type='number' min='1000' max='45000' step='500' value='" +
       String(settings.overheadMaxFt) + "'></div></div>";
  chk("em", ALERT_EMERGENCY, "Emergency squawk 7500 / 7600 / 7700 (red)");
  chk("mil", ALERT_MILITARY, "Military aircraft (blue)");
  chk("rare", ALERT_RARE, "Rare or special types below (purple)");
  chk("heli", ALERT_HELI, "Helicopters (yellow)");
  chk("ufo", ALERT_UFO, "UFOs (green, white LED): drones, balloons, spacecraft, anything hovering high up, "
                        "impossibly fast or steep, above 60,000 ft, or with no identity at all");
  chk("apt", ALERT_AIRPORT, "A plane lands at or takes off from a nearby airport (cyan)");
  b += "<label>Nearby airport = within (nm of home)</label><input name='aptnm' type='number' min='1' "
       "max='100' value='" + String(settings.airportAlertNm) + "'>";
  b += "<label>Rare types (ICAO type codes, comma separated)</label><textarea name='types' rows='3'>" +
       esc(settings.rareTypes) + "</textarea>";
  b += F("<button type='submit'>Save alerts</button></form>");
  pagePart(b);

  b += F("<h2>Display</h2><form class='card' method='post' action='/display'>");
  b += String("<label class='chk'><input type='checkbox' name='map'") + (settings.showMap ? " checked" : "") +
       ">Show map: coastlines, airports and runways</label>";
  b += String("<label class='chk'><input type='checkbox' name='azoom'") + (settings.autoZoom ? " checked" : "") +
       ">Auto-zoom to fit the nearest planes (or tap the range on the radar)</label>";
  b += F("<label>Screen brightness</label><select name='bright'>");
  static const struct { uint8_t v; const char* n; } levels[] = {
      {0, "Automatic (light sensor)"}, {255, "100%"}, {204, "80%"}, {153, "60%"}, {77, "30%"}, {26, "10%"}};
  for (auto& l : levels) {
    b += "<option value='" + String(l.v) + "'";
    if (settings.brightness == l.v || (l.v && abs((int)settings.brightness - l.v) < 13)) b += " selected";
    b += ">" + String(l.n) + "</option>";
  }
  b += F("</select>");

  b += F("<button type='submit'>Save display</button></form>");
  pagePart(b);

  // Light sensor calibration
  snprintf(buf, sizeof(buf), "%d", uiLightReading());
  b += "<h2>Light sensor</h2><div class='card'><table><tr><td>Reading now</td><td>" + String(buf) +
       "</td></tr><tr><td>Calibrated bright / dark</td><td>" + String(settings.ldrBright) + " / " +
       String(settings.ldrDark) + "</td></tr></table>"
       "<small>For automatic brightness: with the tracker in normal daylight press the first "
       "button; then in a dark room (or cover the sensor next to the screen) press the second. "
       "Reload the page to see the reading change.</small><div class='two'>"
       "<form method='post' action='/ldr'><input type='hidden' name='w' value='bright'>"
       "<button class='alt'>It's bright now</button></form>"
       "<form method='post' action='/ldr'><input type='hidden' name='w' value='dark'>"
       "<button class='alt'>It's dark now</button></form></div></div>";
  pagePart(b);

  // Password
  b += F("<h2>Settings page password</h2><form class='card' method='post' action='/password'>"
         "<label>New password (6-32 characters)</label>"
         "<input name='pw' type='password' autocomplete='new-password' minlength='6' maxlength='32'>"
         "<label>Type it again</label>"
         "<input name='pw2' type='password' autocomplete='new-password' minlength='6' maxlength='32'>"
         "<small>Username is <b>" WEB_USER "</b>. Forgot it? Tap <b>FLIGHTS</b> on the "
         "tracker's radar screen to see it.</small>"
         "<button class='alt' type='submit'>Change password</button></form>");

  // Other actions
  b += F("<h2>Other</h2><div class='card'>"
         "<form method='post' action='/restart'><button class='alt'>Restart tracker</button></form>"
         "<form method='post' action='/forget' onsubmit=\"return confirm('Forget the WiFi network? "
         "The tracker will restart into WiFi setup.')\"><button class='danger'>Forget WiFi &amp; run setup again</button></form>"
         "</div><p><small>Settings page: http://" WEB_HOSTNAME ".local/ &middot; "
         "Data: adsb.lol / adsb.fi / airplanes.live, routes: adsbdb.com</small></p>");
  pagePart(b);
  pageEnd();
}

static void handleSave() {
  settings.backupSource = server.hasArg("backup");  // saved by settingsApply below
  String srcSel = server.arg("src");
  String src = srcSel == "custom" ? server.arg("url") : srcSel;
  String bright = server.arg("bright");
  const char* err = settingsApply(server.arg("lat").c_str(), server.arg("lon").c_str(),
                                  server.arg("radius").c_str(), server.arg("refresh").c_str(),
                                  src.c_str(), bright.length() ? bright.c_str() : nullptr);
  if (err) {
    handleRoot(err, true, src.c_str());
    return;
  }
  Serial.println("[web] settings saved, restarting");
  sendPage(F("<div class='msg ok'>Saved. The tracker is restarting&hellip; this page will "
             "reload in a few seconds.</div><script>setTimeout(()=>location='/',9000)</script>"));
  restartAt = millis() + 800;
}

static void handleAlerts() {
  uint8_t a = 0;
  if (server.hasArg("oh")) a |= ALERT_OVERHEAD;
  if (server.hasArg("em")) a |= ALERT_EMERGENCY;
  if (server.hasArg("mil")) a |= ALERT_MILITARY;
  if (server.hasArg("rare")) a |= ALERT_RARE;
  if (server.hasArg("heli")) a |= ALERT_HELI;
  if (server.hasArg("ufo")) a |= ALERT_UFO;
  if (server.hasArg("apt")) a |= ALERT_AIRPORT;
  const char* err = settingsApplyAlerts(a, server.arg("ohnm").c_str(), server.arg("ohft").c_str(),
                                        server.arg("types").c_str(), server.arg("aptnm").c_str());
  handleRoot(err ? err : "Alerts saved", err != nullptr);
}

static void handleDisplay() {
  String bright = server.arg("bright");
  const char* err = settingsApplyDisplay(server.hasArg("map"), bright.length() ? bright.c_str() : nullptr,
                                         server.hasArg("azoom"));
  handleRoot(err ? err : "Display saved", err != nullptr);
}

static void handleLdr() {
  int v = uiLightReading();
  bool bright = server.arg("w") == "bright";
  if (bright) settings.ldrBright = v;
  else settings.ldrDark = v;
  settingsSave();
  char msg[64];
  snprintf(msg, sizeof(msg), "Saved %d as the %s reading", v, bright ? "bright" : "dark");
  handleRoot(msg);
}

static void handlePassword() {
  String pw = server.arg("pw"), pw2 = server.arg("pw2");
  if (pw != pw2) {
    handleRoot("The two passwords don't match", true);
    return;
  }
  const char* err = settingsSetWebPassword(pw.c_str());
  if (err) {
    handleRoot(err, true);
    return;
  }
  // The browser has to log in again with the new password.
  sendPage(F("<div class='msg ok'>Password changed. <a href='/'>Log in again</a> with the new "
             "password.</div>"));
}

void webBegin() {
  // WiFi power saving makes the board slow to answer (or time out on)
  // incoming connections; it runs from USB, so keep the radio awake.
  WiFi.setSleep(false);
  if (MDNS.begin(WEB_HOSTNAME)) MDNS.addService("http", "tcp", 80);
  else Serial.println("[web] mDNS failed to start");
  server.on("/", HTTP_GET, []() { if (authorized()) handleRoot(); });
  server.on("/save", HTTP_POST, []() { if (authorized()) handleSave(); });
  server.on("/password", HTTP_POST, []() { if (authorized()) handlePassword(); });
  server.on("/alerts", HTTP_POST, []() { if (authorized()) handleAlerts(); });
  server.on("/display", HTTP_POST, []() { if (authorized()) handleDisplay(); });
  server.on("/ldr", HTTP_POST, []() { if (authorized()) handleLdr(); });
  server.on("/restart", HTTP_POST, []() {
    if (!authorized()) return;
    sendPage(F("<div class='msg ok'>Restarting&hellip;</div><script>setTimeout(()=>location='/',9000)</script>"));
    restartAt = millis() + 800;
  });
  server.on("/forget", HTTP_POST, []() {
    if (!authorized()) return;
    sendPage(F("<div class='msg ok'>WiFi forgotten. On your phone, join the <b>" SETUP_AP_NAME
               "</b> network using the password on the tracker's screen.</div>"));
    forgetWifi = true;
    restartAt = millis() + 800;
  });
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204); });  // browsers ask; we have none
  server.onNotFound([]() {
    server.sendHeader("Location", "/");
    server.send(302, "text/plain", "");
  });
  server.begin();
  Serial.printf("[web] settings page at http://%s/ and http://" WEB_HOSTNAME ".local/\n",
                WiFi.localIP().toString().c_str());
}

void webLoop() {
  static uint32_t lastTick = 0;
  if (millis() - lastTick >= 1000) {  // uptime for the breadcrumbs
    lastTick = millis();
    diagTick();
  }
  server.handleClient();
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    if (forgetWifi) WiFi.disconnect(true, true);  // erase saved credentials
    settingsRestart(forgetWifi ? "you chose Forget WiFi" : "you saved settings / pressed Restart");
  }
}
