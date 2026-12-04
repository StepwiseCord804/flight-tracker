#include "web.h"
#include "config.h"
#include "net.h"
#include "settings.h"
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
</style></head><body><main><h1>&#9992; Flight Tracker</h1>
)";

static void sendPage(const String& body) {
  String page = FPSTR(HEAD);
  page += body;
  page += F("</main></body></html>");
  server.send(200, "text/html; charset=utf-8", page);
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
  String b;
  b.reserve(5000);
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
  snprintf(buf, sizeof(buf), "%.4f, %.4f", settings.lat, settings.lon);
  b += "<tr><td>Centred on</td><td>" + String(buf) + "<br><small>" +
       (settings.locSet ? String("entered by you")
                        : "automatic" + (settings.locCity[0] ? ", near " + esc(settings.locCity) : String())) +
       "</small></td></tr>";
  b += "<tr><td>Aircraft in range</td><td>" + String(st.kept) + "</td></tr>";
  b += "<tr><td>Last update</td><td>" + String(buf) + "</td></tr>";
  if (st.error[0]) b += "<tr><td>Problem</td><td style='color:#ff7b7b'>" + esc(st.error) + "</td></tr>";
  b += "<tr><td>WiFi</td><td>" + esc(WiFi.SSID().c_str()) + " (" + String(WiFi.RSSI()) + " dBm)</td></tr>";
  b += "<tr><td>Address</td><td>" + WiFi.localIP().toString() + "</td></tr>";
  snprintf(buf, sizeof(buf), "%lud %luh %lum", millis() / 86400000UL, (millis() / 3600000UL) % 24,
           (millis() / 60000UL) % 60);
  b += "<tr><td>Running for</td><td>" + String(buf) + "</td></tr>";
  b += F("</table></div>");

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
  b += F("<small>Leave both empty to find your location automatically from your internet "
         "connection (accurate to a few miles). For an exact spot, right-click your home "
         "in Google Maps and copy its coordinates.</small>");
  b += F("<div class='row'><div><label>Radius (nautical miles)</label>");
  b += "<input name='radius' type='number' min='1' max='250' value='" + String(settings.radiusNm) + "'></div>";
  b += F("<div><label>Refresh (seconds)</label>");
  b += "<input name='refresh' type='number' min='2' max='3600' value='" + String(settings.refreshSec) + "'></div></div>";
  b += F("<label>Screen brightness</label><select name='bright'>");
  static const struct { uint8_t v; const char* n; } levels[] = {
      {255, "100%"}, {200, "80%"}, {160, "60%"}, {80, "30%"}, {25, "10%"}};
  for (auto& l : levels) {
    b += "<option value='" + String(l.v) + "'";
    if (abs((int)settings.brightness - l.v) < 20) b += " selected";
    b += ">" + String(l.n) + "</option>";
  }
  b += F("</select>");
  b += F("<label>Data source</label><select name='src' id='src' onchange=\"document.getElementById('u').style.display=this.value=='custom'?'block':'none'\">");
  b += opt("adsblol", "adsb.lol (default)", src);
  b += opt("adsbfi", "adsb.fi", src);
  b += opt("airplaneslive", "airplanes.live", src);
  b += opt("custom", "My own receiver (URL)", custom ? "custom" : "");
  b += F("</select>");
  b += String("<div id='u' style='display:") + (custom ? "block" : "none") + "'>";
  b += "<label>Receiver URL</label><input name='url' placeholder='http://192.168.1.50/tar1090/data/aircraft.json' value='" +
       (custom ? esc(src) : String()) + "'></div>";
  b += F("<button type='submit'>Save &amp; restart</button></form>");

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
  sendPage(b);
}

static void handleSave() {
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
  server.onNotFound([]() {
    server.sendHeader("Location", "/");
    server.send(302, "text/plain", "");
  });
  server.begin();
  Serial.printf("[web] settings page at http://%s/ and http://" WEB_HOSTNAME ".local/\n",
                WiFi.localIP().toString().c_str());
}

void webLoop() {
  server.handleClient();
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    if (forgetWifi) WiFi.disconnect(true, true);  // erase saved credentials
    delay(100);
    ESP.restart();
  }
}
