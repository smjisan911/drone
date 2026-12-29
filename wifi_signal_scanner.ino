#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

const char* TARGET_SSID = "YOUR_WIFI_NAME";
const char* AP_NAME     = "ESP-Signal-Scanner";
const char* AP_PASS     = "12345678";

ESP8266WebServer server(80);

String latestJson = "[]";
int targetRssi = -100;
unsigned long lastScan = 0;
unsigned long lastBlink = 0;
bool ledState = false;

const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP8266 Wi-Fi Signal Scanner</title>
<style>
  body { font-family: system-ui, sans-serif; background: #111827; color: #f3f4f6; margin: 16px; }
  h2 { margin: 0 0 8px; }
  .hint { color: #9ca3af; font-size: 14px; margin-bottom: 16px; }
  .card { background: #1f2937; border-radius: 10px; padding: 12px 14px; margin-bottom: 10px; }
  .row { display: flex; justify-content: space-between; font-size: 15px; margin-bottom: 6px; }
  .bar-bg { background: #374151; height: 12px; border-radius: 6px; overflow: hidden; }
  .bar { height: 100%; transition: width 0.3s; }
  .meta { color: #9ca3af; font-size: 12px; margin-top: 6px; }
</style>
</head>
<body>
<h2>2.4 GHz Wi-Fi Signal Scanner</h2>
<div class="hint">Updates every 2 seconds. Closer to 0 dBm means stronger signal.</div>
<div id="list">Scanning...</div>
<script>
function quality(rssi) {
  return Math.max(0, Math.min(100, 2 * (rssi + 100)));
}
function barColor(rssi) {
  if (rssi >= -60) return '#22c55e';
  if (rssi >= -72) return '#eab308';
  return '#ef4444';
}
function label(rssi) {
  if (rssi >= -55) return 'Excellent';
  if (rssi >= -67) return 'Good';
  if (rssi >= -75) return 'Fair';
  return 'Weak';
}
async function refresh() {
  try {
    const res = await fetch('/scan');
    const nets = await res.json();
    const el = document.getElementById('list');
    if (!nets.length) { el.innerHTML = '<div class="card">No 2.4 GHz networks found.</div>'; return; }
    el.innerHTML = nets.map(n => {
      const q = quality(n.rssi);
      const safeSsid = n.ssid.replace(/</g, '&lt;') || '(Hidden SSID)';
      return `<div class="card">
        <div class="row"><strong>${safeSsid}</strong><span>${n.rssi} dBm (${label(n.rssi)})</span></div>
        <div class="bar-bg"><div class="bar" style="width:${q}%;background:${barColor(n.rssi)}"></div></div>
        <div class="meta">Channel ${n.ch} &bull; ${n.bssid}</div>
      </div>`;
    }).join('');
  } catch (e) {}
}
refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
)rawliteral";

void runScan() {
  int n = WiFi.scanNetworks(false, true);
  targetRssi = -100;
  String json = "[";

  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i);
    int rssi = WiFi.RSSI(i);
    if (ssid == TARGET_SSID && rssi > targetRssi) {
      targetRssi = rssi;
    }
    ssid.replace("\\", "\\\\");
    ssid.replace("\"", "\\\"");

    if (i > 0) json += ",";
    json += "{\"ssid\":\"" + ssid + "\",\"rssi\":" + String(rssi) +
            ",\"ch\":" + String(WiFi.channel(i)) +
            ",\"bssid\":\"" + WiFi.BSSIDstr(i) + "\"}";
  }
  json += "]";
  latestJson = json;
  WiFi.scanDelete();

  Serial.printf("Scanned %d networks | Target (%s): %d dBm\n", n, TARGET_SSID, targetRssi);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.begin(115200);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_NAME, AP_PASS);

  server.on("/", []() { server.send_P(200, "text/html", PAGE_HTML); });
  server.on("/scan", []() { server.send(200, "application/json", latestJson); });
  server.begin();

  runScan();
  lastScan = millis();
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();

  if (millis() - lastScan >= 2000) {
    lastScan = millis();
    runScan();
  }

  unsigned long interval = map(constrain(targetRssi, -95, -40), -95, -40, 1200, 80);
  if (targetRssi <= -99) {
    digitalWrite(LED_BUILTIN, HIGH);
  } else if (millis() - lastBlink >= interval) {
    lastBlink = millis();
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState ? LOW : HIGH);
  }
}
