/*
  Packet Radar - a spare ESP32 that listens to your own Wi-Fi and counts who is talking.

  It joins your Wi-Fi (so it knows which router is yours), then puts its radio in "listen"
  mode on the same channel. For every frame on YOUR network it notes the device's address,
  how strong its signal is and how much it sends. It can't read anything: the contents are
  encrypted; only the outside of each frame (addresses, size) is visible. Frames from other
  networks (the neighbours') are ignored.

  DeskCYD's Control center reads it (a "Network radar" tile) and draws a radar; the list is
  also at http://packet-radar.local and as JSON at /api/radar.

  Note: an ESP32 only hears 2.4 GHz Wi-Fi. Devices on 5 GHz (or wired) don't show up.

  Blue LED (GPIO2):  on = Wi-Fi setup open (join "Packet-Radar-Setup" from your phone)
                     flickers with the traffic it hears
  BOOT button:       hold 10 s = forget the saved Wi-Fi and restart

  Libraries: ArduinoJson (v7), WiFiManager
*/

#ifndef FW_VERSION
#define FW_VERSION 0
#endif

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <WiFiManager.h>
#include <esp_wifi.h>

#define LED_PIN 2
#define BTN_PIN 0
#define MAXD 48                  // devices remembered
#define FORGET_MS (10 * 60000UL) // dropped after 10 minutes of silence

struct Dev {
  uint8_t mac[6];
  int8_t rssi;                   // last signal strength heard from it (dBm, 0 = not heard directly)
  uint32_t pkts, bytes;          // since it was first seen
  uint32_t winPkts, winBytes;    // in the current 5 s window
  float pm;                      // frames per minute (smoothed)
  float kbm;                     // kB per minute (smoothed)
  uint32_t last;                 // millis() when last heard
  bool used;
};

Dev devs[MAXD];
uint8_t bssid[6];
volatile bool listening = false;
volatile uint32_t lastFrameAt = 0, totalPkts = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

WiFiManager wm;
WebServer server(80);
bool portalOpen = false, serverUp = false;

static Dev *findOrAdd(const uint8_t *mac, uint32_t now) {
  Dev *freeSlot = nullptr, *oldest = nullptr;
  for (int i = 0; i < MAXD; i++) {
    Dev &d = devs[i];
    if (d.used && memcmp(d.mac, mac, 6) == 0) return &d;
    if (!d.used && !freeSlot) freeSlot = &d;
    if (d.used && (!oldest || d.last < oldest->last)) oldest = &d;
  }
  Dev *d = freeSlot ? freeSlot : oldest;     // full: reuse the quietest
  memset(d, 0, sizeof(Dev));
  memcpy(d->mac, mac, 6);
  d->used = true;
  d->last = now;
  return d;
}

// called by the Wi-Fi driver for every frame it hears on this channel
void onFrame(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  int len = p->rx_ctrl.sig_len;
  if (len < 24) return;
  const uint8_t *f = p->payload;
  bool toDS = f[1] & 1, fromDS = f[1] & 2;
  const uint8_t *a1 = f + 4, *a2 = f + 10, *a3 = f + 16;
  const uint8_t *bss, *sta;
  bool heardIt;                                 // the device itself sent this (so its signal is real)
  if (toDS && !fromDS) { bss = a1; sta = a2; heardIt = true; }        // device -> router
  else if (!toDS && fromDS) { bss = a2; sta = a1; heardIt = false; }  // router -> device
  else return;
  if (memcmp(bss, bssid, 6) != 0) return;      // someone else's network
  if (sta[0] & 1) return;                       // broadcast / multicast
  uint32_t now = millis();
  portENTER_CRITICAL(&mux);
  Dev *d = findOrAdd(sta, now);
  d->pkts++;
  d->bytes += len;
  d->winPkts++;
  d->winBytes += len;
  d->last = now;
  if (heardIt) d->rssi = p->rx_ctrl.rssi;
  totalPkts++;
  lastFrameAt = now;
  portEXIT_CRITICAL(&mux);
}

void startListening() {
  memcpy(bssid, WiFi.BSSID(), 6);
  wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA};
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(onFrame);
  esp_wifi_set_promiscuous(true);
  listening = true;
  Serial.printf("listening on channel %d to %s\n", WiFi.channel(), WiFi.BSSIDstr().c_str());
}

// every 5 s: turn the window counts into per-minute rates, forget silent devices
void tickRates(uint32_t now) {
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < MAXD; i++) {
    Dev &d = devs[i];
    if (!d.used) continue;
    if (now - d.last > FORGET_MS) { d.used = false; continue; }
    float pm = d.winPkts * 12.0f, kbm = d.winBytes * 12.0f / 1024.0f;
    d.pm = d.pm * 0.6f + pm * 0.4f;
    d.kbm = d.kbm * 0.6f + kbm * 0.4f;
    d.winPkts = d.winBytes = 0;
  }
  portEXIT_CRITICAL(&mux);
}

static void macStr(const uint8_t *m, char *out) {
  sprintf(out, "%02x%02x%02x%02x%02x%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

void apiRadar() {
  static Dev snap[MAXD];
  portENTER_CRITICAL(&mux);
  memcpy(snap, devs, sizeof(snap));
  uint32_t total = totalPkts;
  portEXIT_CRITICAL(&mux);
  uint32_t now = millis();
  JsonDocument d;
  d["fw"] = FW_VERSION;
  d["on"] = listening;
  d["ch"] = WiFi.channel();
  d["total"] = total;
  JsonArray a = d["devs"].to<JsonArray>();
  for (int i = 0; i < MAXD; i++) {
    const Dev &v = snap[i];
    if (!v.used) continue;
    JsonObject o = a.add<JsonObject>();
    char m[13];
    macStr(v.mac, m);
    o["m"] = m;
    o["r"] = v.rssi;
    o["pm"] = (int)lroundf(v.pm);
    o["kb"] = (int)(v.bytes / 1024);
    o["ago"] = (int)((now - v.last) / 1000);
  }
  String out;
  serializeJson(d, out);
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", out);
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Packet Radar</title>
<style>body{margin:0;background:#000;color:#fff;font:15px -apple-system,Segoe UI,Roboto,sans-serif}
main{max-width:640px;margin:0 auto;padding:20px}.g{color:#8e8e93}table{width:100%;border-collapse:collapse}
td,th{text-align:left;padding:6px 4px;border-bottom:1px solid #2c2c2e}th{color:#8e8e93;font-weight:500}</style>
</head><body><main><h1>Packet Radar</h1><p class="g" id="s">...</p>
<table><thead><tr><th>Device</th><th>Signal</th><th>Frames/min</th><th>Total</th><th>Heard</th></tr></thead>
<tbody id="t"></tbody></table><p class="g">Only your own 2.4 GHz Wi-Fi. Contents are encrypted: only addresses and sizes are counted.</p>
</main><script>
async function go(){try{const d=await (await fetch('/api/radar')).json();
document.getElementById('s').textContent=d.devs.length+' devices on channel '+d.ch+' - '+d.total+' frames heard';
d.devs.sort((a,b)=>b.pm-a.pm);document.getElementById('t').innerHTML=d.devs.map(v=>'<tr><td>'+v.m.match(/../g).join(':')+
'</td><td>'+(v.r?v.r+' dBm':'-')+'</td><td>'+v.pm+'</td><td>'+v.kb+' kB</td><td>'+v.ago+' s ago</td></tr>').join('');}catch(e){}}
go();setInterval(go,3000);</script></body></html>)HTML";

void startServer() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/api/radar", HTTP_GET, apiRadar);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  MDNS.begin("packet-radar");
  MDNS.addService("http", "tcp", 80);
  serverUp = true;
  Serial.printf("radar: http://packet-radar.local  or  http://%s\n", WiFi.localIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  Serial.printf("\nPacket Radar firmware v%d\n", FW_VERSION);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                       // keep the radio listening all the time
  wm.setTitle("Packet Radar");
  wm.setConnectTimeout(20);
  wm.setConfigPortalBlocking(false);
  digitalWrite(LED_PIN, HIGH);
  if (!wm.autoConnect("Packet-Radar-Setup")) portalOpen = true;
  WiFi.setAutoReconnect(true);
}

void loop() {
  uint32_t now = millis();
  if (portalOpen) {
    wm.process();
    if (WiFi.status() == WL_CONNECTED) portalOpen = false;
  }
  bool up = !portalOpen && WiFi.status() == WL_CONNECTED;
  if (up && !serverUp) startServer();
  if (up && !listening) startListening();
  if (!up && listening) { esp_wifi_set_promiscuous(false); listening = false; }   // starts again after a reconnect
  if (up && listening && memcmp(bssid, WiFi.BSSID(), 6) != 0) {                    // roamed to another access point
    esp_wifi_set_promiscuous(false);
    listening = false;
  }
  if (serverUp) server.handleClient();
  static uint32_t nextRate = 0;
  if ((int32_t)(now - nextRate) >= 0) { nextRate = now + 5000; tickRates(now); }
  // LED: on while setting up, otherwise a flicker with the traffic
  digitalWrite(LED_PIN, portalOpen ? HIGH : (now - lastFrameAt < 40 && (now / 40) % 2));
  // hold BOOT 10 s: forget Wi-Fi
  static uint32_t downAt = 0;
  if (digitalRead(BTN_PIN) == LOW) {
    if (!downAt) downAt = now;
    if (now - downAt > 10000) { wm.resetSettings(); delay(200); ESP.restart(); }
  } else downAt = 0;
  delay(2);
}
