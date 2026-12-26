// Dick Deck v1, the Rainbow Run wall firmware for the Waveshare ESP32-C6-LCD-1.47 (172 x 320 screen).
//
// What a board does:
//   It shows its own marker, a black and white square code, so one phone photo can tell where every board sits.
//   Boards talk to each other over ESP-NOW, the ESP32 broadcast radio, on channel 1. No router is needed for the show.
//   Any board plugged into the phone by USB becomes the bridge: the phone app sends it lines of text, and the bridge
//   broadcasts them to every board and sends back every board it hears. The bridge also shares its clock, so all
//   boards draw the same frame at the same moment.
//   The Wi-Fi name and password are written onto the board by the flasher page. At start up the board joins Wi-Fi,
//   checks GitHub for a newer firmware, updates itself if there is one, then leaves Wi-Fi and listens on channel 1.
//
// Lines the phone sends to the bridge (one per line):
//   DD PING                              the bridge answers DD BRIDGE <mac> <version>
//   DD MODE <0..2>                       0 marker, 1 spot number, 2 chase across the wall
//   DD MARK <mac> <marker>               give one board a new marker number, 0 to 999
//   DD SPOT <mac> <spot> <cols> <rows>   give one board its spot on the wall, spots count from 1, left to right, then down
//   DD GRID <cols> <rows>                set the wall size on every board
//   DD IDENT <mac>                       flash one board white for two seconds
//   DD UPDATE                            every board joins Wi-Fi and checks for new firmware
// Lines the bridge sends back:
//   DD HELLO <mac> <marker> <spot> <version>   once every few seconds for each board it hears, itself included

#include <Arduino_GFX_Library.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <WiFiClientSecure.h>
#include <esp_mac.h>
#include "aruco4x4.h"

#ifndef DD_BUILD
#define DD_BUILD 0
#endif
#define FW_NAME "Dick Deck"
#define STR2(x) #x
#define STR(x) STR2(x)
#define FW_VERSION STR(DD_BUILD)

// Board pins, from the Waveshare ESP32-C6-LCD-1.47 schematic
#define PIN_LCD_MOSI 6
#define PIN_LCD_SCK 7
#define PIN_LCD_CS 14
#define PIN_LCD_DC 15
#define PIN_LCD_RST 21
#define PIN_LCD_BL 22
#define PIN_RGB 8
#define W 172
#define H 320

#define C_WHITE 0xFFFF
#define C_BLACK 0x0000
#define C_GREY 0x7BEF
#define SHOW_CHANNEL 1
#define OTA_BASE "https://raw.githubusercontent.com/sudosilo/rainbow-run/main/deck/fw/"

Arduino_DataBus *bus = new Arduino_ESP32SPI(PIN_LCD_DC, PIN_LCD_CS, PIN_LCD_SCK, PIN_LCD_MOSI, GFX_NOT_DEFINED);
Arduino_GFX *panel = new Arduino_ST7789(bus, PIN_LCD_RST, 0, true, W, H, 34, 0, 34, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(W, H, panel);
Preferences prefs;

// ---------- board state ----------
uint8_t myMac[6];
uint16_t marker = 0;
uint16_t spot = 0;
uint8_t cols = 1, rows = 1;
uint8_t mode = 0;
bool isBridge = false;
int32_t clockOffset = 0;
bool clockLocked = false;
uint32_t identUntil = 0;
bool dirty = true;
uint32_t nextHello = 0, nextClock = 0;
bool wifiTrying = false;
uint32_t wifiDeadline = 0;
bool otaWanted = true;

// ---------- radio packets ----------
enum : uint8_t { P_CLOCK = 1, P_HELLO = 2, P_MARK = 3, P_SPOT = 4, P_MODE = 5, P_UPDATE = 6, P_GRID = 7, P_IDENT = 8 };
struct __attribute__((packed)) Pkt {
  char magic[2];
  uint8_t type;
  uint8_t mac[6];
  uint16_t a, b;
  uint8_t c, d;
  uint32_t t;
};
static const uint8_t BCAST[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
QueueHandle_t rxq;

// Declared up front, so the Arduino builder never places its own declarations above the types.
uint32_t nowShared() { return millis() + clockOffset; }
void startWifi();
void drawMessage(const String &a, const String &b);
void apply(const Pkt &p);
void sendPkt(Pkt &p);

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Pkt) || data[0] != 'D' || data[1] != 'D') return;
  Pkt p;
  memcpy(&p, data, sizeof(Pkt));
  if (p.type == P_CLOCK) p.t += 1;  // about a millisecond in the air
  xQueueSend(rxq, &p, 0);
}

void sendPkt(Pkt &p) {
  p.magic[0] = 'D';
  p.magic[1] = 'D';
  esp_now_send(BCAST, (uint8_t *)&p, sizeof(Pkt));
}

bool forMe(const uint8_t *mac) { return memcmp(mac, myMac, 6) == 0; }

String macText(const uint8_t *m) {
  char s[18];
  snprintf(s, sizeof(s), "%02X%02X%02X%02X%02X%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(s);
}
bool parseMac(const String &s, uint8_t *m) {
  if (s.length() != 12) return false;
  for (int i = 0; i < 6; i++) m[i] = strtoul(s.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
  return true;
}

// Applies a command to this board, whether it came over the radio or from the phone.
void apply(const Pkt &p) {
  switch (p.type) {
    case P_MARK:
      if (forMe(p.mac)) { marker = p.a % 1000; prefs.putUShort("marker", marker); dirty = true; }
      break;
    case P_SPOT:
      if (forMe(p.mac)) { spot = p.a; cols = max(1, (int)p.c); rows = max(1, (int)p.d); prefs.putUShort("spot", spot); prefs.putUChar("cols", cols); prefs.putUChar("rows", rows); dirty = true; }
      break;
    case P_GRID:
      cols = max(1, (int)p.c); rows = max(1, (int)p.d); prefs.putUChar("cols", cols); prefs.putUChar("rows", rows); dirty = true;
      break;
    case P_MODE:
      mode = p.c % 3; dirty = true;
      break;
    case P_IDENT:
      if (forMe(p.mac)) { identUntil = millis() + 2000; dirty = true; }
      break;
    case P_UPDATE:
      otaWanted = true; startWifi();
      break;
  }
}

// ---------- Wi-Fi and updates ----------
void showChannel() {
  esp_wifi_set_channel(SHOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
}
void startWifi() {
  String ssid = prefs.getString("ssid", "");
  if (!ssid.length()) { otaWanted = false; return; }
  WiFi.begin(ssid.c_str(), prefs.getString("pass", "").c_str());
  wifiTrying = true;
  wifiDeadline = millis() + 12000;
}
void leaveWifi() {
  WiFi.disconnect(false, false);
  wifiTrying = false;
  showChannel();
}
// Checks GitHub for a newer build and installs it. The board restarts after an update.
// The download uses an unchecked TLS connection for now; the firmware file comes straight from the repo.
void checkUpdate() {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  int latest = -1;
  if (http.begin(client, OTA_BASE "version.txt")) {
    if (http.GET() == 200) latest = http.getString().toInt();
    http.end();
  }
  if (latest > DD_BUILD) {
    drawMessage("Updating", String("to build ") + latest);
    httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    httpUpdate.update(client, OTA_BASE "dick-deck-ota.bin");
    drawMessage("Update failed", "staying on " FW_VERSION);
    delay(1500);
  }
}
void wifiTick() {
  if (!wifiTrying) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (otaWanted) { otaWanted = false; checkUpdate(); }
    leaveWifi();
    dirty = true;
  } else if ((int32_t)(millis() - wifiDeadline) > 0) {
    otaWanted = false;
    leaveWifi();
    dirty = true;
  }
}

// ---------- Improv Wi-Fi over USB, used by the flasher page to hand over the Wi-Fi name and password ----------
enum : uint8_t { IMP_STATE = 1, IMP_ERROR = 2, IMP_RPC = 3, IMP_RESULT = 4 };
uint8_t impState = 0x02;  // ready
void impSend(uint8_t type, const uint8_t *data, uint8_t len) {
  uint8_t buf[128];
  memcpy(buf, "IMPROV", 6);
  buf[6] = 1; buf[7] = type; buf[8] = len;
  memcpy(buf + 9, data, len);
  uint8_t sum = 0;
  for (int i = 0; i < 9 + len; i++) sum += buf[i];
  buf[9 + len] = sum;
  Serial.write(buf, 10 + len);
  Serial.write('\n');
}
void impSendState(uint8_t s) { impState = s; impSend(IMP_STATE, &s, 1); }
void impSendError(uint8_t e) { impSend(IMP_ERROR, &e, 1); }
void impSendResult(uint8_t cmd, const String *strs, int n) {
  uint8_t d[120]; int k = 2;
  for (int i = 0; i < n; i++) {
    uint8_t l = min((int)strs[i].length(), 40);
    if (k + 1 + l > 118) break;
    d[k++] = l; memcpy(d + k, strs[i].c_str(), l); k += l;
  }
  d[0] = cmd; d[1] = k - 2;
  impSend(IMP_RESULT, d, k);
}
void impHandle(const uint8_t *data, uint8_t len) {
  if (len < 2) { impSendError(0x01); return; }
  uint8_t cmd = data[0];
  if (cmd == 0x01) {  // Wi-Fi settings
    uint8_t sl = data[2];
    String ssid((const char *)data + 3, sl);
    uint8_t pl = data[3 + sl];
    String pass((const char *)data + 4 + sl, pl);
    impSendState(0x03);  // provisioning
    drawMessage("Joining Wi-Fi", ssid);
    WiFi.begin(ssid.c_str(), pass.c_str());
    uint32_t until = millis() + 15000;
    while (WiFi.status() != WL_CONNECTED && (int32_t)(millis() - until) < 0) delay(100);
    if (WiFi.status() == WL_CONNECTED) {
      prefs.putString("ssid", ssid);
      prefs.putString("pass", pass);
      impSendState(0x04);  // provisioned
      impSendResult(0x01, NULL, 0);
      leaveWifi();
      drawMessage("Wi-Fi saved", ssid);
      delay(1200);
    } else {
      impSendError(0x03);  // unable to connect
      impSendState(0x02);
      leaveWifi();
      drawMessage("Wi-Fi failed", "check the password");
      delay(1500);
    }
    dirty = true;
  } else if (cmd == 0x02) {  // current state
    impSendState(prefs.getString("ssid", "").length() ? 0x04 : 0x02);
    if (impState == 0x04) impSendResult(0x02, NULL, 0);
  } else if (cmd == 0x03) {  // device info
    String s[4] = { FW_NAME, FW_VERSION, "ESP32-C6", "Dick Deck " + macText(myMac).substring(6) };
    impSendResult(0x03, s, 4);
  } else if (cmd == 0x04) {  // nearby networks
    int n = WiFi.scanNetworks();
    for (int i = 0; i < n && i < 20; i++) {
      String s[3] = { WiFi.SSID(i), String(WiFi.RSSI(i)), WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "NO" : "YES" };
      impSendResult(0x04, s, 3);
    }
    impSendResult(0x04, NULL, 0);
    WiFi.scanDelete();
    showChannel();
  } else {
    impSendError(0x02);
  }
}

// ---------- USB serial: Improv packets and the phone's DD lines share one port ----------
uint8_t ibuf[160]; int ilen = 0;
String line;
void handleLine(String s) {
  s.trim();
  if (!s.startsWith("DD ")) return;
  isBridge = true;
  int sp1 = s.indexOf(' ', 3);
  String cmd = s.substring(3, sp1 < 0 ? s.length() : sp1);
  String rest = sp1 < 0 ? "" : s.substring(sp1 + 1);
  String a[4]; int n = 0;
  while (rest.length() && n < 4) { int k = rest.indexOf(' '); a[n++] = k < 0 ? rest : rest.substring(0, k); rest = k < 0 ? "" : rest.substring(k + 1); }
  Pkt p = {};
  if (cmd == "PING") { Serial.printf("DD BRIDGE %s %s\n", macText(myMac).c_str(), FW_VERSION); return; }
  else if (cmd == "MODE" && n >= 1) { p.type = P_MODE; p.c = a[0].toInt(); }
  else if (cmd == "MARK" && n >= 2 && parseMac(a[0], p.mac)) { p.type = P_MARK; p.a = a[1].toInt(); }
  else if (cmd == "SPOT" && n >= 4 && parseMac(a[0], p.mac)) { p.type = P_SPOT; p.a = a[1].toInt(); p.c = a[2].toInt(); p.d = a[3].toInt(); }
  else if (cmd == "GRID" && n >= 2) { p.type = P_GRID; p.c = a[0].toInt(); p.d = a[1].toInt(); }
  else if (cmd == "IDENT" && n >= 1 && parseMac(a[0], p.mac)) { p.type = P_IDENT; }
  else if (cmd == "UPDATE") { p.type = P_UPDATE; }
  else return;
  sendPkt(p);
  apply(p);
}
void serialTick() {
  while (Serial.available()) {
    uint8_t ch = Serial.read();
    if (ilen > 0 || (ch == 'I' && line.length() == 0)) {
      if (ilen < 6 && ch != (uint8_t) "IMPROV"[ilen]) {  // not an Improv packet after all
        for (int i = 0; i < ilen; i++) line += (char)ibuf[i];
        ilen = 0;
      } else {
        ibuf[ilen++] = ch;
        if (ilen >= 9 && ilen == 10 + ibuf[8]) {
          uint8_t sum = 0;
          for (int i = 0; i < ilen - 1; i++) sum += ibuf[i];
          if (sum == ibuf[ilen - 1] && ibuf[7] == IMP_RPC) impHandle(ibuf + 9, ibuf[8]);
          ilen = 0;
        } else if (ilen >= (int)sizeof(ibuf)) ilen = 0;
        continue;
      }
    }
    if (ch == '\n') { handleLine(line); line = ""; }
    else if (ch != '\r' && line.length() < 120) line += (char)ch;
  }
}

// ---------- drawing ----------
uint16_t hue565(float h) {
  h -= floorf(h);
  float r = fabsf(h * 6 - 3) - 1, g = 2 - fabsf(h * 6 - 2), b = 2 - fabsf(h * 6 - 4);
  r = constrain(r, 0.f, 1.f); g = constrain(g, 0.f, 1.f); b = constrain(b, 0.f, 1.f);
  return gfx->color565(r * 255, g * 255, b * 255);
}
void centerText(const String &s, int y, int size, uint16_t col) {
  gfx->setTextSize(size);
  gfx->setTextColor(col);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(s.c_str(), 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor((W - (int)w) / 2, y);
  gfx->print(s);
}
void drawMessage(const String &a, const String &b) {
  gfx->fillScreen(C_WHITE);
  centerText(a, 130, 2, C_BLACK);
  centerText(b, 160, 1, C_BLACK);
  gfx->flush();
}
// The marker fills the width: a white quiet zone, a black border and the 4 by 4 code inside.
void drawMarker() {
  gfx->fillScreen(C_WHITE);
  const int cell = 21, x0 = (W - cell * 8) / 2 + cell, y0 = 34 + cell;
  uint16_t code = pgm_read_word(&ARUCO_4X4_1000[marker % 1000]);
  gfx->fillRect(x0, y0, cell * 6, cell * 6, C_BLACK);
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 4; c++)
      if (code & (1 << (15 - (r * 4 + c)))) gfx->fillRect(x0 + cell * (c + 1), y0 + cell * (r + 1), cell, cell, C_WHITE);
  centerText(String(marker), 236, 4, C_BLACK);
  centerText(spot ? "spot " + String(spot) + " of " + String(cols * rows) : "no spot yet", 284, 1, C_GREY);
  centerText(String(isBridge ? "bridge  " : "") + "build " FW_VERSION, 300, 1, C_GREY);
}
void drawSpot() {
  int s = max(1, (int)spot) - 1;
  gfx->fillScreen(hue565((s % cols) / (float)max(1, (int)cols) * 0.8f + (s / cols) * 0.13f));
  centerText(spot ? String(spot) : "?", 120, 8, C_WHITE);
  centerText("row " + String(s / cols + 1) + "  col " + String(s % cols + 1), 210, 2, C_WHITE);
}
// A rainbow band sweeps across the whole wall, one board width per half second, on the shared clock.
void drawChase() {
  int s = max(1, (int)spot) - 1, c = s % cols, r = s / cols;
  float t = nowShared() / 1000.f, span = cols + 1.f;
  float p = fmodf(t * 2.f, span) - 0.5f;
  gfx->fillScreen(gfx->color565(238, 243, 245));
  float bw = 0.6f, x = (p - c) * W;
  int bx = (int)(x - bw * W / 2);
  gfx->fillRect(bx, 0, (int)(bw * W), H, hue565(t * 0.1f + r * 0.2f));
  centerText(String(spot), 290, 2, C_GREY);
}
void render() {
  if (identUntil && (int32_t)(millis() - identUntil) < 0) { gfx->fillScreen(C_WHITE); gfx->flush(); return; }
  if (identUntil) { identUntil = 0; dirty = true; }
  if (mode == 2) { drawChase(); gfx->flush(); return; }
  if (!dirty) return;
  dirty = false;
  if (mode == 1) drawSpot(); else drawMarker();
  gfx->flush();
}

// ---------- start up ----------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LCD_BL, OUTPUT);
  analogWrite(PIN_LCD_BL, 255);
  rgbLedWrite(PIN_RGB, 0, 0, 0);
  gfx->begin(40000000);
  prefs.begin("deck", false);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  esp_read_mac(myMac, ESP_MAC_WIFI_STA);
  uint32_t h = 2166136261u;
  for (int i = 0; i < 6; i++) h = (h ^ myMac[i]) * 16777619u;
  marker = prefs.getUShort("marker", h % 1000);
  spot = prefs.getUShort("spot", 0);
  cols = prefs.getUChar("cols", 1);
  rows = prefs.getUChar("rows", 1);

  rxq = xQueueCreate(64, sizeof(Pkt));
  showChannel();
  esp_now_init();
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 0;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  startWifi();
  nextHello = millis() + (esp_random() % 3000);
}

void loop() {
  serialTick();
  wifiTick();
  Pkt p;
  while (xQueueReceive(rxq, &p, 0) == pdTRUE) {
    if (p.type == P_CLOCK) {
      if (isBridge) continue;
      int32_t want = (int32_t)(p.t - millis());
      if (!clockLocked) { clockOffset = want; clockLocked = true; }
      else clockOffset += (want - clockOffset) / 8;
    } else if (p.type == P_HELLO) {
      if (isBridge) Serial.printf("DD HELLO %s %u %u %u\n", macText(p.mac).c_str(), p.a, p.b, (unsigned)p.c | ((unsigned)p.d << 8));
    } else {
      apply(p);
    }
  }
  uint32_t now = millis();
  if (isBridge && (int32_t)(now - nextClock) >= 0) {
    Pkt c = {}; c.type = P_CLOCK; c.t = nowShared(); sendPkt(c);
    nextClock = now + 200;
  }
  if ((int32_t)(now - nextHello) >= 0 && !wifiTrying) {
    Pkt hp = {}; hp.type = P_HELLO; memcpy(hp.mac, myMac, 6); hp.a = marker; hp.b = spot; hp.c = DD_BUILD & 0xff; hp.d = (DD_BUILD >> 8) & 0xff;
    sendPkt(hp);
    if (isBridge) Serial.printf("DD HELLO %s %u %u %u\n", macText(myMac).c_str(), marker, spot, (unsigned)DD_BUILD);
    nextHello = now + 3000 + (esp_random() % 2000);
  }
  render();
  delay(mode == 2 ? 1 : 5);
}
