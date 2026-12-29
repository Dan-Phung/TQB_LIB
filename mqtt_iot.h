/*
  mqtt_iot.h - Ket noi WiFi + MQTT cho du an IoT ESP32-S3
  Thu vien can cai: PubSubClient (Nick O'Leary)

  Topic (base = iot/<DEVICE_ID>):
    <base>/status  : "online" / "offline" (retained, co LWT)
    <base>/data    : JSON du lieu cam bien, gui moi MQTT_PUBLISH_MS
    <base>/alert   : JSON su kien khi vuot nguong on, gui ngay khi xay ra
    <base>/cmd     : (nhan) lenh dieu khien tu he thong
                       "threshold:70"  -> doi nguong on = 70 dB
                       "test"          -> loa phat thu am bao
                       "data"          -> gui du lieu ngay lap tuc
                       "led:auto"      -> che do LED tu dong theo trang thai
                       "led:off"       -> tat ca 3 LED
                       "led:test"      -> chay thu 3 LED G -> B -> R
    <base>/ack     : phan hoi sau khi nhan lenh
*/
#pragma once

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <HTTPUpdate.h>
#include <ArduinoOTA.h>

// ===================== CAU HINH (SUA CHO PHU HOP) =====================
#define WIFI_SSID        ""
#define WIFI_PASS        ""
#define WIFI2_SSID       ""        // WiFi du phong mac dinh (co the de trong va cai tu xa qua MQTT)
#define WIFI2_PASS       ""

// --- Server 1: Local (cung mang LAN, TCP cong 1883) ---
#define MQTT_LOCAL_HOST  "192.168.1.116"      // IPv4 LAN cua may chay server local
#define MQTT_LOCAL_PORT  1883
#define MQTT_LOCAL_TLS   0

// --- Server 2: Deploy (Pinggy / Cloud, TLS) ---
#define MQTT_DEPLOY_HOST "aiottqb.cv"
#define MQTT_DEPLOY_PORT 8883
#define MQTT_DEPLOY_TLS  1

#define MQTT_USER        "ESP-Lib-T3-326"
#define MQTT_PASSWORD    "MSZ1RhLP5XfH61NsuSg29EoWajSkSYC"

#define DEVICE_ID        "ESP-Lib-T3-326"     // phai trung khop voi MQTT_USER (hardwareId) theo acl.conf
#define MQTT_PUBLISH_MS  500                  // chu ky gui du lieu (ms)
#define MQTT_RETRY_MS    5000                  // thoi gian thu ket noi lai ban dau (ms)
#define MQTT_RETRY_MAX_MS 30000                // gian cach toi da khi server tat de khong treo man hinh (ms)

#define TOPIC_BASE   "devices/" DEVICE_ID
#define TOPIC_STATUS TOPIC_BASE "/status"
#define TOPIC_DATA   TOPIC_BASE "/telemetry"
#define TOPIC_CMD    TOPIC_BASE "/command"

// ===================== BIEN NOI BO =====================
WiFiClient tcpClient;
WiFiClientSecure tlsClient;
PubSubClient mqtt(tcpClient);

struct MqttEndpoint {
  const char *name;
  const char *host;
  uint16_t port;
  bool useTls;
};
const MqttEndpoint mqttEndpoints[2] = {
  { "LOCAL",  MQTT_LOCAL_HOST,  MQTT_LOCAL_PORT,  MQTT_LOCAL_TLS  != 0 },
  { "DEPLOY", MQTT_DEPLOY_HOST, MQTT_DEPLOY_PORT, MQTT_DEPLOY_TLS != 0 }
};
int activeMqttTarget = 0;   // 0 = thu LOCAL truoc, neu khong duoc tu chuyen sang DEPLOY
int mqttFailCount = 0;

unsigned long lastMqttTry = 0;
unsigned long currentMqttRetryMs = MQTT_RETRY_MS;
unsigned long lastMqttPublish = 0;
bool mqttWasConnected = false;
volatile bool otaPending = false;
char otaUrl[256] = {0};
bool arduinoOtaStarted = false;

// ===== Quan ly 2 WiFi luu trong NVS (Preferences) & chan doan =====
Preferences wifiPrefs;
struct WifiProfile {
  char ssid[33];
  char pass[65];
};
WifiProfile wifiProfiles[2];
int activeWifiSlot = 0;               // 0 = mang 1, 1 = mang 2
int savedActiveSlot = -1;
bool wifiSwitchPending = false;

volatile int wifiLastReason = 0;      // ma ly do ngat ket noi gan nhat (0 = chua co loi)
unsigned long wifiBeginAt = 0;        // thoi diem bat dau thu ket noi
#define WIFI_RETRY_MS 15000           // sau 15s chua ket noi duoc se chuyen sang mang con lai / thu lai

void saveWifiProfile(int slot, const char *ssid, const char *pass) {
  if (slot < 0 || slot > 1 || !ssid || strlen(ssid) == 0) return;
  strlcpy(wifiProfiles[slot].ssid, ssid, sizeof(wifiProfiles[slot].ssid));
  strlcpy(wifiProfiles[slot].pass, pass ? pass : "", sizeof(wifiProfiles[slot].pass));
  wifiPrefs.putString(slot == 0 ? "ssid0" : "ssid1", wifiProfiles[slot].ssid);
  wifiPrefs.putString(slot == 0 ? "pass0" : "pass1", wifiProfiles[slot].pass);
  Serial.printf("[WiFi] Da luu mang %d: \"%s\"\n", slot + 1, wifiProfiles[slot].ssid);
}

void saveActiveWifiSlot(int slot) {
  if (slot < 0 || slot > 1 || slot == savedActiveSlot) return;
  savedActiveSlot = slot;
  wifiPrefs.putInt("active", slot);
}

void loadWifiProfiles() {
  wifiPrefs.begin("wifi_cfg", false);
  String s0 = wifiPrefs.getString("ssid0", "");
  String p0 = wifiPrefs.getString("pass0", "");
  String s1 = wifiPrefs.getString("ssid1", "");
  String p1 = wifiPrefs.getString("pass1", "");
  activeWifiSlot = wifiPrefs.getInt("active", 0);
  if (activeWifiSlot < 0 || activeWifiSlot > 1) activeWifiSlot = 0;
  savedActiveSlot = activeWifiSlot;

  if (s0.length() == 0 && strlen(WIFI_SSID) > 0) {
    saveWifiProfile(0, WIFI_SSID, WIFI_PASS);
  } else {
    strlcpy(wifiProfiles[0].ssid, s0.c_str(), sizeof(wifiProfiles[0].ssid));
    strlcpy(wifiProfiles[0].pass, p0.c_str(), sizeof(wifiProfiles[0].pass));
  }

  if (s1.length() == 0 && strlen(WIFI2_SSID) > 0) {
    saveWifiProfile(1, WIFI2_SSID, WIFI2_PASS);
  } else {
    strlcpy(wifiProfiles[1].ssid, s1.c_str(), sizeof(wifiProfiles[1].ssid));
    strlcpy(wifiProfiles[1].pass, p1.c_str(), sizeof(wifiProfiles[1].pass));
  }

  if (strlen(wifiProfiles[activeWifiSlot].ssid) == 0) {
    activeWifiSlot = 1 - activeWifiSlot;
  }
  Serial.printf("[WiFi] NVS Slot 1: \"%s\" | Slot 2: \"%s\" | Uu tien: Slot %d\n",
                wifiProfiles[0].ssid,
                strlen(wifiProfiles[1].ssid) ? wifiProfiles[1].ssid : "(trong)",
                activeWifiSlot + 1);
}

// ===== Cau hinh Portal WiFi (khi den noi moi chua co mang) =====
#define AP_SETUP_SSID    DEVICE_ID "-SETUP"   // Ten WiFi phat ra de cai dat (khong mat khau)
#define AP_TRIGGER_FAILS 2                    // Sau 2 lan thu (~30s) khong vao duoc WiFi -> bat AP cai dat
WebServer configServer(80);
DNSServer dnsServer;
bool apPortalActive = false;
int wifiFailCycles = 0;

void startApPortal();
void stopApPortal();

void connectWifiSlot(int slot) {
  if (slot < 0 || slot > 1 || strlen(wifiProfiles[slot].ssid) == 0) return;
  activeWifiSlot = slot;
  WiFi.disconnect(false);
  WiFi.begin(wifiProfiles[slot].ssid, wifiProfiles[slot].pass);
  wifiBeginAt = millis();
  Serial.printf("[WiFi] Dang ket noi Slot %d: \"%s\" ...\n", slot + 1, wifiProfiles[slot].ssid);
}

void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    wifiLastReason = info.wifi_sta_disconnected.reason;
    Serial.printf("[WiFi] Khong ket noi duoc / bi ngat (Slot %d), ma ly do = %d\n",
                  activeWifiSlot + 1, wifiLastReason);
  } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    wifiLastReason = 0;
    wifiFailCycles = 0;
    saveActiveWifiSlot(activeWifiSlot);
    Serial.printf("[WiFi] Da ket noi Slot %d (%s), IP = %s\n",
                  activeWifiSlot + 1, wifiProfiles[activeWifiSlot].ssid,
                  WiFi.localIP().toString().c_str());
    if (apPortalActive) stopApPortal();
  }
}

// ===================== PORTAL CAI DAT WIFI (192.168.4.1) =====================
void handlePortalRoot() {
  int n = WiFi.scanNetworks();
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
                "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>Cai dat WiFi " DEVICE_ID "</title>"
                "<style>body{font-family:sans-serif;max-width:420px;margin:20px auto;padding:0 12px}"
                "input,select,button{width:100%;padding:10px;margin:6px 0;box-sizing:border-box;font-size:15px}"
                "button{background:#0066cc;color:#fff;border:0;border-radius:6px;cursor:pointer}"
                ".net{padding:8px;border:1px solid #ddd;margin:4px 0;border-radius:4px;cursor:pointer}</style>"
                "</head><body><h3>Cai dat WiFi - " DEVICE_ID "</h3>"
                "<p><b>Slot 1:</b> " + String(wifiProfiles[0].ssid) +
                "<br><b>Slot 2:</b> " + String(strlen(wifiProfiles[1].ssid) ? wifiProfiles[1].ssid : "(trong)") + "</p>"
                "<form method='POST' action='/save'>"
                "<label>Luu vao:</label>"
                "<select name='slot'><option value='0'>Slot 1 (Chinh)</option>"
                "<option value='1'>Slot 2 (Du phong)</option></select>"
                "<label>Ten WiFi (2.4GHz):</label>"
                "<input id='ssid' name='ssid' required placeholder='Chon ben duoi hoac nhap ten'>"
                "<label>Mat khau WiFi:</label>"
                "<input name='pass' type='password' placeholder='De trong neu WiFi khong mat khau'>"
                "<button type='submit'>Luu &amp; Ket noi</button></form>"
                "<h4>WiFi xung quanh (cham de chon):</h4>";
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    String esc = s;
    esc.replace("'", "\\'");
    html += "<div class='net' onclick=\"document.getElementById('ssid').value='" + esc + "'\">" +
            s + " (" + String(WiFi.RSSI(i)) + " dBm)</div>";
  }
  WiFi.scanDelete();
  html += "</body></html>";
  configServer.send(200, "text/html", html);
}

void handlePortalSave() {
  int slot = configServer.arg("slot").toInt();
  if (slot < 0 || slot > 1) slot = 0;
  String ssid = configServer.arg("ssid");
  String pass = configServer.arg("pass");
  ssid.trim();
  if (ssid.length() == 0) {
    configServer.send(400, "text/plain", "Thieu ten WiFi!");
    return;
  }
  saveWifiProfile(slot, ssid.c_str(), pass.c_str());
  configServer.send(200, "text/html",
                    "<html><meta charset='utf-8'><body><h3>Da luu!</h3>"
                    "<p>ESP32 dang ket noi toi <b>" + ssid + "</b> (Slot " + String(slot + 1) + ")...</p>"
                    "<p>Neu thanh cong, WiFi cai dat nay se tu tat sau vai giay.</p></body></html>");
  activeWifiSlot = slot;
  wifiSwitchPending = true;
}

void startApPortal() {
  if (apPortalActive) return;
  WiFi.disconnect(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SETUP_SSID);
  delay(100);
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", WiFi.softAPIP());   // Captive Portal: tu dong mo trang cai dat tren dien thoai
  configServer.on("/", HTTP_GET, handlePortalRoot);
  configServer.on("/save", HTTP_POST, handlePortalSave);
  configServer.onNotFound(handlePortalRoot);   // bat moi URL kiem tra mang cua Android/iOS/Windows
  configServer.begin();
  apPortalActive = true;
  Serial.printf("[AP] Bat Portal cai dat WiFi: \"%s\" -> mo http://%s\n",
                AP_SETUP_SSID, WiFi.softAPIP().toString().c_str());
}

void stopApPortal() {
  if (!apPortalActive) return;
  dnsServer.stop();
  configServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apPortalActive = false;
  Serial.println("[AP] Da tat Portal cai dat WiFi");
}

// Quet va in danh sach WiFi xung quanh, kiem tra co thay WiFi da luu khong
void wifiScanDebug() {
  Serial.println("[WiFi] Quet WiFi xung quanh (ESP32 chi thay WiFi 2.4GHz)...");
  int n = WiFi.scanNetworks();
  bool found = false;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    bool match0 = (strlen(wifiProfiles[0].ssid) > 0 && s == wifiProfiles[0].ssid);
    bool match1 = (strlen(wifiProfiles[1].ssid) > 0 && s == wifiProfiles[1].ssid);
    if (match0 || match1) found = true;
    Serial.printf("  %2d) %-32s ch%-2d %4d dBm%s\n", i + 1, s.c_str(),
                  WiFi.channel(i), WiFi.RSSI(i),
                  match0 ? "   <-- SLOT 1" : (match1 ? "   <-- SLOT 2" : ""));
  }
  if (n <= 0) Serial.println("[WiFi] Khong thay mang nao (kiem tra anten/vi tri).");
  else if (!found) {
    Serial.printf("[WiFi] KHONG THAY \"%s\" hay \"%s\". Kiem tra bang tan 2.4GHz.\n",
                  wifiProfiles[0].ssid, wifiProfiles[1].ssid);
  }
  WiFi.scanDelete();
}

// Ghi so thuc vao chuoi, NaN -> null (JSON hop le)
static int jsonFloat(char *dst, size_t size, float v, int decimals) {
  if (isnan(v)) return snprintf(dst, size, "null");
  return snprintf(dst, size, "%.*f", decimals, v);
}

// ===================== GUI DU LIEU =====================
void mqttPublishData() {
  if (!mqtt.connected()) return;

  char t[16], h[16], l[16], d[16];
  jsonFloat(t, sizeof(t), shtTemp, 1);
  jsonFloat(h, sizeof(h), shtHum, 1);
  jsonFloat(l, sizeof(l), lux, 1);
  jsonFloat(d, sizeof(d), dustUgm3, 1);

  char payload[448];
  snprintf(payload, sizeof(payload),
           "{\"hardware_id\":\"%s\",\"wifi_rssi\":%d,"
           "\"data\":{\"acoustics\":{\"noise\":%.0f},"
           "\"air_quality\":{\"pm2_5\":%s},"
           "\"environment\":{\"temperature\":%s,\"humidity\":%s,\"lux\":%s}}}",
           DEVICE_ID, WiFi.RSSI(),
           (float)noiseDb,
           d,
           t, h, l);

  bool ok = mqtt.publish(TOPIC_DATA, payload);
  Serial.printf("[MQTT] telemetry %s: %s\n", ok ? "OK" : "FAIL", payload);
}

void mqttPublishAlert() {
  if (!mqtt.connected()) return;
  // ACL chi cho phep ghi vao /telemetry va /status -> gui ngay telemetry khi vuot nguong on
  mqttPublishData();
}

// Tien ich tach gia tri JSON don gian (khong can thu vien ngoai)
static bool extractJsonStr(const char *json, const char *key, char *out, size_t outSize) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '"') return false;
  p++;
  size_t i = 0;
  while (*p && *p != '"' && i < outSize - 1) {
    if (*p == '\\' && *(p + 1)) p++;
    out[i++] = *p++;
  }
  out[i] = '\0';
  return *p == '"';
}

static bool extractJsonInt(const char *json, const char *key, int *out) {
  char pat[32];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '-' && (*p < '0' || *p > '9')) return false;
  *out = atoi(p);
  return true;
}

// ===================== NHAN LENH =====================
void mqttCallback(char *topic, byte *payload, unsigned int length) {
  char msg[320];
  unsigned int n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = '\0';
  Serial.printf("[MQTT] cmd: %s\n", msg);

  char ack[160];
  if (strncmp(msg, "ota:", 4) == 0) {
    const char *url = msg + 4;
    if (strncmp(url, "http://", 7) == 0 || strncmp(url, "https://", 8) == 0) {
      strlcpy(otaUrl, url, sizeof(otaUrl));
      otaPending = true;
      snprintf(ack, sizeof(ack), "{\"cmd\":\"ota\",\"ok\":true}");
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"ota\",\"ok\":false,\"error\":\"invalid url\"}");
    }
  } else if (msg[0] == '{' && (strstr(msg, "\"ota\"") != NULL)) {
    char url[256] = {0};
    if (extractJsonStr(msg, "url", url, sizeof(url)) &&
        (strncmp(url, "http://", 7) == 0 || strncmp(url, "https://", 8) == 0)) {
      strlcpy(otaUrl, url, sizeof(otaUrl));
      otaPending = true;
      snprintf(ack, sizeof(ack), "{\"cmd\":\"ota\",\"ok\":true}");
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"ota\",\"ok\":false,\"error\":\"missing or invalid url\"}");
    }
  } else if (strncmp(msg, "threshold:", 10) == 0) {
    int v = atoi(msg + 10);
    if (v >= 30 && v <= 110) {
      noiseThreshold = v;
      snprintf(ack, sizeof(ack), "{\"cmd\":\"threshold\",\"ok\":true,\"value\":%d}", v);
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"threshold\",\"ok\":false,\"error\":\"range 30-110\"}");
    }
  } else if (strcmp(msg, "test") == 0) {
    testAlertRequest = true;
    snprintf(ack, sizeof(ack), "{\"cmd\":\"test\",\"ok\":true}");
  } else if (strcmp(msg, "data") == 0) {
    mqttPublishData();
    snprintf(ack, sizeof(ack), "{\"cmd\":\"data\",\"ok\":true}");
  } else if (strcmp(msg, "led:auto") == 0) {
    ledMode = 0;
    snprintf(ack, sizeof(ack), "{\"cmd\":\"led\",\"ok\":true,\"mode\":\"auto\"}");
  } else if (strcmp(msg, "led:off") == 0) {
    ledMode = 1;
    snprintf(ack, sizeof(ack), "{\"cmd\":\"led\",\"ok\":true,\"mode\":\"off\"}");
  } else if (strcmp(msg, "led:test") == 0) {
    ledMode = 2;
    snprintf(ack, sizeof(ack), "{\"cmd\":\"led\",\"ok\":true,\"mode\":\"test\"}");
  } else if (strncmp(msg, "wifi1:", 6) == 0 || strncmp(msg, "wifi2:", 6) == 0) {
    int slot = (msg[4] == '2') ? 1 : 0;
    char *ssid = msg + 6;
    char *sep = strchr(ssid, ':');
    if (sep && sep > ssid) {
      *sep = '\0';
      const char *pass = sep + 1;
      saveWifiProfile(slot, ssid, pass);
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi\",\"ok\":true,\"slot\":%d,\"ssid\":\"%s\"}",
               slot + 1, wifiProfiles[slot].ssid);
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi\",\"ok\":false,\"error\":\"format wifi1:ssid:pass\"}");
    }
  } else if (strcmp(msg, "wifi:switch") == 0 || strcmp(msg, "wifi:switch:1") == 0 || strcmp(msg, "wifi:switch:2") == 0) {
    int target = (strlen(msg) >= 13) ? ((msg[12] == '2') ? 1 : 0) : (1 - activeWifiSlot);
    if (strlen(wifiProfiles[target].ssid) > 0) {
      activeWifiSlot = target;
      wifiSwitchPending = true;
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi_switch\",\"ok\":true,\"slot\":%d,\"ssid\":\"%s\"}",
               target + 1, wifiProfiles[target].ssid);
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi_switch\",\"ok\":false,\"error\":\"empty slot\"}");
    }
  } else if (strcmp(msg, "wifi:status") == 0) {
    snprintf(ack, sizeof(ack), "{\"active\":%d,\"s1\":\"%s\",\"s2\":\"%s\"}",
             activeWifiSlot + 1, wifiProfiles[0].ssid, wifiProfiles[1].ssid);
  } else if (msg[0] == '{' && strstr(msg, "\"wifi\"") != NULL) {
    int slotNum = 2;
    extractJsonInt(msg, "slot", &slotNum);
    int slot = (slotNum == 1) ? 0 : 1;
    char ssid[33] = {0}, pass[65] = {0};
    if (extractJsonStr(msg, "ssid", ssid, sizeof(ssid)) && strlen(ssid) > 0) {
      extractJsonStr(msg, "pass", pass, sizeof(pass));
      saveWifiProfile(slot, ssid, pass);
      if (strstr(msg, "\"switch\":true") != NULL) {
        activeWifiSlot = slot;
        wifiSwitchPending = true;
      }
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi\",\"ok\":true,\"slot\":%d,\"ssid\":\"%s\"}",
               slot + 1, wifiProfiles[slot].ssid);
    } else {
      snprintf(ack, sizeof(ack), "{\"cmd\":\"wifi\",\"ok\":false,\"error\":\"missing ssid\"}");
    }
  } else {
    snprintf(ack, sizeof(ack), "{\"cmd\":\"unknown\",\"ok\":false}");
  }
  Serial.printf("[MQTT] ack: %s\n", ack);
}

// ===================== KET NOI =====================
void mqttConnect() {
  const MqttEndpoint &ep = mqttEndpoints[activeMqttTarget];
  mqtt.setClient(ep.useTls ? (Client &)tlsClient : (Client &)tcpClient);
  mqtt.setServer(ep.host, ep.port);

  String clientId = String(DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.printf("[MQTT][%s] Dang ket noi %s:%u (%s) ...\n",
                ep.name, ep.host, ep.port, ep.useTls ? "TLS" : "TCP");

  bool ok;
  if (strlen(MQTT_USER) > 0) {
    ok = mqtt.connect(clientId.c_str(), MQTT_USER, MQTT_PASSWORD, TOPIC_STATUS, 1, true, "offline");
  } else {
    ok = mqtt.connect(clientId.c_str(), NULL, NULL, TOPIC_STATUS, 1, true, "offline");
  }

  if (ok) {
    Serial.printf("[MQTT][%s] Da ket noi!\n", ep.name);
    mqtt.publish(TOPIC_STATUS, "online", true);
    mqtt.subscribe(TOPIC_CMD);
    mqttWasConnected = true;
    mqttFailCount = 0;
    currentMqttRetryMs = MQTT_RETRY_MS;
    lastMqttPublish = 0;   // gui du lieu ngay sau khi ket noi
  } else {
    Serial.printf("[MQTT][%s] That bai, rc=%d -> chuyen sang %s\n",
                  ep.name, mqtt.state(), mqttEndpoints[1 - activeMqttTarget].name);
    activeMqttTarget = 1 - activeMqttTarget;
    mqttFailCount++;
    if (mqttFailCount >= 2) {
      // Chi tang thoi gian cho sau khi da thu ca LOCAL va DEPLOY ma deu that bai
      currentMqttRetryMs = min((unsigned long)MQTT_RETRY_MAX_MS, currentMqttRetryMs * 2);
      mqttFailCount = 0;
    }
  }
}

void mqttSetup() {
  WiFi.mode(WIFI_STA);
  WiFi.onEvent(onWifiEvent);
  WiFi.setAutoReconnect(true);
  loadWifiProfiles();                   // doc 2 mang WiFi da luu trong NVS
  wifiScanDebug();                      // in danh sach WiFi de kiem tra (mat vai giay)
  if (strlen(wifiProfiles[0].ssid) == 0 && strlen(wifiProfiles[1].ssid) == 0) {
    startApPortal();                    // chua luu mang nao -> bat ngay Portal cai dat
  } else {
    connectWifiSlot(activeWifiSlot);
  }

  tlsClient.setInsecure();   // ho tro TLS (mqtts://) qua Pinggy ma khong can Root CA
  tlsClient.setTimeout(2);   // timeout 2 giay de khong lam treo man hinh OLED khi server tat
  tcpClient.setTimeout(2);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(2);  // timeout ngan tranh treo loop() khi mat server
}

// ===================== OTA TU XA (ArduinoOTA + HTTP/HTTPS URL) =====================
void setupArduinoOta() {
  if (arduinoOtaStarted) return;
  ArduinoOTA.setHostname(DEVICE_ID);
  ArduinoOTA.onStart([]() {
    Serial.println("[OTA] Bat dau nap firmware qua ArduinoOTA...");
    mqtt.disconnect();
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\n[OTA] Nap xong! Dang khoi dong lai...");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    static unsigned int lastPct = 999;
    unsigned int pct = total ? (progress * 100U / total) : 0;
    if (pct != lastPct && (pct % 10 == 0 || pct == 100)) {
      lastPct = pct;
      Serial.printf("[OTA] Tien do: %u%%\n", pct);
    }
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA] Loi ArduinoOTA [%u]\n", error);
  });
  ArduinoOTA.begin();
  arduinoOtaStarted = true;
  Serial.printf("[OTA] ArduinoOTA san sang: %s (%s:3232)\n",
                DEVICE_ID, WiFi.localIP().toString().c_str());
}

void performHttpOta(const char *url) {
  Serial.printf("[OTA] Dang tai firmware tu: %s\n", url);
  mqtt.disconnect();
  mqttWasConnected = false;

  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);

  t_httpUpdate_return ret;
  if (strncmp(url, "https://", 8) == 0) {
    WiFiClientSecure otaClient;
    otaClient.setInsecure();
    ret = httpUpdate.update(otaClient, url);
  } else {
    WiFiClient otaClient;
    ret = httpUpdate.update(otaClient, url);
  }

  switch (ret) {
    case HTTP_UPDATE_FAILED:
      Serial.printf("[OTA] That bai (%d): %s\n",
                    httpUpdate.getLastError(),
                    httpUpdate.getLastErrorString().c_str());
      break;
    case HTTP_UPDATE_NO_UPDATES:
      Serial.println("[OTA] Khong co ban cap nhat moi.");
      break;
    case HTTP_UPDATE_OK:
      Serial.println("[OTA] Thanh cong!");
      break;
  }
}

// Goi lien tuc trong loop(): khong chan, tu dong chuyen giua 2 mang WiFi & ket noi lai
void mqttLoop() {
  unsigned long now = millis();

  if (apPortalActive) {
    dnsServer.processNextRequest();
    configServer.handleClient();
  }

  if (wifiSwitchPending) {
    wifiSwitchPending = false;
    mqtt.disconnect();
    mqttWasConnected = false;
    connectWifiSlot(activeWifiSlot);
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    // Neu dang co dien thoai ket noi vao AP de cai WiFi -> tam dung thu ket noi STA de khong bi ngat AP
    if (apPortalActive && WiFi.softAPgetStationNum() > 0) {
      return;
    }
    // Chua co WiFi: sau WIFI_RETRY_MS thu chuyen sang mang du phong (neu co), neu khong thu lai mang hien tai
    if (now - wifiBeginAt >= WIFI_RETRY_MS) {
      wifiFailCycles++;
      if (!apPortalActive && wifiFailCycles >= AP_TRIGGER_FAILS) {
        startApPortal();
      }
      int otherSlot = 1 - activeWifiSlot;
      if (strlen(wifiProfiles[otherSlot].ssid) > 0) {
        Serial.printf("[WiFi] Chuyen sang Slot %d...\n", otherSlot + 1);
        connectWifiSlot(otherSlot);
      } else if (strlen(wifiProfiles[activeWifiSlot].ssid) > 0) {
        Serial.println("[WiFi] Thu ket noi lai...");
        connectWifiSlot(activeWifiSlot);
      } else {
        wifiBeginAt = now;
      }
    }
    return;
  }

  if (!arduinoOtaStarted) {
    setupArduinoOta();
  }
  ArduinoOTA.handle();

  if (otaPending) {
    otaPending = false;
    performHttpOta(otaUrl);
    return;
  }

  if (!mqtt.connected()) {
    if (mqttWasConnected) {
      Serial.println("[MQTT] Mat ket noi");
      mqttWasConnected = false;
      currentMqttRetryMs = MQTT_RETRY_MS;
    }
    if (now - lastMqttTry >= currentMqttRetryMs) {
      lastMqttTry = now;
      mqttConnect();
    }
    return;
  }

  mqtt.loop();

  if (alertEventPending) {
    alertEventPending = false;
    mqttPublishAlert();
  }

  if (now - lastMqttPublish >= MQTT_PUBLISH_MS) {
    lastMqttPublish = now;
    mqttPublishData();
  }
}

// Trang thai de hien thi tren OLED neu can: 0 = mat WiFi, 1 = co WiFi, 2 = co MQTT
int mqttState() {
  if (WiFi.status() != WL_CONNECTED) return 0;
  return mqtt.connected() ? 2 : 1;
}

// Dong chu trang thai ON/OFF hien tren OLED (toi da 21 ky tu)
String netStatusText() {
  int s = mqttState();
  if (s == 2) return "ONLINE";
  if (s == 1) return "OFFLINE: loi MQTT";
  if (apPortalActive) return "Cai WiFi:192.168.4.1";
  switch (wifiLastReason) {
    case 0:   return "Dang noi WiFi...";
    case 201: return "OFF: khong thay WiFi";
    case 2: case 15: case 202: case 204:
              return "OFF: sai mat khau?";
    default:  return "OFF: WiFi loi " + String((int)wifiLastReason);
  }
}
