// ============================================================
// Router Resetter на ESP8266 (Wemos D1 mini)
// Ребут роутера по потере интернета (ping) или Wi-Fi (>10 мин)
// MQTT: WQTT (m2.wqtt.ru:13887), префикс village, clientId routerreset
// ============================================================
//
// !!! ПЕРЕД ПРОШИВКОЙ ЗАПОЛНИТЕ БЛОК "ПЕРСОНАЛЬНЫЕ НАСТРОЙКИ" !!!
//     - mqttUser, mqttPass — логин/пароль от MQTT-брокера
//     - при необходимости измените mqttServer, mqttPort, mqttClientId
//     - при необходимости измените topicState/topicEvent/topicCmd
//     - при необходимости измените ntpOffsetSec (часовой пояс)
//
// ------------------------------------------------------------
// ПЕРВИЧНАЯ НАСТРОЙКА WI-FI
// ------------------------------------------------------------
// При первом запуске (или если в EEPROM нет SSID/пароля) устройство
// автоматически переходит в режим настройки:
//
//   1. ESP8266 поднимает точку доступа Wi-Fi:
//        SSID: RouterResetter-Config   (без пароля)
//   2. Подключитесь к этой сети с телефона или компьютера.
//   3. Откройте в браузере адрес: http://192.168.4.1
//   4. В открывшейся форме введите:
//        - Имя сети (SSID) вашего Wi-Fi
//        - Пароль от Wi-Fi
//   5. Нажмите «Сохранить и перезагрузить».
//   6. Плата перезагрузится и подключится к указанной сети.
//
// Чтобы заново войти в режим настройки (например, сменить Wi-Fi):
//   - Зажмите кнопку на D2 (замыкание на GND) и подайте питание
//     (или нажмите RESET при зажатой кнопке).
//   - Отпустите кнопку после старта — плата снова поднимет AP
//     RouterResetter-Config.
//   - Далее повторите шаги 2–6.
//
// Во время режима настройки жёлтый (синий) светодиод на D6 мигает.
// Все остальные светодиоды погашены.
//
// ------------------------------------------------------------
// ЛОГИКА РАБОТЫ
// ------------------------------------------------------------
//  - Пингует 3 адреса каждые 10 секунд. 4 неудачи подряд → сброс роутера.
//  - Нет Wi-Fi > 10 минут → сброс роутера.
//  - После сброса: питание выключено 30 с, затем пауза 180 с на загрузку.
//  - MQTT: state (retained) + event (non-retained), команды в cmd.
//  - Интервал публикации state: 10 / 60 / 300 с (команда в cmd).
//  - Ping-адреса меняются через cmd (JSON), хранятся в EEPROM.
//  - Счётчик сбросов, время и причина последнего сброса — в EEPROM.
//  - Команда clear_count обнуляет только reset_count_total.
//
// ------------------------------------------------------------
// НАЗНАЧЕНИЕ GPIO (Wemos D1 mini)
// ------------------------------------------------------------
//  D1  — реле (NC-подключение): HIGH → катушка под напряжением →
//        NC разомкнут → роутер обесточен
//  D2  — кнопка принудительной настройки Wi-Fi
//        (замыкание на GND, INPUT_PULLUP)
//  D5  — красный светодиод: идёт сброс (питание роутера отключено),
//        активный LOW
//  D6  — жёлтый (синий) светодиод: ожидание загрузки роутера /
//        мигает в режиме AP, активный LOW
//  D7  — зелёный светодиод: пинг в норме, активный LOW
//
// Светодиоды (активный LOW):
//  Красный (D5)  — идёт сброс (питание роутера отключено)
//  Жёлтый  (D6)  — ожидание загрузки роутера / мигает в режиме AP
//  Зелёный (D7)  — пинг в норме
//  Все погашены  — нет Wi-Fi, идут попытки подключения
// ============================================================

#include <ESP8266WiFi.h>
#include <ESP8266Ping.h>
#include <ESP8266WebServer.h>
#include <EEPROM.h>
#include <PubSubClient.h>
#include <time.h>

// ========== ПЕРСОНАЛЬНЫЕ НАСТРОЙКИ (ЗАПОЛНИТЬ!) ==========
const char* mqttServer   = "m2.wqtt.ru";      // адрес MQTT-брокера
const int   mqttPort     = 13887;             // порт брокера (plain TCP)
const char* mqttUser     = "ВАШ_ЛОГИН";       // ← логин от брокера
const char* mqttPass     = "ВАШ_ПАРОЛЬ";      // ← пароль от брокера
const char* mqttClientId = "routerreset";     // уникальный ID клиента

const char* topicState = "village/routerreset/state";  // ← при необходимости изменить
const char* topicEvent = "village/routerreset/event";  // ← при необходимости изменить
const char* topicCmd   = "village/routerreset/cmd";    // ← при необходимости изменить

// Часовой пояс для NTP (в секундах). Примеры: Москва 3*3600, Новосибирск 7*3600
const long  ntpOffsetSec = 7 * 3600;          // ← при необходимости изменить

// ========== НАСТРОЙКИ ==========
const int relayPin = D1;   // Реле (NC-подключение)
const int ledDown  = D5;   // Красный
const int ledWait  = D6;   // Жёлтый (Синий)
const int ledPing  = D7;   // Зелёный
const int btnPin   = D2;   // Кнопка настройки (замыкание на GND)

// EEPROM (карта на 128 байт)
#define EEPROM_SIZE        128
#define ADDR_SSID          0    // 32 байта
#define ADDR_PASS          32   // 32 байта
#define ADDR_RESET_COUNT   64   // 4 байта
#define ADDR_LAST_RESET_TS 68   // 4 байта
#define ADDR_INTERVAL      72   // 4 байта
#define ADDR_PING1         76   // 16 байт
#define ADDR_PING2         92   // 16 байт
#define ADDR_PING3         108  // 16 байт
#define ADDR_RESET_REASON  124  // 1 байт

// Время (мс)
#define SECOND 1000UL
#define MINUTE 60000UL
unsigned long pingPeriod        = 10 * SECOND;
unsigned long maxPingFails      = 4;
unsigned long powerDownTime     = 30 * SECOND;
unsigned long waitAfterPowerUp  = 180 * SECOND;
unsigned long rebootDelay       = 24UL * 60 * 60 * 1000;

// Ping-адреса (значения по умолчанию, если в EEPROM пусто)
char pingHost1[16] = "8.8.8.8";
char pingHost2[16] = "77.88.8.8";
char pingHost3[16] = "1.1.1.1";

// Интервалы публикации state
const unsigned long INTERVAL_FAST = 10 * SECOND;
const unsigned long INTERVAL_MED  = 60 * SECOND;
const unsigned long INTERVAL_SLOW = 300 * SECOND;
unsigned long publishInterval = INTERVAL_FAST;

// Коды причин сброса
enum ResetReason : uint8_t {
  REASON_NONE         = 0,
  REASON_PING_TIMEOUT = 1,
  REASON_WIFI_LOST    = 2,
  REASON_MANUAL       = 3
};

// ========== ГЛОБАЛЬНЫЕ ==========
ESP8266WebServer server(80);
String savedSSID = "";
String savedPass = "";
bool configMode = false;

unsigned long lastPingTime = 0;
unsigned long lastStateChange = 0;
unsigned long wifiLostAt = 0;
unsigned long powerRestoredAt = 0;
unsigned long bootTime = 0;
int pingFailCount = 0;
bool relayPowered = true;
bool isResetting = false;

unsigned long lastBlink = 0;
bool blinkState = false;

unsigned long lastResetTs = 0;
unsigned long resetCountTotal = 0;
uint8_t lastResetReasonCode = REASON_NONE;
bool pendingReasonPublish = false;

String lastFailedTargets = "";

WiFiClient espClient;
PubSubClient mqtt(espClient);
unsigned long lastMqttAttempt = 0;
unsigned long lastPublish = 0;
String lastPublishedState = "";

// ========== РЕЛЕ (NC) ==========
void relayOn() {
  digitalWrite(relayPin, HIGH);
  relayPowered = false;
}

void relayOff() {
  digitalWrite(relayPin, LOW);
  relayPowered = true;
}

// ========== СВЕТОДИОДЫ (активный LOW) ==========
void setLeds(bool down, bool wait, bool pingOk) {
  digitalWrite(ledDown, down ? LOW : HIGH);
  digitalWrite(ledWait, wait ? LOW : HIGH);
  digitalWrite(ledPing, pingOk ? LOW : HIGH);
}

// ========== EEPROM ==========
void loadCredentials() {
  EEPROM.begin(EEPROM_SIZE);
  char ssidBuf[33] = {0};
  char passBuf[33] = {0};
  for (int i = 0; i < 32; i++) ssidBuf[i] = EEPROM.read(ADDR_SSID + i);
  for (int i = 0; i < 32; i++) passBuf[i] = EEPROM.read(ADDR_PASS + i);
  savedSSID = String(ssidBuf);
  savedPass = String(passBuf);
  EEPROM.end();
  Serial.print("Loaded SSID: ["); Serial.print(savedSSID); Serial.println("]");
}

void saveCredentials(String ssid, String pass) {
  EEPROM.begin(EEPROM_SIZE);
  for (int i = 0; i < 32; i++) EEPROM.write(ADDR_SSID + i, i < (int)ssid.length() ? ssid[i] : 0);
  for (int i = 0; i < 32; i++) EEPROM.write(ADDR_PASS + i, i < (int)pass.length() ? pass[i] : 0);
  EEPROM.commit();
  EEPROM.end();
}

void loadResetStats() {
  EEPROM.begin(EEPROM_SIZE);
  unsigned long rc, ts;
  EEPROM.get(ADDR_RESET_COUNT, rc);
  EEPROM.get(ADDR_LAST_RESET_TS, ts);
  uint8_t reason = EEPROM.read(ADDR_RESET_REASON);
  EEPROM.end();
  resetCountTotal = (rc == 0xFFFFFFFF) ? 0 : rc;
  lastResetTs     = (ts == 0xFFFFFFFF) ? 0 : ts;
  lastResetReasonCode = (reason <= 3) ? reason : REASON_NONE;
}

void saveResetStats() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_RESET_COUNT, resetCountTotal);
  EEPROM.put(ADDR_LAST_RESET_TS, lastResetTs);
  EEPROM.write(ADDR_RESET_REASON, lastResetReasonCode);
  EEPROM.commit();
  EEPROM.end();
}

void loadInterval() {
  EEPROM.begin(EEPROM_SIZE);
  unsigned long v;
  EEPROM.get(ADDR_INTERVAL, v);
  EEPROM.end();
  if (v == INTERVAL_FAST || v == INTERVAL_MED || v == INTERVAL_SLOW) {
    publishInterval = v;
  } else {
    publishInterval = INTERVAL_FAST;
  }
}

void saveInterval() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_INTERVAL, publishInterval);
  EEPROM.commit();
  EEPROM.end();
}

void loadPingHosts() {
  EEPROM.begin(EEPROM_SIZE);
  char buf[16];
  EEPROM.get(ADDR_PING1, buf);
  if (buf[0] != 0 && buf[0] != (char)0xFF) { buf[15] = 0; strncpy(pingHost1, buf, 15); }
  EEPROM.get(ADDR_PING2, buf);
  if (buf[0] != 0 && buf[0] != (char)0xFF) { buf[15] = 0; strncpy(pingHost2, buf, 15); }
  EEPROM.get(ADDR_PING3, buf);
  if (buf[0] != 0 && buf[0] != (char)0xFF) { buf[15] = 0; strncpy(pingHost3, buf, 15); }
  EEPROM.end();
}

void savePingHosts() {
  EEPROM.begin(EEPROM_SIZE);
  char buf[16];
  memset(buf, 0, 16); strncpy(buf, pingHost1, 15); EEPROM.put(ADDR_PING1, buf);
  memset(buf, 0, 16); strncpy(buf, pingHost2, 15); EEPROM.put(ADDR_PING2, buf);
  memset(buf, 0, 16); strncpy(buf, pingHost3, 15); EEPROM.put(ADDR_PING3, buf);
  EEPROM.commit();
  EEPROM.end();
}

// ========== ВЕБ-СЕРВЕР (режим настройки) ==========
void handleRoot() {
  String html = R"rawliteral(
<!DOCTYPE html><html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Router Resetter — Настройка</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;
min-height:100vh;display:flex;align-items:center;justify-content:center;
background:linear-gradient(135deg,#1e3c72 0%,#2a5298 100%);padding:20px}
.card{background:#fff;border-radius:20px;box-shadow:0 20px 50px rgba(0,0,0,.3);
padding:40px 32px;width:100%;max-width:420px}
.icon{text-align:center;font-size:48px;margin-bottom:12px}
h1{text-align:center;font-size:22px;color:#1e3c72;margin-bottom:6px}
.subtitle{text-align:center;color:#888;font-size:13px;margin-bottom:28px}
label{display:block;font-size:13px;font-weight:600;color:#444;margin-bottom:6px}
input{width:100%;padding:14px 16px;font-size:15px;border:2px solid #e0e0e0;
border-radius:12px;margin-bottom:18px;outline:none}
input:focus{border-color:#2a5298;box-shadow:0 0 0 4px rgba(42,82,152,.15)}
button{width:100%;padding:16px;font-size:16px;font-weight:700;color:#fff;
background:linear-gradient(135deg,#1e3c72,#2a5298);border:none;border-radius:12px;cursor:pointer}
.footer{text-align:center;color:#aaa;font-size:11px;margin-top:24px}
</style></head><body>
<div class="card"><div class="icon">📶</div>
<h1>Router Resetter</h1>
<p class="subtitle">Настройка подключения к Wi-Fi</p>
<form action="/save" method="POST">
<label for="ssid">Имя сети (SSID)</label>
<input id="ssid" name="ssid" placeholder="MyHomeWiFi" value=")rawliteral" + savedSSID + R"rawliteral(" required>
<label for="pass">Пароль</label>
<input id="pass" name="pass" type="password" placeholder="Пароль от Wi-Fi" required>
<button type="submit">Сохранить и перезагрузить</button>
</form>
<div class="footer">ESP8266 · Router Resetter</div></div></body></html>
)rawliteral";
  server.send(200, "text/html; charset=utf-8", html);
}

void handleSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  if (ssid.length() == 0) {
    server.send(400, "text/html; charset=utf-8",
      "<html><body style='font-family:sans-serif;text-align:center;padding:40px'>"
      "<h2 style='color:#c0392b'>SSID не может быть пустым</h2>"
      "<a href='/' style='color:#2a5298'>← Назад</a></body></html>");
    return;
  }
  saveCredentials(ssid, pass);
  server.send(200, "text/html; charset=utf-8",
    "<html><body style='font-family:sans-serif;text-align:center;padding:40px'>"
    "<h2 style='color:#11998e'>Настройки сохранены</h2>"
    "<p>Плата перезагружается...</p></body></html>");
  delay(1500);
  ESP.restart();
}

void startConfigMode() {
  configMode = true;
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP("RouterResetter-Config");
  Serial.print("SoftAP result: "); Serial.println(apOk ? "OK" : "FAILED");
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());
  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.begin();
  setLeds(false, false, false);
  lastBlink = millis();
  blinkState = false;
}

// ========== PING ==========
bool isValidIPv4(const String& s) {
  if (s.length() == 0 || s.length() > 15) return false;
  int dots = 0, num = 0, digits = 0;
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '.') {
      if (digits == 0 || num > 255) return false;
      dots++; num = 0; digits = 0;
    } else if (c >= '0' && c <= '9') {
      num = num * 10 + (c - '0');
      digits++;
      if (digits > 3 || num > 255) return false;
    } else {
      return false;
    }
  }
  return (dots == 3 && digits > 0 && num <= 255);
}

String pingFailedTargets() {
  String failed = "";
  if (!Ping.ping(pingHost1, 1)) failed += String(pingHost1) + "; ";
  if (!Ping.ping(pingHost2, 1)) failed += String(pingHost2) + "; ";
  if (!Ping.ping(pingHost3, 1)) failed += String(pingHost3) + "; ";
  if (failed.length() > 0) failed.remove(failed.length() - 2);
  return failed;
}

// ========== MQTT ==========
String getCurrentState() {
  if (configMode) return "CONFIG_MODE";
  if (isResetting) return "RESETTING";
  if (relayPowered && powerRestoredAt != 0 &&
      (millis() - powerRestoredAt < waitAfterPowerUp)) return "WAITING_BOOT";
  if (WiFi.status() != WL_CONNECTED) return "WIFI_LOST";
  if (pingFailCount > 0) return "PING_FAIL";
  return "PING_OK";
}

const char* reasonToString(uint8_t code) {
  switch (code) {
    case REASON_PING_TIMEOUT: return "PING_TIMEOUT";
    case REASON_WIFI_LOST:    return "WIFI_LOST";
    case REASON_MANUAL:       return "MANUAL";
    default:                  return "NONE";
  }
}

void publishState() {
  if (!mqtt.connected()) return;

  String state = getCurrentState();

  String lastResetStr = "N/A";
  if (lastResetTs > 0) {
    time_t t = (time_t)lastResetTs;
    struct tm* tmInfo = localtime(&t);
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", tmInfo);
    lastResetStr = String(buf);
  }

  String json = "{";
  json += "\"state\":\"" + state + "\",";
  json += "\"ping_fail_count\":" + String(pingFailCount) + ",";
  json += "\"ping_failed_targets\":\"" + lastFailedTargets + "\",";

  unsigned long rebootInS = (rebootDelay > millis()) ? (rebootDelay - millis()) / 1000 : 0;
  char rebootBuf[16];
  snprintf(rebootBuf, sizeof(rebootBuf), "%02lu:%02lu:%02lu",
  rebootInS / 3600, (rebootInS % 3600) / 60, rebootInS % 60);
  json += "\"reboot_in_str\":\"" + String(rebootBuf) + "\",";

  json += "\"last_reset_str\":\"" + lastResetStr + "\",";
  json += "\"reset_count_total\":" + String(resetCountTotal) + ",";
  json += "\"last_reset_reason\":\"" + String(reasonToString(lastResetReasonCode)) + "\",";
  json += "\"publish_interval\":" + String(publishInterval / SECOND) + ",";
  json += "\"ping_host1\":\"" + String(pingHost1) + "\",";
  json += "\"ping_host2\":\"" + String(pingHost2) + "\",";
  json += "\"ping_host3\":\"" + String(pingHost3) + "\"";
  json += "}";

  bool ok = mqtt.publish(topicState, json.c_str(), true);
  Serial.print("publish state: ");
  Serial.println(ok ? "OK" : "FAIL");
}

void maybePublishState(bool force = false) {
  if (!mqtt.connected()) return;
  String currentState = getCurrentState();
  unsigned long now = millis();
  bool changed   = (currentState != lastPublishedState);
  bool heartbeat = (now - lastPublish >= publishInterval);
  if (force || changed || heartbeat) {
    publishState();
    lastPublishedState = currentState;
    lastPublish = now;
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  Serial.print("MQTT команда: "); Serial.println(msg);

  if (msg == "clear_count") {
    resetCountTotal = 0;
    saveResetStats();
    Serial.println("Счётчик сбросов обнулён");
    maybePublishState(true);
    return;
  }

  if (msg.startsWith("{")) {
    auto extract = [&](const char* key) -> String {
      String pattern = String("\"") + key + "\":\"";
      int start = msg.indexOf(pattern);
      if (start < 0) return "";
      start += pattern.length();
      int end = msg.indexOf("\"", start);
      if (end < 0) return "";
      return msg.substring(start, end);
    };

    String p1 = extract("ping1");
    String p2 = extract("ping2");
    String p3 = extract("ping3");

    bool changed = false;
    if (p1.length() > 0) {
      if (!isValidIPv4(p1)) { Serial.println("ping1: неверный IPv4"); return; }
      strncpy(pingHost1, p1.c_str(), 15); pingHost1[15] = 0; changed = true;
    }
    if (p2.length() > 0) {
      if (!isValidIPv4(p2)) { Serial.println("ping2: неверный IPv4"); return; }
      strncpy(pingHost2, p2.c_str(), 15); pingHost2[15] = 0; changed = true;
    }
    if (p3.length() > 0) {
      if (!isValidIPv4(p3)) { Serial.println("ping3: неверный IPv4"); return; }
      strncpy(pingHost3, p3.c_str(), 15); pingHost3[15] = 0; changed = true;
    }

    if (changed) {
      savePingHosts();
      pingFailCount = 0;
      lastFailedTargets = "";
      Serial.println("Ping-адреса обновлены:");
      Serial.println(pingHost1);
      Serial.println(pingHost2);
      Serial.println(pingHost3);
      maybePublishState(true);
    }
    return;
  }

  unsigned long v = msg.toInt();
  if (v == 10) {
    publishInterval = INTERVAL_FAST;
  } else if (v == 60) {
    publishInterval = INTERVAL_MED;
  } else if (v == 300) {
    publishInterval = INTERVAL_SLOW;
  } else {
    Serial.println("Допустимо только 10, 60 или 300");
    return;
  }
  saveInterval();
  Serial.print("Интервал публикации: ");
  Serial.print(publishInterval / SECOND);
  Serial.println(" с");
  maybePublishState(true);
}

// ========== СБРОС РОУТЕРА ==========
void triggerRouterReset(uint8_t reasonCode) {
  lastResetReasonCode = reasonCode;
  lastResetTs = (unsigned long)time(nullptr);
  resetCountTotal++;
  saveResetStats();
  pendingReasonPublish = true;

  if (mqtt.connected()) {
    String ev = String("{\"event\":\"RESET_STARTED\",\"reason\":\"") +
                reasonToString(reasonCode) + "\",\"ts\":" + String(lastResetTs) + "}";
    mqtt.publish(topicEvent, ev.c_str(), false);
    mqtt.loop();
  }

  setLeds(true, false, false);
  relayOn();
  isResetting = true;
  lastStateChange = millis();
  pingFailCount = 0;
  lastFailedTargets = "";
}

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  mqtt.setBufferSize(512);
  delay(100);

  pinMode(relayPin, OUTPUT);
  pinMode(ledDown, OUTPUT);
  pinMode(ledWait, OUTPUT);
  pinMode(ledPing, OUTPUT);

  relayOff();
  setLeds(false, false, false);

  pinMode(btnPin, INPUT_PULLUP);
  bool forceConfig = (digitalRead(btnPin) == LOW);

  loadCredentials();
  loadResetStats();
  loadInterval();
  loadPingHosts();

  if (savedSSID.length() == 0 || forceConfig) {
    startConfigMode();
    return;
  }

  Serial.print("Подключение к WiFi: "); Serial.println(savedSSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(savedSSID.c_str(), savedPass.c_str());

  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 30000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi подключён, IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi не подключён за 30 секунд, продолжаем попытки в loop()");
  }

  configTime(ntpOffsetSec, 0, "pool.ntp.org", "time.nist.gov");

  bootTime = millis();
  lastPingTime = millis();
  lastStateChange = millis();
  wifiLostAt = 0;
  lastPublish = millis();
}

// ========== LOOP ==========
void loop() {
  if (configMode) {
    server.handleClient();
    unsigned long now = millis();
    if (now - lastBlink >= 500) {
      lastBlink = now;
      blinkState = !blinkState;
      digitalWrite(ledWait, blinkState ? LOW : HIGH);
    }
    return;
  }

  unsigned long now = millis();

  if (now - bootTime > rebootDelay) {
    Serial.println("Ежедневная перезагрузка ESP...");
    ESP.restart();
  }

  if (!mqtt.connected()) {
    if (now - lastMqttAttempt > 5000) {
      lastMqttAttempt = now;
      mqtt.setServer(mqttServer, mqttPort);
      if (mqtt.connect(mqttClientId, mqttUser, mqttPass)) {
        Serial.println("MQTT подключён");
        mqtt.setCallback(mqttCallback);
        mqtt.subscribe(topicCmd);
        publishState();
        lastPublishedState = getCurrentState();
        lastPublish = millis();
        if (pendingReasonPublish) pendingReasonPublish = false;
      } else {
        Serial.print("MQTT ошибка, rc="); Serial.println(mqtt.state());
      }
    }
  } else {
    mqtt.loop();
  }

  if (isResetting) {
    if (now - lastStateChange >= powerDownTime) {
      relayOff();
      powerRestoredAt = now;
      wifiLostAt = 0;
      Serial.println("Питание восстановлено, ждём загрузки роутера...");
      setLeds(false, true, false);
      lastStateChange = now;
      isResetting = false;
      pingFailCount = 0;
      lastPingTime = now;
    }
    maybePublishState();
    return;
  }

  if (relayPowered && powerRestoredAt != 0 &&
      (now - powerRestoredAt < waitAfterPowerUp)) {
    digitalWrite(ledDown, HIGH);
    digitalWrite(ledWait, LOW);
    digitalWrite(ledPing, HIGH);
    maybePublishState();
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    setLeds(false, false, false);
    if (wifiLostAt == 0) wifiLostAt = now;

    if (now - wifiLostAt > 10 * MINUTE) {
      Serial.println("Wi-Fi нет 10 минут — принудительный сброс роутера!");
      triggerRouterReset(REASON_WIFI_LOST);
      wifiLostAt = 0;
    } else if (now - lastStateChange > 5000) {
      WiFi.disconnect();
      WiFi.begin(savedSSID.c_str(), savedPass.c_str());
      lastStateChange = now;
      Serial.println("Переподключение к WiFi...");
    }
    maybePublishState();
    return;
  }

  wifiLostAt = 0;

  if (now - lastPingTime >= pingPeriod) {
    lastPingTime = now;
    String failed = pingFailedTargets();
    bool ok = (failed.length() == 0);

    if (ok) {
      pingFailCount = 0;
      lastFailedTargets = "";
      setLeds(false, false, true);
      Serial.println("Ping в норме");
    } else {
      pingFailCount++;
      lastFailedTargets = failed;
      Serial.print("Ping не удался, неудач подряд: ");
      Serial.println(pingFailCount);
      Serial.print("Не ответили: "); Serial.println(failed);

      if (pingFailCount >= maxPingFails) {
        Serial.println("Порог достигнут — отключаем питание роутера!");
        triggerRouterReset(REASON_PING_TIMEOUT);
        maybePublishState();
        return;
      }
    }
  }

  maybePublishState();
}
