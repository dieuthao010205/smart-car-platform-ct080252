#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <TinyGPSPlus.h>
#include <math.h>

// ===== CẤU HÌNH MẠNG & MQTT BROKER =====
const char* WIFI_SSID       = "Wokwi-GUEST";
const char* WIFI_PASS       = "";
const char* MQTT_BROKER     = "broker.hivemq.com";
const int   MQTT_PORT       = 1883;

const char* VEHICLE_ID      = "CAR_VN_01";
const char* TOPIC_TELE      = "embedded_auto/CAR_VN_01/telemetry";
const char* TOPIC_CMD       = "embedded_auto/CAR_VN_01/command";
const char* TOPIC_ACK       = "embedded_auto/CAR_VN_01/ack";

// ===== CHÂN PHẦN CỨNG =====
#define PIN_POT_SPEED  34
#define PIN_POT_HEAD   35
#define PIN_BTN_SOS    32
#define PIN_SERVO      18
#define PIN_LED_HEAD   26
#define PIN_LED_HAZ    27
#define PIN_BUZZER     25

// UART GPS thật (NEO-6M/NEO-8M) khi chạy phần cứng thật
#define GPS_RX_PIN     16
#define GPS_TX_PIN     17
#define GPS_BAUD       9600

const float SPEED_LIMIT_KMH = 80.0f;

// ===== ĐỐI TƯỢNG =====
WiFiClient espClient;
PubSubClient mqtt(espClient);
Servo doorServo;
TinyGPSPlus gpsParser;
HardwareSerial gpsSerial(2);

enum GpsMode {
  GPS_MODE_SIM_NMEA,
  GPS_MODE_UART_NMEA,
  GPS_MODE_EXTERNAL
};

struct VehicleState {
  float speedKmh = 0.0f;
  int rpm = 800;

  double lat = 20.9868;
  double lng = 105.8342;
  float headingDeg = 0.0f;
  int satellites = 9;
  float hdop = 1.1f;
  int fixQuality = 1;
  bool gpsValid = true;
  uint32_t utcCounter = 0;
  char lastNmea[120] = "";

  GpsMode gpsMode = GPS_MODE_SIM_NMEA;
  bool manualSpeedOverride = false;
  bool manualHeadingOverride = false;

  bool doorLocked = true;
  bool headlights = false;
  bool hazard = false;
  bool overspeed = false;
  bool sos = false;
} state;

unsigned long lastTeleMs = 0;
unsigned long lastBlinkMs = 0;
unsigned long lastNmeaGenMs = 0;
unsigned long lastDeadReckonMs = 0;
unsigned long lastMqttRetryMs = 0;
bool blinkState = false;

// ===== NMEA 0183 =====
uint8_t nmeaChecksum(const char* s) {
  uint8_t cs = 0;
  for (size_t i = 0; s[i] != '\0'; i++) cs ^= (uint8_t)s[i];
  return cs;
}

void toNmeaCoord(double deg, bool isLat, char* outVal, size_t len, char* outHem) {
  double absDeg = fabs(deg);
  int d = (int)absDeg;
  double m = (absDeg - d) * 60.0;
  if (isLat) {
    snprintf(outVal, len, "%02d%07.4f", d, m);
    *outHem = (deg >= 0) ? 'N' : 'S';
  } else {
    snprintf(outVal, len, "%03d%07.4f", d, m);
    *outHem = (deg >= 0) ? 'E' : 'W';
  }
}

void feedSimulatedNmea(unsigned long now) {
  if (lastDeadReckonMs == 0) lastDeadReckonMs = now;
  double dtSec = (now - lastDeadReckonMs) / 1000.0;
  lastDeadReckonMs = now;

  if (state.speedKmh > 1.0f && dtSec > 0.0) {
    double distM = (state.speedKmh / 3.6) * dtSec;
    double rad = state.headingDeg * DEG_TO_RAD;
    double cosLat = cos(state.lat * DEG_TO_RAD);
    if (fabs(cosLat) < 1e-6) cosLat = 1e-6;

    state.lat += (distM * cos(rad)) / 111320.0;
    state.lng += (distM * sin(rad)) / (111320.0 * cosLat);
  }

  state.utcCounter = (state.utcCounter + 1) % 235959;
  uint32_t hh = (state.utcCounter / 10000) % 24;
  uint32_t mm = (state.utcCounter / 100) % 60;
  uint32_t ss = state.utcCounter % 60;

  char latStr[16], lngStr[16], latHem, lngHem;
  toNmeaCoord(state.lat, true, latStr, sizeof(latStr), &latHem);
  toNmeaCoord(state.lng, false, lngStr, sizeof(lngStr), &lngHem);

  float knots = state.speedKmh / 1.852f;
  char body[100];
  snprintf(
    body, sizeof(body),
    "GNRMC,%02lu%02lu%02lu.00,A,%s,%c,%s,%c,%05.1f,%05.1f,241226,,,A",
    (unsigned long)hh, (unsigned long)mm, (unsigned long)ss,
    latStr, latHem, lngStr, lngHem, knots, state.headingDeg
  );

  uint8_t cs = nmeaChecksum(body);
  snprintf(state.lastNmea, sizeof(state.lastNmea), "$%s*%02X\r\n", body, cs);

  for (size_t i = 0; state.lastNmea[i] != '\0'; i++) {
    gpsParser.encode(state.lastNmea[i]);
  }
  state.gpsValid = true;
  state.fixQuality = 1;
  state.satellites = 9;
  state.hdop = 1.1f;
}

void readUartGps() {
  while (gpsSerial.available() > 0) {
    gpsParser.encode((char)gpsSerial.read());
  }
  if (gpsParser.location.isValid()) {
    state.lat = gpsParser.location.lat();
    state.lng = gpsParser.location.lng();
    state.gpsValid = true;
    state.fixQuality = 1;
  }
  if (gpsParser.speed.isValid() && !state.manualSpeedOverride) {
    state.speedKmh = gpsParser.speed.kmph();
  }
  if (gpsParser.course.isValid() && !state.manualHeadingOverride) {
    state.headingDeg = gpsParser.course.deg();
  }
  if (gpsParser.satellites.isValid()) state.satellites = gpsParser.satellites.value();
  if (gpsParser.hdop.isValid()) state.hdop = gpsParser.hdop.hdop();
}

// ===== LỆNH & ACK (KHỚP FASTAPI SERVER) =====
void sendAck(const char* commandId, const char* command, const char* status, const char* detail) {
  StaticJsonDocument<256> ack;
  ack["vehicle_id"] = VEHICLE_ID;
  ack["command_id"] = commandId;
  ack["command"]    = command;
  ack["status"]     = status;
  ack["detail"]     = detail;

  char buf[256];
  serializeJson(ack, buf);
  mqtt.publish(TOPIC_ACK, buf);
  Serial.printf("[ACK] id=%s cmd=%s -> %s (%s)\n", commandId, command, status, detail);
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, TOPIC_CMD) != 0) return;

  StaticJsonDocument<320> doc;
  if (deserializeJson(doc, payload, length)) {
    sendAck("", "UNKNOWN", "error", "INVALID_JSON");
    return;
  }

  const char* cmdId = doc["command_id"] | "";
  const char* cmd   = doc["command"] | "";

  if (strcmp(cmd, "SET_LOCK") == 0) {
    state.doorLocked = doc["value"] | true;
    doorServo.write(state.doorLocked ? 90 : 0);
    sendAck(cmdId, cmd, "ok", state.doorLocked ? "LOCKED" : "UNLOCKED");
  } else if (strcmp(cmd, "SET_HEADLIGHT") == 0) {
    state.headlights = doc["value"] | false;
    digitalWrite(PIN_LED_HEAD, state.headlights ? HIGH : LOW);
    sendAck(cmdId, cmd, "ok", state.headlights ? "ON" : "OFF");
  } else if (strcmp(cmd, "SET_HAZARD") == 0) {
    state.hazard = doc["value"] | false;
    sendAck(cmdId, cmd, "ok", state.hazard ? "ON" : "OFF");
  } else if (strcmp(cmd, "SET_SOS") == 0) {
    state.sos = doc["value"] | false;
    sendAck(cmdId, cmd, "ok", state.sos ? "SOS_ON" : "SOS_OFF");
  } else if (strcmp(cmd, "SET_SPEED") == 0) {
    state.speedKmh = constrain(doc["value"] | 0.0f, 0.0f, 160.0f);
    state.manualSpeedOverride = true;
    sendAck(cmdId, cmd, "ok", "SPEED_UPDATED");
  } else if (strcmp(cmd, "SET_HEADING") == 0) {
    float h = fmod(doc["value"] | 0.0f, 360.0f);
    state.headingDeg = (h < 0) ? h + 360.0f : h;
    state.manualHeadingOverride = true;
    sendAck(cmdId, cmd, "ok", "HEADING_UPDATED");
  } else if (strcmp(cmd, "RELEASE_OVERRIDE") == 0) {
    state.manualSpeedOverride = false;
    state.manualHeadingOverride = false;
    state.gpsMode = GPS_MODE_SIM_NMEA;
    sendAck(cmdId, cmd, "ok", "POT_ACTIVE");
  } else if (strcmp(cmd, "SET_GPS") == 0) {
    state.lat = doc["value"]["lat"] | state.lat;
    state.lng = doc["value"]["lng"] | state.lng;
    state.gpsMode = GPS_MODE_EXTERNAL;
    state.gpsValid = true;
    sendAck(cmdId, cmd, "ok", "GPS_EXTERNAL_SET");
  } else if (strcmp(cmd, "SET_GPS_MODE") == 0) {
    const char* mode = doc["value"] | "SIM_NMEA";
    if (strcmp(mode, "UART_NMEA") == 0) state.gpsMode = GPS_MODE_UART_NMEA;
    else if (strcmp(mode, "EXTERNAL") == 0) state.gpsMode = GPS_MODE_EXTERNAL;
    else state.gpsMode = GPS_MODE_SIM_NMEA;
    state.manualSpeedOverride = false;
    state.manualHeadingOverride = false;
    sendAck(cmdId, cmd, "ok", mode);
  } else {
    sendAck(cmdId, cmd, "error", "UNKNOWN_COMMAND");
  }
}

void connectWiFi() {
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[WiFi] Ket noi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.printf(" OK (%s)\n", WiFi.localIP().toString().c_str());
}

void ensureMqtt(unsigned long now) {
  if (mqtt.connected()) return;
  if (now - lastMqttRetryMs < 1500) return;
  lastMqttRetryMs = now;

  String clientId = String(VEHICLE_ID) + "-" + String(random(0xffff), HEX);
  if (mqtt.connect(clientId.c_str())) {
    mqtt.subscribe(TOPIC_CMD);
    Serial.printf("[MQTT] Ket noi OK -> sub %s\n", TOPIC_CMD);
  } else {
    Serial.printf("[MQTT] Loi rc=%d\n", mqtt.state());
  }
}

void updateControls() {
  if (!state.manualSpeedOverride) {
    state.speedKmh = (analogRead(PIN_POT_SPEED) / 4095.0f) * 120.0f;
  }
  if (!state.manualHeadingOverride && state.gpsMode != GPS_MODE_UART_NMEA) {
    state.headingDeg = (analogRead(PIN_POT_HEAD) / 4095.0f) * 360.0f;
  }

  state.rpm = (state.speedKmh > 1.0f)
    ? (800 + (int)((state.speedKmh / 120.0f) * 5200))
    : 800;
  state.overspeed = (state.speedKmh > SPEED_LIMIT_KMH);

  if (digitalRead(PIN_BTN_SOS) == LOW) {
    state.sos = true;
  }
}

const char* modeName(GpsMode m) {
  if (m == GPS_MODE_UART_NMEA) return "UART_NMEA";
  if (m == GPS_MODE_EXTERNAL)  return "EXTERNAL";
  return "SIM_NMEA";
}

void publishAndLog() {
  StaticJsonDocument<512> doc;
  doc["vehicle_id"]  = VEHICLE_ID;
  doc["lat"]         = serialized(String(state.lat, 6));
  doc["lng"]         = serialized(String(state.lng, 6));
  doc["latitude"]    = serialized(String(state.lat, 6));
  doc["longitude"]   = serialized(String(state.lng, 6));
  doc["heading_deg"] = round(state.headingDeg * 10) / 10.0;
  doc["speed_kmh"]   = round(state.speedKmh * 10) / 10.0;
  doc["rpm"]         = state.rpm;
  doc["gps_mode"]    = modeName(state.gpsMode);
  doc["gps_valid"]   = state.gpsValid;
  doc["fix_quality"] = state.fixQuality;
  doc["satellites"]  = state.satellites;
  doc["hdop"]        = state.hdop;
  doc["door_locked"] = state.doorLocked;
  doc["headlights"]  = state.headlights;
  doc["hazard"]      = state.hazard;
  doc["overspeed"]   = state.overspeed;
  doc["sos"]         = state.sos;

  char buf[512];
  serializeJson(doc, buf);
  mqtt.publish(TOPIC_TELE, buf);

  Serial.println("=====SMART CAR=======");
  Serial.printf("ID      : %s\n", VEHICLE_ID);
  Serial.printf("GPS Mode: %s (Fix:%d, Sat:%d, HDOP:%.1f)\n", modeName(state.gpsMode), state.fixQuality, state.satellites, state.hdop);
  Serial.printf("GPS     : %.6f, %.6f (%.0f deg)\n", state.lat, state.lng, state.headingDeg);
  Serial.printf("Speed   : %.1f km/h (%d rpm)\n", state.speedKmh, state.rpm);
  Serial.printf("Lock    : %s\n", state.doorLocked ? "LOCKED" : "UNLOCKED");
  Serial.printf("Lights  : HL=%s | HAZ=%s\n", state.headlights ? "ON" : "OFF", state.hazard ? "ON" : "OFF");
  Serial.printf("SOS     : %s\n", state.sos ? "ACTIVE" : "OFF");
  Serial.printf("Status  : %s\n", state.overspeed ? "OVERSPEED" : "OK");
  Serial.println("=====================");
}

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  pinMode(PIN_BTN_SOS, INPUT_PULLUP);
  pinMode(PIN_LED_HEAD, OUTPUT);
  pinMode(PIN_LED_HAZ, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  doorServo.attach(PIN_SERVO);
  doorServo.write(90);

  connectWiFi();
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setBufferSize(1024);
  mqtt.setCallback(onMqttMessage);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  unsigned long now = millis();
  ensureMqtt(now);
  mqtt.loop();

  updateControls();

  if (state.gpsMode == GPS_MODE_UART_NMEA) {
    readUartGps();
  } else if (state.gpsMode == GPS_MODE_SIM_NMEA && (now - lastNmeaGenMs >= 1000)) {
    lastNmeaGenMs = now;
    feedSimulatedNmea(now);
  }

  if (now - lastBlinkMs >= 300) {
    lastBlinkMs = now;
    blinkState = !blinkState;
    bool alert = state.hazard || state.overspeed || state.sos;
    digitalWrite(PIN_LED_HAZ, (alert && blinkState) ? HIGH : LOW);

    if ((state.overspeed || state.sos) && blinkState) {
      tone(PIN_BUZZER, state.sos ? 2600 : 2000, 120);
    } else {
      noTone(PIN_BUZZER);
    }
  }

  if (now - lastTeleMs >= 1500) {
    lastTeleMs = now;
    publishAndLog();
  }
}
