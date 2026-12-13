/*
  ============================================================
  SMART MAINTENANCE 360  -  REAL HARDWARE VERSION
  ESP32 + Blynk IoT + Local Web Dashboard
  ============================================================

  PINS
    DS18B20 data ........ GPIO 4   (4.7k pull-up to 3.3V)
    OLED + MPU6050 ...... SDA 21, SCL 22  (both on 3.3V)
    ACS712 OUT .......... GPIO 34  (through 10k / 20k divider!)
    Hall sensor OUT ..... GPIO 27
    Traffic light ....... G = 26, Y = 25, R = 33
    Buzzer .............. GPIO 32
    Button .............. GPIO 13 (other leg to GND)

  BUTTON
    Short press ......... Demo fault ON / OFF
    Hold 3 s, release ... LEARN BASELINE (motor must be running
                          normally; takes 10 s, saved permanently)

  START-UP RULE
    Power the ESP32 with the MOTOR SUPPLY OFF. The code measures
    the ACS712 zero-current voltage at boot. Switch the motor on
    after the OLED shows the main screen.

  BLYNK VIRTUAL PINS
    V0 health, V1 temp, V2 vibration, V3 current, V4 rpm, V5 status
  ============================================================
*/

// ============================================================
// BLYNK  (paste your NEW token - never push it to GitHub)
// ============================================================
#define BLYNK_TEMPLATE_ID "TMPL3P38ZMX1b"
#define BLYNK_TEMPLATE_NAME "Smart Maintenance 360"
#define BLYNK_AUTH_TOKEN "GS6IK4C8J73rfDYBrJy8qdtJOMU4PztO"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <Wire.h>

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <WebServer.h>
#include <Preferences.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ============================================================
// USER SETTINGS
// ============================================================
const char* WIFI_SSID = "MAHI PATEL";      // phone hotspot works
const char* WIFI_PASS = "Mahi Patel";
const char* MACHINE_ID = "SM360-M01";

// ACS712 sensitivity in V per amp:
//   5A module = 0.185   20A module = 0.100   30A module = 0.066
// (If this is wrong, current reads scaled but health still works,
//  because the baseline is learned from the same sensor.)
#define ACS_SENS 0.185f
// Divider 10k (OUT -> GPIO34) + 20k (GPIO34 -> GND) = 2/3
#define ACS_DIVIDER (2.0f / 3.0f)

#define PULSES_PER_REV 1       // number of magnets on the shaft
#define LED_ACTIVE_HIGH 1      // set 0 if traffic light is inverted
#define BUZZER_PASSIVE 0       // 0 = active buzzer, 1 = passive

// ============================================================
// PINS
// ============================================================
#define PIN_ONEWIRE 4
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_CURRENT 34
#define PIN_HALL 27
#define PIN_LED_G 26
#define PIN_LED_Y 25
#define PIN_LED_R 33
#define PIN_BUZZER 32
#define PIN_BUTTON 13

#define MPU_ADDR 0x68

// ============================================================
// BASELINES AND LIMITS (defaults, overwritten by LEARN mode)
// ============================================================
float TEMP_BASE = 30.0f, TEMP_LIMIT = 50.0f;
float VIB_BASE  = 0.03f, VIB_LIMIT  = 0.25f;
float CUR_BASE  = 0.50f, CUR_LIMIT  = 1.10f;
float RPM_BASE  = 200.0f, RPM_LIMIT = 120.0f;

// Health weights
const float W_TEMP = 0.25f;
const float W_VIB  = 0.35f;
const float W_CUR  = 0.20f;
const float W_RPM  = 0.20f;

// ============================================================
// OBJECTS
// ============================================================
OneWire oneWire(PIN_ONEWIRE);
DallasTemperature ds(&oneWire);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
WebServer server(80);
Preferences prefs;

enum Status { NORMAL, ATTENTION, CRITICAL };
const char* statusName[] = {"NORMAL", "ATTENTION", "CRITICAL"};

// ============================================================
// STATE
// ============================================================
float tempF = 25.0f, vibF = 0.0f, curF = 0.0f, rpmF = 0.0f;
float health = 100.0f;
Status status = NORMAL;
Status lastStatus = NORMAL;

bool faultMode = false;
float acsZeroV = 2.5f;
bool serverStarted = false;

// learn mode
bool learning = false;
uint32_t learnStart = 0;
float sumT = 0, sumV = 0, sumI = 0, sumR = 0;
uint32_t nLearn = 0;

// timers
uint32_t lastSerialMs = 0, lastBlynkMs = 0, lastBeepMs = 0;
uint32_t lastBlynkTry = 0, lastWifiTry = 0;

// buzzer
bool buzzing = false;
uint32_t buzzOffAt = 0;

// RPM (period based, works for slow geared motors)
volatile uint32_t lastPulseUs = 0;
volatile uint32_t periodUs = 0;

void IRAM_ATTR onPulse() {
  uint32_t now = micros();
  uint32_t dt = now - lastPulseUs;
  if (dt > 1500) {                       // debounce
    periodUs = (dt > 2000000UL) ? 0 : dt;
    lastPulseUs = now;
  }
}

// ============================================================
// HELPERS
// ============================================================
float clamp01(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

float subScore(float x, float base, float limit) {
  float d = limit - base;
  if (d == 0) return 100.0f;
  return 100.0f * (1.0f - clamp01((x - base) / d));
}

void smooth(float &f, float x, float alpha = 0.2f) {
  f += alpha * (x - f);
}

// ============================================================
// SAVED BASELINE
// ============================================================
void loadBaseline() {
  prefs.begin("sm360", true);
  if (prefs.getBool("ok", false)) {
    TEMP_BASE = prefs.getFloat("tb", TEMP_BASE);
    TEMP_LIMIT = prefs.getFloat("tl", TEMP_LIMIT);
    VIB_BASE = prefs.getFloat("vb", VIB_BASE);
    VIB_LIMIT = prefs.getFloat("vl", VIB_LIMIT);
    CUR_BASE = prefs.getFloat("cb", CUR_BASE);
    CUR_LIMIT = prefs.getFloat("cl", CUR_LIMIT);
    RPM_BASE = prefs.getFloat("rb", RPM_BASE);
    RPM_LIMIT = prefs.getFloat("rl", RPM_LIMIT);
    Serial.println("Saved baseline loaded.");
  } else {
    Serial.println("No saved baseline - using defaults. Run LEARN.");
  }
  prefs.end();
}

void saveBaseline() {
  prefs.begin("sm360", false);
  prefs.putFloat("tb", TEMP_BASE);
  prefs.putFloat("tl", TEMP_LIMIT);
  prefs.putFloat("vb", VIB_BASE);
  prefs.putFloat("vl", VIB_LIMIT);
  prefs.putFloat("cb", CUR_BASE);
  prefs.putFloat("cl", CUR_LIMIT);
  prefs.putFloat("rb", RPM_BASE);
  prefs.putFloat("rl", RPM_LIMIT);
  prefs.putBool("ok", true);
  prefs.end();
}

void startLearning() {
  learning = true;
  learnStart = millis();
  sumT = sumV = sumI = sumR = 0;
  nLearn = 0;
  faultMode = false;
  Serial.println("LEARN: started (10 s). Keep motor running normally.");
}

void finishLearning() {
  learning = false;
  if (nLearn < 10) return;

  float t = sumT / nLearn;
  float v = sumV / nLearn;
  float i = sumI / nLearn;
  float r = sumR / nLearn;

  if (r < 5.0f) {
    Serial.println("LEARN FAILED: no RPM detected. Is the motor running "
                   "and the magnet passing the Hall sensor?");
    return;
  }

  TEMP_BASE = t;  TEMP_LIMIT = t + 20.0f;
  VIB_BASE  = v;  VIB_LIMIT  = v * 4.0f + 0.10f;
  CUR_BASE  = i;  CUR_LIMIT  = i * 2.0f + 0.10f;
  RPM_BASE  = r;  RPM_LIMIT  = r * 0.6f;

  saveBaseline();
  Serial.printf("LEARN OK: T=%.1f V=%.3f I=%.2f RPM=%.0f (saved)\n",
                TEMP_BASE, VIB_BASE, CUR_BASE, RPM_BASE);
}

// ============================================================
// MPU6050  (vibration = RMS deviation of acceleration magnitude)
// ============================================================
void mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    Serial.println("WARNING: MPU6050 not found at 0x68");
  }
}

bool mpuReadAccelG(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();

  ax = x / 16384.0f;
  ay = y / 16384.0f;
  az = z / 16384.0f;
  return true;
}

float readVibrationG() {
  const int N = 32;
  float m[N];
  int ok = 0;

  for (int k = 0; k < N; k++) {
    float ax, ay, az;
    if (mpuReadAccelG(ax, ay, az)) {
      m[ok++] = sqrtf(ax * ax + ay * ay + az * az);
    }
    delayMicroseconds(800);
  }

  if (ok < 8) return 0.0f;

  float mean = 0;
  for (int k = 0; k < ok; k++) mean += m[k];
  mean /= ok;

  float var = 0;
  for (int k = 0; k < ok; k++) {
    float d = m[k] - mean;
    var += d * d;
  }
  return sqrtf(var / ok);
}

// ============================================================
// DS18B20
// ============================================================
float readTemperatureC() {
  static uint32_t tReq = 0;
  static float last = 25.0f;

  if (millis() - tReq >= 800) {
    float t = ds.getTempCByIndex(0);
    if (t != DEVICE_DISCONNECTED_C && t > -50) last = t;
    ds.requestTemperatures();
    tReq = millis();
  }
  return last;
}

// ============================================================
// ACS712
// ============================================================
float readVoutV() {
  float mv = 0;
  for (int k = 0; k < 50; k++) mv += analogReadMilliVolts(PIN_CURRENT);
  return (mv / 50.0f / 1000.0f) / ACS_DIVIDER;
}

void calibrateCurrentZero() {
  float s = 0;
  for (int k = 0; k < 40; k++) {
    s += readVoutV();
    delay(5);
  }
  float z = s / 40.0f;
  if (z < 2.0f || z > 3.0f) {
    Serial.printf("WARNING: ACS712 zero = %.2f V (expected ~2.5). "
                  "Check 5V supply and divider. Using 2.5 V.\n", z);
    acsZeroV = 2.5f;
  } else {
    acsZeroV = z;
    Serial.printf("ACS712 zero point = %.3f V\n", acsZeroV);
  }
}

float readCurrentA() {
  float i = fabsf(readVoutV() - acsZeroV) / ACS_SENS;
  if (i < 0.03f) i = 0.0f;
  return i;
}

// ============================================================
// RPM
// ============================================================
float readRPM() {
  noInterrupts();
  uint32_t p = periodUs;
  uint32_t l = lastPulseUs;
  interrupts();

  if (p == 0 || (micros() - l) > 2000000UL) return 0.0f;
  return 60000000.0f / ((float)p * PULSES_PER_REV);
}

// ============================================================
// HEALTH
// ============================================================
void computeHealth() {
  float st = subScore(tempF, TEMP_BASE, TEMP_LIMIT);
  float sv = subScore(vibF, VIB_BASE, VIB_LIMIT);
  float sc = subScore(curF, CUR_BASE, CUR_LIMIT);
  float sr = subScore(rpmF, RPM_BASE, RPM_LIMIT);

  health = W_TEMP * st + W_VIB * sv + W_CUR * sc + W_RPM * sr;

  if (health >= 85) status = NORMAL;
  else if (health >= 60) status = ATTENTION;
  else status = CRITICAL;
}

String explain() {
  String s = "";
  if (subScore(vibF, VIB_BASE, VIB_LIMIT) < 70) s += "vibration high; ";
  if (subScore(rpmF, RPM_BASE, RPM_LIMIT) < 70) s += "RPM low; ";
  if (subScore(tempF, TEMP_BASE, TEMP_LIMIT) < 70) s += "temperature high; ";
  if (subScore(curF, CUR_BASE, CUR_LIMIT) < 70) s += "current high; ";
  if (s == "") return "All readings near baseline.";
  return s + "inspection recommended.";
}

// ============================================================
// ALERTS
// ============================================================
void setLeds(bool g, bool y, bool r) {
  digitalWrite(PIN_LED_G, g == (bool)LED_ACTIVE_HIGH);
  digitalWrite(PIN_LED_Y, y == (bool)LED_ACTIVE_HIGH);
  digitalWrite(PIN_LED_R, r == (bool)LED_ACTIVE_HIGH);
}

void beep(uint16_t ms, uint16_t freq) {
#if BUZZER_PASSIVE
  tone(PIN_BUZZER, freq, ms);
#else
  digitalWrite(PIN_BUZZER, HIGH);
  buzzing = true;
  buzzOffAt = millis() + ms;
#endif
}

void buzzerService() {
  if (buzzing && (int32_t)(millis() - buzzOffAt) >= 0) {
    digitalWrite(PIN_BUZZER, LOW);
    buzzing = false;
  }
}

void updateAlerts() {
  buzzerService();

  if (learning) {
    setLeds(false, true, false);
    return;
  }

  setLeds(status == NORMAL, status == ATTENTION, status == CRITICAL);

  if (status != lastStatus) {
    if (status == ATTENTION) beep(150, 1500);
    if (status == CRITICAL) beep(300, 2500);

    Serial.printf("EVENT,%s,%lu ms,%s -> %s,health=%.0f,%s\n",
                  MACHINE_ID, millis(),
                  statusName[lastStatus], statusName[status],
                  health, explain().c_str());
    lastStatus = status;
  }

  if (status == CRITICAL && millis() - lastBeepMs > 1000) {
    beep(200, 2500);
    lastBeepMs = millis();
  }
}

// ============================================================
// OLED
// ============================================================
void updateOled() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);

  if (learning) {
    uint32_t left = 10 - (millis() - learnStart) / 1000;
    oled.println("LEARNING BASELINE");
    oled.setCursor(0, 16);
    oled.println("Run motor normally");
    oled.setTextSize(2);
    oled.setCursor(0, 36);
    oled.printf("%lu s", (unsigned long)left);
    oled.display();
    return;
  }

  oled.print(MACHINE_ID);
  if (faultMode) {
    oled.setCursor(84, 0);
    oled.print("DEMO FLT");
  }

  oled.setTextSize(2);
  oled.setCursor(0, 12);
  oled.printf("HEALTH:%.0f", health);

  oled.setTextSize(1);
  oled.setCursor(0, 32);
  oled.printf("STATUS: %s", statusName[status]);
  oled.setCursor(0, 44);
  oled.printf("T:%.0fC V:%.2fg", tempF, vibF);
  oled.setCursor(0, 54);
  oled.printf("I:%.2fA N:%.0frpm", curF, rpmF);
  oled.display();
}

// ============================================================
// WEB DASHBOARD
// ============================================================
void handleRoot() {
  String html =
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<meta http-equiv='refresh' content='2'>"
    "<title>Smart Maintenance 360</title>"
    "<style>body{font-family:Arial;background:#121212;color:#e0e0e0;"
    "text-align:center;padding:20px}"
    ".c{background:#1e1e1e;border-radius:8px;padding:20px;margin:auto;"
    "max-width:400px}h1{color:#4CAF50}td{padding:8px;"
    "border-bottom:1px solid #333;text-align:left}table{width:100%}"
    ".NORMAL{color:#4CAF50}.ATTENTION{color:#FFC107}"
    ".CRITICAL{color:#F44336}</style></head><body><div class='c'>"
    "<h1>Smart Maintenance 360</h1><h3>Machine: " + String(MACHINE_ID) +
    "</h3><h2>Health: " + String(health, 0) + "%</h2>"
    "<p>Status: <b class='" + String(statusName[status]) + "'>" +
    String(statusName[status]) + "</b></p><table>"
    "<tr><td>Temperature</td><td>" + String(tempF, 1) + " &deg;C</td></tr>"
    "<tr><td>Vibration</td><td>" + String(vibF, 3) + " g</td></tr>"
    "<tr><td>Current</td><td>" + String(curF, 2) + " A</td></tr>"
    "<tr><td>RPM</td><td>" + String(rpmF, 0) + "</td></tr>"
    "<tr><td>Demo fault</td><td>" + String(faultMode ? "ACTIVE" : "OFF") +
    "</td></tr></table></div></body></html>";
  server.send(200, "text/html", html);
}

void handleApiData() {
  char json[300];
  snprintf(json, sizeof(json),
           "{\"id\":\"%s\",\"temp\":%.1f,\"vib\":%.3f,\"current\":%.2f,"
           "\"rpm\":%.0f,\"health\":%.0f,\"status\":\"%s\",\"fault\":%s}",
           MACHINE_ID, tempF, vibF, curF, rpmF, health,
           statusName[status], faultMode ? "true" : "false");
  server.send(200, "application/json", json);
}

// ============================================================
// BLYNK
// ============================================================
void sendBlynkData() {
  if (!Blynk.connected()) return;
  Blynk.virtualWrite(V0, health);
  Blynk.virtualWrite(V1, tempF);
  Blynk.virtualWrite(V2, vibF);
  Blynk.virtualWrite(V3, curF);
  Blynk.virtualWrite(V4, rpmF);
  Blynk.virtualWrite(V5, statusName[status]);
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_Y, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_HALL, INPUT_PULLUP);
  setLeds(false, false, false);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_CURRENT, ADC_11db);

  loadBaseline();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuInit();

  ds.begin();
  ds.setWaitForConversion(false);
  ds.requestTemperatures();

  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found at 0x3C");
  } else {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.println("SMART MAINTENANCE 360");
    oled.setCursor(0, 20);
    oled.println("Keep motor supply OFF");
    oled.setCursor(0, 32);
    oled.println("Calibrating current...");
    oled.display();
  }

  calibrateCurrentZero();

  attachInterrupt(digitalPinToInterrupt(PIN_HALL), onPulse, FALLING);

  // WiFi
  Serial.println("Connecting to WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi connected. IP: ");
    Serial.println(WiFi.localIP());
    Blynk.config(BLYNK_AUTH_TOKEN);
    if (Blynk.connect(5000)) Serial.println("Blynk connected!");
    else Serial.println("Blynk connection failed (will retry).");

    server.on("/", handleRoot);
    server.on("/api/data", handleApiData);
    server.begin();
    serverStarted = true;
  } else {
    Serial.println("\nWiFi not connected - running offline.");
  }

  computeHealth();
  lastStatus = status;
  updateAlerts();
  updateOled();

  Serial.println("SMART MAINTENANCE 360 READY");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  // ---------- button: short = demo fault, long = learn ----------
  static bool btnWasDown = false;
  static uint32_t btnDownMs = 0;
  bool down = (digitalRead(PIN_BUTTON) == LOW);

  if (down && !btnWasDown) btnDownMs = millis();
  if (!down && btnWasDown) {
    uint32_t held = millis() - btnDownMs;
    if (held >= 3000) {
      startLearning();
    } else if (held >= 50 && !learning) {
      faultMode = !faultMode;
      Serial.println(faultMode ? "Demo fault: ACTIVE" : "Demo fault: OFF");
    }
  }
  btnWasDown = down;

  // ---------- sensors ----------
  smooth(tempF, readTemperatureC());
  smooth(vibF, readVibrationG());
  smooth(curF, readCurrentA());
  smooth(rpmF, readRPM());

  // ---------- learning ----------
  if (learning) {
    sumT += tempF;
    sumV += vibF;
    sumI += curF;
    sumR += rpmF;
    nLearn++;
    if (millis() - learnStart >= 10000) finishLearning();
  }

  // ---------- demo fault (clearly shown as DEMO on OLED) ----------
  if (faultMode) {
    float ft = TEMP_BASE + 0.80f * (TEMP_LIMIT - TEMP_BASE);
    float fv = VIB_BASE + 0.80f * (VIB_LIMIT - VIB_BASE);
    float fc = CUR_BASE + 0.80f * (CUR_LIMIT - CUR_BASE);
    float fr = RPM_BASE - 0.80f * (RPM_BASE - RPM_LIMIT);
    if (tempF < ft) tempF = ft;
    if (vibF < fv) vibF = fv;
    if (curF < fc) curF = fc;
    if (rpmF > fr) rpmF = fr;
  }

  computeHealth();
  updateAlerts();

  // ---------- serial + OLED once per second ----------
  if (millis() - lastSerialMs >= 1000) {
    lastSerialMs = millis();
    updateOled();
    Serial.printf("T=%.1fC | V=%.3fg | I=%.2fA | RPM=%.0f | Health=%.0f | %s\n",
                  tempF, vibF, curF, rpmF, health, statusName[status]);
  }

  // ---------- network ----------
  if (WiFi.status() == WL_CONNECTED) {
    if (Blynk.connected()) {
      Blynk.run();
    } else if (millis() - lastBlynkTry > 15000) {
      lastBlynkTry = millis();
      Blynk.connect(3000);
    }

    if (!serverStarted) {
      server.on("/", handleRoot);
      server.on("/api/data", handleApiData);
      server.begin();
      serverStarted = true;
    }
    server.handleClient();
  } else if (millis() - lastWifiTry > 15000) {
    lastWifiTry = millis();
    WiFi.reconnect();
  }

  if (millis() - lastBlynkMs >= 1000) {
    lastBlynkMs = millis();
    sendBlynkData();
  }

  delay(5);
}
