/*
 * ============================================================================
 * ESP32 DEVICE D1: Smart Bridge Pier Vibration & MPU6050 Balance Node
 * mDNS Access: http://smartbridge-d1.local
 * ============================================================================
 * Hardware Pinouts:
 * - MPU6050 Accelerometer / Gyro : I2C SDA -> GPIO 21, SCL -> GPIO 22
 * - Vibration Sensor            : Digital Pinout -> GPIO 27
 * - Red LED                     : GPIO 5
 * - Green LED                   : GPIO 19
 * - Buzzer                      : GPIO 18 (Sounds for 5 seconds on alert)
 *
 * Rules:
 * - Wi-Fi SSID                  : "Student"
 * - Wi-Fi Password              : "Learn@123"
 * - MPU6050 Balance Safe Range  : X = -0.269 to 0.230 g, Y = -0.220 to 0.240 g
 *   If X or Y changes outside safe range -> Alert + Buzzer ON for 5 sec
 * - Vibration Sensor (Pin 27)   :
 *   If vibration detected -> Alert + Buzzer ON for 5 sec
 * - Actuator Output:
 *   Safe State   -> Green LED ON (Pin 19), Red LED OFF (Pin 5), Buzzer OFF (Pin 18)
 *   Danger State -> Red LED ON (Pin 5), Green LED OFF (Pin 19), Buzzer ON for 5 sec (Pin 18)
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>

// Wi-Fi Credentials
const char* ssid     = "Student";
const char* password = "Learn@123";

// Hardware Pins
#define VIB_SENSOR_PIN 27 // Vibration Sensor
#define BUZZER_PIN     18 // Buzzer
#define RED_LED_PIN    5  // Red LED
#define GREEN_LED_PIN  19 // Green LED

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68

// MPU6050 Safe Bounds
#define SAFE_X_MIN -0.269
#define SAFE_X_MAX  0.230
#define SAFE_Y_MIN -0.220
#define SAFE_Y_MAX  0.240

#define BUZZER_ALARM_MS 5000 // 5 seconds buzzer alarm duration

// Built-in ESP32 Web Server
WebServer server(80);

// Sensor Telemetry Variables
float accelX = 0.0;
float accelY = 0.0;
float accelZ = 0.0;

bool mpuDetected = false;
bool mpuBalanceAlert = false;
bool prevMpuBalanceAlert = false;
unsigned long mpuBuzzerEndTime = 0;

bool hw072Vibrating = false;
unsigned long hw072VibStart = 0;
float hw072VibDurationSec = 0.0;
bool hw072VibAlert = false;
unsigned long singleVibBuzzerEndTime = 0;

int vibPulseCount = 0;
unsigned long lastVibPulseTime = 0;
bool lastVibState = LOW;

// Rolling window for repeated vibration detection (2-3 pulses within 12 sec)
#define VIB_HIST_SIZE 5
unsigned long vibPulseTimes[VIB_HIST_SIZE] = {0};
int vibHistIdx = 0;
bool repeatedVibAlert = false;
unsigned long repeatedBuzzerEndTime = 0;

// Overall Alert State
bool alertActive = false;

// Initialize MPU6050 I2C (Native Wire, SDA 21 / SCL 22)
void initMPU6050() {
  Wire.begin(21, 22);
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); // Power Management 1
  Wire.write(0x00); // Wake up
  byte err = Wire.endTransmission(true);

  if (err == 0) {
    mpuDetected = true;
    Serial.println("✅ MPU6050 Initialized at I2C Address 0x68 (SDA:21, SCL:22)");
  } else {
    mpuDetected = false;
    Serial.println("❌ ERROR: MPU6050 not detected on GPIO 21 (SDA) / GPIO 22 (SCL)");
  }
}

// Read MPU6050 Accelerometer X and Y values
void readMPU6050() {
  if (!mpuDetected) {
    initMPU6050();
    if (!mpuDetected) return;
  }

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 6, true);

  if (Wire.available() >= 6) {
    int16_t rawX = (Wire.read() << 8) | Wire.read();
    int16_t rawY = (Wire.read() << 8) | Wire.read();
    int16_t rawZ = (Wire.read() << 8) | Wire.read();

    accelX = (float)rawX / 16384.0;
    accelY = (float)rawY / 16384.0;
    accelZ = (float)rawZ / 16384.0;
  }
}

// Build JSON Telemetry Response for Device D1
String buildJsonPayload() {
  unsigned long now = millis();
  bool mpuBuzzerOn = mpuBalanceAlert && (now < mpuBuzzerEndTime);
  bool repeatedBuzzerOn = repeatedVibAlert && (now < repeatedBuzzerEndTime);
  bool buzzerActive = mpuBuzzerOn || repeatedBuzzerOn || (digitalRead(BUZZER_PIN) == HIGH);
  bool isDangerState = mpuBalanceAlert || repeatedVibAlert || buzzerActive;

  String json = "{";
  json += "\"device\":1,";
  json += "\"accelX\":" + String(accelX, 3) + ",";
  json += "\"accelY\":" + String(accelY, 3) + ",";
  json += "\"accelZ\":" + String(accelZ, 3) + ",";
  json += "\"mpuBalanceAlert\":" + String(mpuBalanceAlert ? "true" : "false") + ",";
  json += "\"hw072Vibrating\":" + String(hw072Vibrating ? "true" : "false") + ",";
  json += "\"repeatedVibAlert\":" + String(repeatedVibAlert ? "true" : "false") + ",";
  json += "\"hw072VibDuration\":" + String(hw072VibDurationSec, 1) + ",";
  json += "\"hw072VibAlert\":" + String(repeatedVibAlert ? "true" : "false") + ",";
  json += "\"vibCount\":" + String(vibPulseCount) + ",";
  json += "\"alertActive\":" + String(isDangerState ? "true" : "false") + ",";
  json += "\"buzzerOn\":" + String((digitalRead(BUZZER_PIN) == HIGH) ? "true" : "false") + ",";
  json += "\"redLed\":" + String((digitalRead(RED_LED_PIN) == HIGH) ? "true" : "false") + ",";
  json += "\"greenLed\":" + String((digitalRead(GREEN_LED_PIN) == HIGH) ? "true" : "false");
  json += "}";
  return json;
}

// HTTP API Endpoint Handlers with CORS
void handleApiData() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  server.send(200, "application/json", buildJsonPayload());
}

void handleResetCount() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  vibPulseCount = 0;
  repeatedVibAlert = false;
  repeatedBuzzerEndTime = 0;
  for (int i = 0; i < VIB_HIST_SIZE; i++) vibPulseTimes[i] = 0;
  server.send(200, "application/json", "{\"status\":\"success\",\"vibCount\":0}");
}

void handleOptions() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  server.send(204);
}

void handleNotFound() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(404, "text/plain", "Not Found");
}

bool mdnsStarted = false;

void checkWiFiAndMDNS() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!mdnsStarted) {
      Serial.println("\n✅ Wi-Fi Connected successfully to network 'Student'.");
      Serial.print("📡 Device D1 IP Address : ");
      Serial.println(WiFi.localIP());
      if (MDNS.begin("smartbridge-d1")) {
        MDNS.addService("http", "tcp", 80);
        mdnsStarted = true;
        Serial.println("✅ mDNS Active         : http://smartbridge-d1.local");
      }
    }
  } else {
    mdnsStarted = false;
    static unsigned long lastReconnect = 0;
    if (millis() - lastReconnect > 5000) {
      lastReconnect = millis();
      Serial.println("🔄 Wi-Fi disconnected. Attempting auto-reconnect to 'Student'...");
      WiFi.reconnect();
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n=======================================================");
  Serial.println("  ESP32 DEVICE D1: MPU6050 & VIBRATION NODE");
  Serial.println("  Access URL: http://smartbridge-d1.local");
  Serial.println("=======================================================");

  // Pin Modes
  pinMode(VIB_SENSOR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);

  // Initial State: Safe -> Green LED ON, Red LED + Buzzer OFF
  digitalWrite(GREEN_LED_PIN, HIGH);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // Init MPU6050
  initMPU6050();

  // Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("smartbridge-d1");
  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Wi-Fi");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  checkWiFiAndMDNS();

  // Routes
  server.on("/api/data", HTTP_GET, handleApiData);
  server.on("/api/data", HTTP_OPTIONS, handleOptions);
  server.on("/api/reset_count", HTTP_POST, handleResetCount);
  server.on("/api/reset_count", HTTP_OPTIONS, handleOptions);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("✅ Built-in Web Server active on port 80");
}

void loop() {
  checkWiFiAndMDNS();
  server.handleClient();

  unsigned long now = millis();

  // 1. Read MPU6050 Balance Accelerometer (I2C SDA:21, SCL:22)
  readMPU6050();

  // Evaluate MPU6050 Safe Balance bounds:
  // X = -0.269 to 0.230 g, Y = -0.220 to 0.240 g
  bool inSafeX = (accelX >= SAFE_X_MIN && accelX <= SAFE_X_MAX);
  bool inSafeY = (accelY >= SAFE_Y_MIN && accelY <= SAFE_Y_MAX);
  bool newMpuAlert = !(inSafeX && inSafeY);

  // Trigger 5s buzzer on MPU balance breach (or when tilt is newly detected / ongoing)
  if (newMpuAlert && (!prevMpuBalanceAlert || now > mpuBuzzerEndTime)) {
    mpuBuzzerEndTime = now + BUZZER_ALARM_MS; // 5 seconds buzzer ON per breach event
    Serial.println("🚨 MPU6050 Balance Tilt Breach! Buzzer 5s ON.");
  }
  prevMpuBalanceAlert = mpuBalanceAlert = newMpuAlert;

  // 2. Read Vibration Sensor (Pin 27)
  bool currentVibState = (digitalRead(VIB_SENSOR_PIN) == HIGH);

  if (currentVibState) {
    if (!hw072Vibrating) {
      hw072Vibrating = true;
      hw072VibStart = now;
    }
    hw072VibDurationSec = (now - hw072VibStart) / 1000.0;

    // Detect pulse edge for count & repeated vibration detection
    if (lastVibState == LOW) {
      if (lastVibPulseTime > 0 && (now - lastVibPulseTime <= 3000)) {
        // 2nd pulse detected within 3 seconds -> REPEATED VIBRATION ALERT!
        repeatedVibAlert = true;
        repeatedBuzzerEndTime = now + 3000; // Buzzer ON for 3 seconds strictly on repeated vibration
        vibPulseCount = 2;
        lastVibPulseTime = 0; // Reset pulse timestamp
        Serial.println("🚨 REPEATED VIBRATION ALERT! 2nd vibration pulse within 3s -> Buzzer 3s ON.");
      } else {
        // 1st pulse -> Single vibration: NO ALARM, NO BUZZER!
        vibPulseCount = 1;
        lastVibPulseTime = now;
        Serial.println("ℹ️ Single Vibration Pulse #1 detected: Monitoring only (No alarm). Waiting for repeated pulse...");
      }
    }
  } else {
    hw072Vibrating = false;
    hw072VibDurationSec = 0.0;
  }
  lastVibState = currentVibState;

  // Auto-reset single pulse counter to 0 if no 2nd pulse occurs within 3 seconds (No alarm was triggered)
  if (lastVibPulseTime > 0 && (now - lastVibPulseTime > 3000)) {
    vibPulseCount = 0;
    lastVibPulseTime = 0;
    Serial.println("⏳ 3 seconds elapsed with single vibration -> Reset to 0 (No alarm triggered).");
  }

  // Clear repeated vibration alarm once 3-second buzzer timer completes
  if (repeatedVibAlert && now >= repeatedBuzzerEndTime) {
    repeatedVibAlert = false;
    vibPulseCount = 0;
  }

  // 4. Drive Actuators:
  // - Single vibration: No alarm, Green LED ON, Red LED OFF, Buzzer OFF
  // - Repeated vibration: Red LED ON, Green LED OFF, Buzzer ON for 3 seconds
  // - MPU6050 Balance Tilt breach: Red LED ON, Green LED OFF, Buzzer ON for 5 seconds
  bool mpuBuzzerOn = mpuBalanceAlert && (now < mpuBuzzerEndTime);
  bool repeatedBuzzerOn = repeatedVibAlert && (now < repeatedBuzzerEndTime);

  bool buzzerActive = mpuBuzzerOn || repeatedBuzzerOn;
  alertActive = mpuBalanceAlert || repeatedBuzzerOn;

  if (alertActive) {
    digitalWrite(GREEN_LED_PIN, LOW);
    digitalWrite(RED_LED_PIN, HIGH);
  } else {
    digitalWrite(GREEN_LED_PIN, HIGH);
    digitalWrite(RED_LED_PIN, LOW);
  }

  if (buzzerActive) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }

  delay(50);
}
