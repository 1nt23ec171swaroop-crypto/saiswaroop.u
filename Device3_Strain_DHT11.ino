/*
 * ============================================================================
 * ESP32 DEVICE D3: Smart Bridge Flex, Wind & DHT11 Telemetry Node
 * mDNS Access: http://smartbridge-d3.local
 * ============================================================================
 * Hardware Pinouts (Verified PCB Wiring):
 * - Flex Sensor (Analog Input)      : GPIO 34 (ADC1_CH6, 12-bit, Smoothed)
 * - Wind Sensor (Digital Input)     : GPIO 35 (Digital Pulse Anemometer, Monitoring Only)
 * - DHT11 Sensor (Temp & Humidity)  : GPIO 4
 * - Green Status LED                : GPIO 19 (ON in Safe State)
 * - Red Alert LED                   : GPIO 5  (ON in Alarm State)
 * - Buzzer Output                   : GPIO 18 (5s Alarm on Flex Breach)
 *
 * Rules:
 * - Wi-Fi SSID                     : "Student"
 * - Wi-Fi Password                 : "Learn@123"
 * - Flex Sensor (Pin 34):
 *   - Safe Range: 2900 to 3100 ADC (16-sample smoothed average)
 *   - Breach: < 2900 OR > 3100 ADC
 * - Wind Sensor (Digital Pin 35):
 *   - Strictly MONITORING ONLY (No buzzer/LED alarm triggered by wind)
 *   - Displays real-time pulses per second and calculated km/h
 * - DHT11 Sensor (Digital Pin 4):
 *   - Strictly REAL-TIME MONITORING ONLY (No buzzer/LED alarm triggered by temp or humidity)
 *   - Displays real-time temperature (°C) and relative humidity (%)
 * - Actuator Logic:
 *   - ALARM ONLY ON FLEX SENSOR:
 *     - SAFE (Flex in 2900-3100):
 *       - Green LED (Pin 19) -> ON (HIGH)
 *       - Red LED (Pin 5)    -> OFF (LOW)
 *       - Buzzer (Pin 18)    -> OFF (LOW)
 *     - ALARM (Flex < 2900 OR > 3100):
 *       - Green LED (Pin 19) -> OFF (LOW)
 *       - Red LED (Pin 5)    -> ON (HIGH)
 *       - Buzzer (Pin 18)    -> ON for up to 5 seconds, cuts off immediately when back in safe range
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DHT.h>

// Wi-Fi Credentials
const char* ssid     = "Student";
const char* password = "Learn@123";

// Hardware Pins (Verified with PCB wiring)
#define DHTPIN        4   // DHT11 Data Pin
#define DHTTYPE       DHT11

#define FLEX_PIN      34  // Flex Sensor Analog Pin (ADC)
#define WIND_PIN      35  // Wind Sensor Digital Pin (Input, Monitoring Only)

#define GREEN_LED     19  // Green Status LED -> GPIO 19 (ON when SAFE)
#define RED_LED       5   // Red Alert LED    -> GPIO 5  (ON when ALARM)
#define BUZZER        18  // Buzzer Output    -> GPIO 18 (5s on ALARM)

// Thresholds
#define FLEX_MIN_SAFE    2900
#define FLEX_MAX_SAFE    3100
#define BUZZER_ALARM_MS  5000  // Buzzer sounds for 5 seconds on confirmed breach

// Initialize DHT Sensor Driver
DHT dht(DHTPIN, DHTTYPE);

// Built-in ESP32 Web Server
WebServer server(80);

// Telemetry State
float temperatureC = 0.0;
float humidity = 0.0;
int flexValue = 3000;
bool dhtError = false;

bool flexSafe = true;
bool flexAlert = false;

unsigned long buzzerAlarmEndTime = 0;
bool buzzerActiveState = false;

// Debounce counter for flex ADC
int breachConfirmationCount = 0;
const int BREACH_CONFIRMATION_THRESHOLD = 3;

// Wind Sensor State (Digital Pulse Engine - Monitoring Only)
volatile unsigned long windTransitions = 0;
int lastWindPinState = HIGH;
unsigned long lastWindEdgeMicros = 0;

unsigned long windSpeedPulses = 0;
float windSpeedKmh = 0.0;
int windRawDigital = 0;
unsigned long lastWindCalcTime = 0;

unsigned long lastFlexReadTime = 0;
unsigned long lastDhtReadTime = 0;
unsigned long lastSerialPrintTime = 0;
bool mdnsStarted = false;

// 20-sample trimmed-mean oversampled ADC read:
// Discards top 4 and bottom 4 samples (eliminating Wi-Fi RF power drops/spikes) and averages middle 12
int readFilteredFlexSensor() {
  const int NUM_SAMPLES = 20;
  int samples[NUM_SAMPLES];

  for (int i = 0; i < NUM_SAMPLES; i++) {
    samples[i] = analogRead(FLEX_PIN);
    delayMicroseconds(100);
  }

  // Insertion sort (fast & lightweight for N=20)
  for (int i = 1; i < NUM_SAMPLES; i++) {
    int key = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > key) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = key;
  }

  // Trim 4 lowest and 4 highest samples, average middle 12
  long sum = 0;
  for (int i = 4; i < 16; i++) {
    sum += samples[i];
  }
  return (int)(sum / 12);
}

// Read Flex Sensor and update sustained breach debounce logic (Called every 150ms)
void readFlexSensor() {
  int rawFiltered = readFilteredFlexSensor();

  // Exponential Moving Average (EMA) to prevent single-count jitter around 2900/3100
  if (flexValue <= 0) {
    flexValue = rawFiltered;
  } else {
    flexValue = (int)(0.70f * (float)flexValue + 0.30f * (float)rawFiltered + 0.5f);
  }

  unsigned long currentMillis = millis();

  // Breach confirmation debounce (Evaluated strictly once per 150ms sensor read):
  // Requires 3 consecutive 150ms out-of-range samples (450ms sustained bend) to confirm alarm
  if (flexValue < FLEX_MIN_SAFE || flexValue > FLEX_MAX_SAFE) {
    breachConfirmationCount++;
    if (breachConfirmationCount >= BREACH_CONFIRMATION_THRESHOLD) {
      if (!buzzerActiveState) {
        buzzerActiveState = true;
        buzzerAlarmEndTime = currentMillis + BUZZER_ALARM_MS;
      }
    }
  } else {
    // SAFE STATUS (2900 - 3100 ADC):
    // Immediately cancel breach debounce and immediately terminate any active buzzer alarm!
    breachConfirmationCount = 0;
    buzzerActiveState = false;
    buzzerAlarmEndTime = 0;
  }
}

// Digital Wind Sensor Edge Detection (Monitoring Only)
void sampleWindDigital() {
  int currentPinState = digitalRead(WIND_PIN);
  windRawDigital = currentPinState;
  unsigned long nowMicros = micros();

  // Detect state transition with 1.5ms debounce
  if (currentPinState != lastWindPinState) {
    if (nowMicros - lastWindEdgeMicros > 1500) {
      lastWindEdgeMicros = nowMicros;
      windTransitions++;
    }
    lastWindPinState = currentPinState;
  }

  // Calculate wind speed in 1-second rolling windows (for monitoring)
  unsigned long nowMillis = millis();
  if (nowMillis - lastWindCalcTime >= 1000) {
    lastWindCalcTime = nowMillis;

    // 1 full cycle consists of 2 transitions (HIGH->LOW and LOW->HIGH)
    windSpeedPulses = windTransitions / 2;
    windTransitions = 0;

    if (windSpeedPulses == 0) {
      windSpeedKmh = 0.0;
    } else {
      // 1 pulse/sec is ~2.5 km/h
      windSpeedKmh = (float)windSpeedPulses * 2.5;
    }
  }
}

// Read DHT11 non-blockingly every 2.5 seconds (prevents CPU interrupt stalls)
void readDHT11() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (isnan(t) || isnan(h)) {
    dhtError = true;
  } else {
    dhtError = false;
    temperatureC = t;
    humidity = h;
  }
}

// Native C++ JSON Payload Builder
String buildJsonPayload() {
  unsigned long now = millis();
  bool instantSafe = (flexValue >= FLEX_MIN_SAFE && flexValue <= FLEX_MAX_SAFE);
  bool buzzerIsSounding = (!instantSafe) && buzzerActiveState && (now < buzzerAlarmEndTime);
  bool isAlert = (!instantSafe) && (flexAlert || buzzerIsSounding || (digitalRead(RED_LED) == HIGH));

  String json = "{";
  json += "\"device\":3,";
  json += "\"flexValue\":" + String(flexValue) + ",";
  json += "\"flexMinSafe\":" + String(FLEX_MIN_SAFE) + ",";
  json += "\"flexMaxSafe\":" + String(FLEX_MAX_SAFE) + ",";
  json += "\"flexAlert\":" + String(isAlert ? "true" : "false") + ",";
  json += "\"flexSafe\":" + String((instantSafe && !isAlert) ? "true" : "false") + ",";
  json += "\"windValue\":" + String(windSpeedPulses) + ",";
  json += "\"windPulses\":" + String(windSpeedPulses) + ",";
  json += "\"windSpeedKmh\":" + String(windSpeedKmh, 1) + ",";
  json += "\"windDigital\":" + String(windRawDigital) + ",";
  json += "\"strain\":" + String(flexValue) + ",";
  json += "\"temperature\":" + String(temperatureC, 1) + ",";
  json += "\"humidity\":" + String(humidity, 1) + ",";
  json += "\"sensorError\":" + String(dhtError ? "true" : "false") + ",";
  json += "\"isDanger\":" + String(isAlert ? "true" : "false") + ",";
  json += "\"alarmStatus\":" + String(isAlert ? "\"ON\"" : "\"OFF\"") + ",";
  json += "\"redLed\":" + String((!instantSafe && digitalRead(RED_LED) == HIGH) ? "true" : "false") + ",";
  json += "\"greenLed\":" + String((instantSafe || digitalRead(GREEN_LED) == HIGH) ? "true" : "false") + ",";
  json += "\"buzzer\":" + String(buzzerIsSounding ? "true" : "false");
  json += "}";
  return json;
}

// HTTP API Endpoint Handlers with Full CORS Support
void handleApiData() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  server.send(200, "application/json", buildJsonPayload());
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

void checkWiFiAndMDNS() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!mdnsStarted) {
      Serial.println("\n✅ Wi-Fi Connected successfully to network 'Student'.");
      Serial.print("📡 Device D3 IP Address : ");
      Serial.println(WiFi.localIP());
      if (MDNS.begin("smartbridge-d3")) {
        MDNS.addService("http", "tcp", 80);
        mdnsStarted = true;
        Serial.println("✅ mDNS Active         : http://smartbridge-d3.local");
      }
    }
  } else {
    mdnsStarted = false;
    static unsigned long lastReconnect = 0;
    if (millis() - lastReconnect > 5000) {
      lastReconnect = millis();
      Serial.println("🔄 Wi-Fi disconnected. Reconnecting to 'Student'...");
      WiFi.reconnect();
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Configure Flex Pin 34 as 12-bit ADC (11dB attenuation ~3.3V)
  analogReadResolution(12);
  analogSetPinAttenuation(FLEX_PIN, ADC_11db);

  // Configure Pin 35 strictly as DIGITAL INPUT
  pinMode(WIND_PIN, INPUT);

  // Configure Actuator Pins: Green = Pin 19, Red = Pin 5, Buzzer = Pin 18
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  // Initial State: Safe (Green ON, Red & Buzzer strictly OFF)
  digitalWrite(GREEN_LED, HIGH);
  digitalWrite(RED_LED, LOW);
  digitalWrite(BUZZER, LOW);

  // Initialize DHT11 Sensor on Pin 4
  dht.begin();

  Serial.println("\n=======================================================");
  Serial.println("  ESP32 DEVICE D3: FLEX ALARM (2900-3100) + WIND MONITOR");
  Serial.println("  Access URL: http://smartbridge-d3.local");
  Serial.println("  Hardware Pins: Green=19, Red=5, Buzzer=18, Flex=34, Wind=35, DHT11=4");
  Serial.println("=======================================================");

  // Connect Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("smartbridge-d3");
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

  // Web Server Routes
  server.on("/api/data", HTTP_GET, handleApiData);
  server.on("/api/data", HTTP_OPTIONS, handleOptions);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("✅ Built-in Web Server active on port 80");
}

void loop() {
  checkWiFiAndMDNS();
  server.handleClient();

  // Continuous digital wind sampling every loop iteration (Monitoring only)
  sampleWindDigital();

  unsigned long currentMillis = millis();

  // Read Flex sensor every 150ms
  if (currentMillis - lastFlexReadTime >= 150) {
    lastFlexReadTime = currentMillis;
    readFlexSensor();
  }

  // Read DHT11 non-blockingly every 2500ms
  if (currentMillis - lastDhtReadTime >= 2500) {
    lastDhtReadTime = currentMillis;
    readDHT11();
  }

  // ALARM CONTROL: FLEX SENSOR ONLY (Safe: 2900 - 3100)
  // Wind Sensor is strictly for monitoring and will NEVER trigger alarm
  bool instantOutOfRange = (flexValue < FLEX_MIN_SAFE || flexValue > FLEX_MAX_SAFE);

  if (!instantOutOfRange) {
    // SAFE STATE: Green LED ON, Red LED strictly OFF, Buzzer strictly OFF
    buzzerActiveState = false;
    buzzerAlarmEndTime = 0;
    breachConfirmationCount = 0;
    flexAlert = false;
    flexSafe = true;
    digitalWrite(GREEN_LED, HIGH);  // Green LED (Pin 19) -> ON
    digitalWrite(RED_LED, LOW);    // Red LED (Pin 5)    -> OFF
    digitalWrite(BUZZER, LOW);     // Buzzer (Pin 18)    -> Strictly OFF
  } else {
    // ALARM STATE: Flex sensor is genuinely out of range (<2900 or >3100)
    bool buzzerIsSounding = buzzerActiveState && (currentMillis < buzzerAlarmEndTime);
    if (buzzerActiveState && (currentMillis >= buzzerAlarmEndTime)) {
      buzzerActiveState = false; // 5-second alarm duration elapsed
    }

    flexAlert = true;
    flexSafe = false;
    digitalWrite(GREEN_LED, LOW);   // Green LED (Pin 19) -> OFF
    digitalWrite(RED_LED, HIGH);   // Red LED (Pin 5)    -> ON
    digitalWrite(BUZZER, buzzerIsSounding ? HIGH : LOW);
  }

  // Serial Monitor Output every 2.5 seconds
  if (currentMillis - lastSerialPrintTime >= 2500) {
    lastSerialPrintTime = currentMillis;
    Serial.println("\n-------------------------------------------------------");
    Serial.print("📏 Flex Sensor ADC (Pin 34) : "); Serial.print(flexValue);
    if (flexSafe) {
      Serial.println("  ✅ [STATUS: SAFE (In 2900 - 3100 Range)]");
    } else {
      unsigned long remainingMs = (currentMillis < buzzerAlarmEndTime) ? (buzzerAlarmEndTime - currentMillis) : 0;
      Serial.print("  🔴 [FLEX ALARM: Out of 2900 - 3100 Range! Buzzer ON (");
      Serial.print(remainingMs / 1000);
      Serial.println("s left)]");
    }

    Serial.print("💨 Wind Sensor (Pin 35)     : ");
    Serial.print(windSpeedPulses);
    Serial.print(" pulses/s (");
    Serial.print(windSpeedKmh, 1);
    Serial.println(" km/h)  [MONITORING ONLY]");

    if (dhtError) {
      Serial.println("❌ DHT11 Sensor Error! (Check Pin 4)");
    } else {
      Serial.print("🌡️ DHT11 Temperature      : "); Serial.print(temperatureC, 1); Serial.println(" °C  [MONITORING ONLY]");
      Serial.print("💧 DHT11 Humidity         : "); Serial.print(humidity, 1); Serial.println(" %  [MONITORING ONLY]");
    }

    Serial.print("🚦 Node D3 Actuators       : Green LED (Pin 19) = ");
    Serial.print(digitalRead(GREEN_LED) == HIGH ? "ON" : "OFF");
    Serial.print(" | Red LED (Pin 5) = ");
    Serial.print(digitalRead(RED_LED) == HIGH ? "ON" : "OFF");
    Serial.print(" | Buzzer (Pin 18) = ");
    Serial.println(digitalRead(BUZZER) == HIGH ? "SOUNDING (5s)" : "OFF");
    Serial.println("-------------------------------------------------------");
  }

  delay(2);
}
