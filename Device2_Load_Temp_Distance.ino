/*
 * ============================================================================
 * ESP32 DEVICE D2: Roadway Deck - Load, Temperature & Ultrasonic Distance Node
 * mDNS Access: http://smartbridge-d2.local
 * ============================================================================
 * Hardware Pinouts (Exact from Test Code):
 * - DS18B20 Temperature Sensor      : Data -> GPIO 4
 * - Green Status LED                : GPIO 33
 * - Red Alert LED                   : GPIO 32
 * - Buzzer Output                   : GPIO 25
 * - HC-SR04 Ultrasonic Distance     : TRIG -> GPIO 5, ECHO -> GPIO 17
 * - HX711 Load Cell Module          : DT -> GPIO 18, SCK -> GPIO 19
 *
 * Alarm Conditions (Exact from Test Code):
 * - Temperature Alarm               : >= 31.0 °C
 * - Distance Alarm                  : <= 20.0 cm
 * - Weight Alarm                    : >= 3.0 kg
 * - Actuator Logic:
 *   - Any Alarm (highTemp || nearObject || overweight):
 *     - Green LED (Pin 33) -> LOW (OFF)
 *     - Red LED (Pin 32)   -> HIGH (ON)
 *     - Buzzer (Pin 25)    -> HIGH (ON)
 *   - Normal Condition:
 *     - Red LED (Pin 32)   -> LOW (OFF)
 *     - Buzzer (Pin 25)    -> LOW (OFF)
 *     - Green LED (Pin 33) -> HIGH if all valid sensors are normal, else LOW
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "HX711.h"

// Wi-Fi Credentials
const char* ssid     = "Student";
const char* password = "Learn@123";

// Hardware Pins (Exact from test code)
#define DS18B20_PIN 4

#define GREEN_LED   33
#define RED_LED     32
#define BUZZER      25

#define TRIG_PIN    5
#define ECHO_PIN    17

#define HX711_DT    18
#define HX711_SCK   19

// Alarm limits (Exact from test code)
#define TEMP_LIMIT       31.0
#define DIST_LIMIT       20.0
#define WEIGHT_LIMIT_KG  3.0

// Load Cell Calibration Factor
#define CALIBRATION_FACTOR 1.0

// Sensor Drivers
OneWire oneWire(DS18B20_PIN);
DallasTemperature sensors(&oneWire);
HX711 scale;

// Built-in ESP32 Web Server
WebServer server(80);

// Telemetry State
float temperature = 0.0;
bool tempValid = false;
bool highTemp = false;

float distance = -1.0;
bool distanceValid = false;
bool nearObject = false;

float weightKg = 0.0;
bool weightValid = false;
bool overweight = false;

bool alarmState = false;
bool allSensorsValid = false;

unsigned long lastSensorSampleTime = 0;
unsigned long lastSerialPrintTime = 0;
bool mdnsStarted = false;

int distFailCount = 0;

// Ultrasonic Distance Measurement with quick retry and echo settling
float readDistanceCM() {
  for (int retry = 0; retry < 2; retry++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(4);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    unsigned long duration = pulseIn(ECHO_PIN, HIGH, 35000UL);

    if (duration > 0) {
      float d = duration * 0.0343 / 2.0;
      if (d >= 2.0 && d <= 450.0) {
        return d;
      }
    }
    if (retry == 0) delay(10);
  }
  return -1.0;
}

// Native C++ JSON Builder
String buildJsonPayload() {
  String reason = "";
  if (highTemp) reason += "HIGH TEMPERATURE; ";
  if (nearObject) reason += "OBJECT WITHIN 20 CM; ";
  if (overweight) reason += "WEIGHT IS 3 KG OR MORE; ";

  String json = "{";
  json += "\"device\":2,";
  json += "\"temperature\":" + (tempValid ? String(temperature, 2) : "0.00") + ",";
  json += "\"tempValid\":" + String(tempValid ? "true" : "false") + ",";
  json += "\"highTemp\":" + String(highTemp ? "true" : "false") + ",";
  json += "\"tempLimit\":" + String(TEMP_LIMIT, 1) + ",";

  json += "\"distance\":" + (distanceValid ? String(distance, 2) : "-1.00") + ",";
  json += "\"distanceValid\":" + String(distanceValid ? "true" : "false") + ",";
  json += "\"nearObject\":" + String(nearObject ? "true" : "false") + ",";
  json += "\"distLimit\":" + String(DIST_LIMIT, 1) + ",";

  json += "\"weightKg\":" + (weightValid ? String(weightKg, 3) : "0.000") + ",";
  json += "\"weightValid\":" + String(weightValid ? "true" : "false") + ",";
  json += "\"overweight\":" + String(overweight ? "true" : "false") + ",";
  json += "\"weightLimit\":" + String(WEIGHT_LIMIT_KG, 1) + ",";

  json += "\"alarm\":" + String(alarmState ? "true" : "false") + ",";
  json += "\"isDanger\":" + String(alarmState ? "true" : "false") + ",";
  json += "\"allSensorsValid\":" + String(allSensorsValid ? "true" : "false") + ",";
  json += "\"sensorError\":" + String((!tempValid || !distanceValid || !weightValid) ? "true" : "false") + ",";

  json += "\"redLed\":" + String((digitalRead(RED_LED) == HIGH) ? "true" : "false") + ",";
  json += "\"greenLed\":" + String((digitalRead(GREEN_LED) == HIGH) ? "true" : "false") + ",";
  json += "\"buzzer\":" + String((digitalRead(BUZZER) == HIGH) ? "true" : "false") + ",";
  json += "\"alarmReason\":\"" + reason + "\"";
  json += "}";
  return json;
}

// HTTP API Handlers with CORS
void handleApiData() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  server.send(200, "application/json", buildJsonPayload());
}

void handleApiTare() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "*");
  if (scale.is_ready()) {
    scale.tare(5);
    server.send(200, "application/json", "{\"status\":\"success\",\"message\":\"Load cell tared to 0.00 kg\"}");
  } else {
    server.send(500, "application/json", "{\"status\":\"error\",\"message\":\"Scale not ready\"}");
  }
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
      Serial.print("📡 Device D2 IP Address : ");
      Serial.println(WiFi.localIP());
      if (MDNS.begin("smartbridge-d2")) {
        MDNS.addService("http", "tcp", 80);
        mdnsStarted = true;
        Serial.println("✅ mDNS Active         : http://smartbridge-d2.local");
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

  // Pin Configuration (Exact from test code)
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(BUZZER, LOW);

  // Sensor Initialization (Exact from test code)
  sensors.begin();
  sensors.setResolution(12);
  sensors.setWaitForConversion(false); // Non-blocking: requestTemperatures() returns immediately
  sensors.requestTemperatures();

  scale.begin(HX711_DT, HX711_SCK);
  scale.set_scale(CALIBRATION_FACTOR);
  scale.tare();

  Serial.println();
  Serial.println("==================================================");
  Serial.println("ESP32 TEMPERATURE + DISTANCE + WEIGHT (DEVICE D2)");
  Serial.println("Temperature alarm: >= 31.0 C");
  Serial.println("Distance alarm: <= 20.0 cm");
  Serial.println("Weight alarm: >= 3.0 kg");
  Serial.println("Access URL: http://smartbridge-d2.local");
  Serial.println("==================================================");

  // Wi-Fi Connection
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("smartbridge-d2");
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
  server.on("/api/tare", HTTP_POST, handleApiTare);
  server.on("/api/tare", HTTP_OPTIONS, handleOptions);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("✅ Built-in Web Server active on port 80");
}

void loop() {
  checkWiFiAndMDNS();
  server.handleClient();

  unsigned long currentMillis = millis();

  // Non-blocking sensor polling interval (~400ms)
  if (currentMillis - lastSensorSampleTime >= 400) {
    lastSensorSampleTime = currentMillis;

    // 1. Read temperature (non-blocking DS18B20)
    float t = sensors.getTempCByIndex(0);
    tempValid = (t != DEVICE_DISCONNECTED_C && !isnan(t));
    if (tempValid) {
      temperature = t;
    }
    highTemp = tempValid && (temperature >= TEMP_LIMIT);
    sensors.requestTemperatures(); // Trigger next conversion asynchronously

    // 2. Read ultrasonic distance with noise filter
    float rawDist = readDistanceCM();
    if (rawDist > 0) {
      distance = rawDist;
      distanceValid = true;
      distFailCount = 0;
    } else {
      distFailCount++;
      if (distFailCount >= 3) {
        distanceValid = false;
        distance = -1.0;
      }
    }
    nearObject = distanceValid && (distance <= DIST_LIMIT);

    // 3. Read load cell weight (1 sample to maintain web server speed)
    weightValid = scale.is_ready();
    if (weightValid) {
      weightKg = scale.get_units(1) / 1000.0;
      overweight = (weightKg >= WEIGHT_LIMIT_KG);
    }

    // 4. Alarm evaluation (Exact from test code)
    alarmState = highTemp || nearObject || overweight;
    allSensorsValid = tempValid && distanceValid && weightValid;

    if (alarmState) {
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(RED_LED, HIGH);
      digitalWrite(BUZZER, HIGH);
    } else {
      digitalWrite(RED_LED, LOW);
      digitalWrite(BUZZER, LOW);
      digitalWrite(GREEN_LED, allSensorsValid ? HIGH : LOW);
    }
  }

  // Periodic Serial Output matching user's exact test format (Every 1000ms)
  if (currentMillis - lastSerialPrintTime >= 1000) {
    lastSerialPrintTime = currentMillis;

    Serial.println("--------------------------------------");

    // Display weight
    if (weightValid) {
      Serial.print("Weight: ");
      Serial.print(weightKg, 3);
      Serial.println(" kg");
    } else {
      Serial.println("ERROR: HX711 NOT READY");
    }

    // Display temperature
    if (tempValid) {
      Serial.print("Temperature: ");
      Serial.print(temperature, 2);
      Serial.println(" C");
    } else {
      Serial.println("ERROR: DS18B20 NOT DETECTED");
    }

    // Display distance
    if (distanceValid) {
      Serial.print("Distance: ");
      Serial.print(distance, 2);
      Serial.println(" cm");
    } else {
      Serial.println("ERROR: Ultrasonic echo not detected");
    }

    // Alarm alerts
    if (alarmState) {
      if (highTemp) {
        Serial.println("ALARM: HIGH TEMPERATURE!");
      }
      if (nearObject) {
        Serial.println("ALARM: OBJECT WITHIN 20 CM!");
      }
      if (overweight) {
        Serial.println("ALARM: WEIGHT IS 3 KG OR MORE!");
      }
      Serial.println("RED LED ON - BUZZER ON");
    } else {
      if (allSensorsValid) {
        Serial.println("NORMAL CONDITION");
      }
    }

    Serial.println("--------------------------------------");
  }

  server.handleClient();
  delay(2);
}
