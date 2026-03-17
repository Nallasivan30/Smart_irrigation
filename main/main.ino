/* Connections
Relay. D3
Btn.   D7
Soil.  A0
PIR.   D5
SDA.   D2
SCL.   D1 
Temp.  D4
Buzzer D6
*/

#include "secrets.h"
#define BLYNK_PRINT Serial

// Includes
#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <DHT.h>

#include <ESP8266HTTPClient.h>
#include <ArduinoJson.h>

// LCD & Sensors
LiquidCrystal_PCF8574 lcd(0x27); // I2C address 0x3F
DHT dht(D4, DHT11);
BlynkTimer timer;

// WiFi credentials
char ssid[] = WIFI_SSID;
char pass[] = WIFI_PASS;

// Component pins
#define soil A0
#define PIR D5
#define RELAY_PIN_1 D3
#define PUSH_BUTTON_1 D7
#define VPIN_BUTTON_1 V12
#define BUZZER_PIN D6
#define PIR_STABILIZATION_TIME 10000 // 10 seconds for PIR to stabilize
#define PIR_DEBOUNCE_TIME 200 // 200ms debounce time

#define RELAY_ON LOW
#define RELAY_OFF HIGH

// Global variables
int relay1State = RELAY_OFF;
int PIR_ToggleValue = 0;
bool manualMode = false;
unsigned long lastManualActionTime = 0;
const unsigned long manualModeTimeout = 30000;
unsigned long lastButtonPress = 0;
const unsigned long debounceDelay = 200;
bool motionDetected = false;
unsigned long lastMotionTime = 0;
const unsigned long motionTimeout = 5000;
const unsigned long buzzerDuration = 2000;

bool lastPIRState = LOW;
unsigned long lastPIRTrigger = 0;
const unsigned long PIR_COOLDOWN = 5000; // 5 seconds cooldown between detections
const unsigned long PIR_COOLDOWN = 5000; // 5 seconds cooldown between detections

long BUZZER_ON_TIME = 2000; // 2 seconds buzzer duration

const unsigned long WEATHER_UPDATE_INTERVAL = 18000;


const int MOISTURE_THRESHOLD_LOW = 30;
const int MOISTURE_THRESHOLD_HIGH = 35;

void DHT11sensor();
void soilMoistureSensor();
void checkPhysicalButton();
void checkPIRSensor();
void updateRelayState(int newState);
void soilMoistureControl(int moistureValue);
void PIRsensor();

void setup() {
  Serial.begin(9600);
  Wire.begin(D2, D1); // I2C initialization (SDA, SCL)

  // LCD initialization
  lcd.begin(16, 2);
  lcd.setBacklight(255); // max brightness
  lcd.setCursor(0, 0);
  lcd.print("Initializing...");

  // Pin modes
  pinMode(PIR, INPUT);
  pinMode(RELAY_PIN_1, OUTPUT);
  pinMode(PUSH_BUTTON_1, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Initialize DHT sensor
  dht.begin();

  // Start with motor ON initially
  relay1State = RELAY_ON;
  digitalWrite(RELAY_PIN_1, relay1State);

  // Initial sensor stabilization delay
  delay(PIR_STABILIZATION_TIME); // Let PIR stabilize

  // Take initial moisture reading
  int initialMoisture = analogRead(soil);
  initialMoisture = map(initialMoisture, 0, 1023, 0, 100);
  initialMoisture = constrain(initialMoisture, 0, 100);

  // Set initial motor state based on soil moisture
  if (initialMoisture < MOISTURE_THRESHOLD_LOW) {
    updateRelayState(RELAY_ON);
    Serial.println("Initial state: Soil Dry - Motor ON");
  } else {
    updateRelayState(RELAY_OFF);
    Serial.println("Initial state: Soil Moist - Motor OFF");
  }

  // Connect to Blynk
  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS, "blynk.cloud", 80);

  // Startup animation
  for (int a = 0; a < 5; a++) {
    lcd.setCursor(a + 11, 1);
    lcd.print(".");
    delay(500);
  }

  // Initial display
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("T:--- H:---");
  lcd.setCursor(0, 1);
  lcd.print("S:");
  lcd.print(initialMoisture);
  lcd.print("% ");
  lcd.setCursor(11, 1);
  lcd.print(relay1State == RELAY_ON ? "W:OFF " : "W:ON");

  // Setup timers
  timer.setInterval(2000L, DHT11sensor);
  timer.setInterval(1000L, soilMoistureSensor);
  timer.setInterval(100L, checkPhysicalButton);
  timer.setInterval(100L, checkPIRSensor);
  timer.setInterval(100L, PIRsensor);

  timer.setInterval(WEATHER_UPDATE_INTERVAL, getWeatherData);

  Serial.println("System initialized");
  Serial.println("PIR Sensor Stabilizing...");
}

void DHT11sensor() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (isnan(h) || isnan(t)) {
    Serial.println("Failed to read from DHT sensor!");
    return;
  }

  Serial.print("Temperature: ");
  Serial.print(t);
  Serial.print(" °C, Humidity: ");
  Serial.print(h);
  Serial.println(" %");

  Blynk.virtualWrite(V0, t);
  Blynk.virtualWrite(V1, h);

  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(t);
  lcd.setCursor(8, 0);
  lcd.print("H:");
  lcd.print(h);
}

void updateRelayState(int newState) {
  if (relay1State != newState) {
    relay1State = newState;
    digitalWrite(RELAY_PIN_1, relay1State);
    Blynk.virtualWrite(VPIN_BUTTON_1, relay1State);
    lcd.setCursor(11, 1);
    lcd.print(relay1State == RELAY_ON ? "W:ON " : "W:OFF");
  }
}

void soilMoistureControl(int moistureValue) {
  if (manualMode) {
    if (millis() - lastManualActionTime > manualModeTimeout) {
      manualMode = false;
      Serial.println("Returning to auto mode");
    } else {
      return; // Skip automatic control while in manual mode
    }
  }

  // Automatic control logic
  if (moistureValue < MOISTURE_THRESHOLD_LOW) {
    if (relay1State != RELAY_ON) {
      updateRelayState(RELAY_ON);
      Serial.print("Soil Dry (");
      Serial.print(moistureValue);
      Serial.println("%) - Motor ON (Auto)");
    }
  } else if (moistureValue > MOISTURE_THRESHOLD_HIGH) {
    if (relay1State != RELAY_OFF) {
      updateRelayState(RELAY_OFF);
      Serial.print("Soil Moist (");
      Serial.print(moistureValue);
      Serial.println("%) - Motor OFF (Auto)");
    }
  }
}

void soilMoistureSensor() {
  int value = analogRead(soil);
  value = map(value, 0, 1023, 0, 100);  // 0 (dry) → 100 (wet)
  value = (value - 100) * -1;
  value = constrain(value, 0, 100);

  Blynk.virtualWrite(V3, value);
  lcd.setCursor(0, 1);
  lcd.print("S:");
  lcd.print(value);
  lcd.print("% ");

  soilMoistureControl(value);
}

void checkPIRSensor() {
  if (PIR_ToggleValue == 1) { // Only if PIR is enabled in Blynk
    bool currentPIRState = digitalRead(PIR);
    
    // Detect rising edge (motion just detected)
    if (currentPIRState == HIGH && lastPIRState == LOW) {
      // Only trigger if cooldown period has passed
      if (millis() - lastPIRTrigger > PIR_COOLDOWN) {
        motionDetected = true;
        lastMotionTime = millis();
        lastPIRTrigger = millis();
        
        // Activate buzzer
        digitalWrite(BUZZER_PIN, HIGH);
        
        // Send Blynk notifications
        Blynk.virtualWrite(V5, 255); // Turn on LED widget
        Blynk.logEvent("pirmotion", "WARNING! Motion Detected!");
        Serial.println("Genuine Motion Detected!");
      }
    }
    
    // Turn off buzzer after duration
    if (motionDetected && millis() - lastMotionTime > BUZZER_ON_TIME) {
      digitalWrite(BUZZER_PIN, LOW);
    }
    
    // Reset motion state after timeout
    if (motionDetected && millis() - lastMotionTime > PIR_COOLDOWN) {
      motionDetected = false;
      Blynk.virtualWrite(V5, 0); // Turn off LED widget
    }
    
    lastPIRState = currentPIRState;
  } else {
    // Ensure everything is off when PIR is disabled
    if (motionDetected) {
      motionDetected = false;
      digitalWrite(BUZZER_PIN, LOW);
      Blynk.virtualWrite(V5, 0); // Turn off LED widget
    }
  }
}

void PIRsensor() {
  if (PIR_ToggleValue == 1) {
    lcd.setCursor(5, 1);
    lcd.print(motionDetected ? "M:ACT" : "M:ON ");
  } else {
    lcd.setCursor(5, 1);
    lcd.print("M:OFF");
  }
}

BLYNK_WRITE(V6) {
  PIR_ToggleValue = param.asInt();
  Serial.print("PIR Toggle: ");
  Serial.println(PIR_ToggleValue);
  
  // Reset motion state when toggling PIR
  motionDetected = false;
  digitalWrite(BUZZER_PIN, LOW);
  Blynk.virtualWrite(V5, 0); // Ensure LED is off
}

BLYNK_CONNECTED() {
  Blynk.syncVirtual(VPIN_BUTTON_1);
  Blynk.syncVirtual(V6); // Sync PIR toggle state
}

BLYNK_WRITE(VPIN_BUTTON_1) {
  int newState = param.asInt();
  updateRelayState(newState);
  manualMode = true;
  lastManualActionTime = millis();
  Serial.print("Manual control via Blynk: Motor ");
  Serial.println(relay1State ? "ON" : "OFF");
}

void checkPhysicalButton() {
  static int lastButtonState = HIGH;
  int currentButtonState = digitalRead(PUSH_BUTTON_1);

  if (currentButtonState != lastButtonState) {
    if (millis() - lastButtonPress > debounceDelay) {
      lastButtonPress = millis();

      if (currentButtonState == LOW) {
        updateRelayState(!relay1State);
        manualMode = true;
        lastManualActionTime = millis();
        Serial.print("Physical Button Pressed: Motor ");
        Serial.println(relay1State ? "ON" : "OFF");
      }
    }
  }
  lastButtonState = currentButtonState;
}
void getWeatherData() {
  if (WiFi.status() == WL_CONNECTED) {
    WiFiClient client;  // Create WiFiClient object
    HTTPClient http;
    
    String url = "http://api.openweathermap.org/data/2.5/weather?q=" + 
                 CITY_NAME + "," + COUNTRY_CODE + 
                 "&appid=" + OPENWEATHER_API_KEY + 
                 "&units=metric"; // For Celsius
    
    // Use the new begin() method with WiFiClient
    if (http.begin(client, url)) {  // New recommended way
      int httpCode = http.GET();
      
      if (httpCode == HTTP_CODE_OK) {
        String payload = http.getString();
        DynamicJsonDocument doc(1024);
        deserializeJson(doc, payload);
        
        float outdoorTemp = doc["main"]["temp"];
        float humidity = doc["main"]["humidity"];
        
        Serial.println("\n[OpenWeatherMap Data]");
        Serial.println("City: " + CITY_NAME + ", " + COUNTRY_CODE);
        Serial.println("Outdoor Temperature: " + String(outdoorTemp) + "°C");
        Serial.println("Outdoor Humidity: " + String(humidity) + "%");
        
        // Compare with DHT11 readings
        float indoorTemp = dht.readTemperature();
        if (!isnan(indoorTemp)) {
          Serial.println("Indoor Temperature: " + String(indoorTemp) + "°C");
          Serial.println("Temperature Difference: " + String(outdoorTemp - indoorTemp) + "°C");
        }
      } else {
        Serial.println("Failed to get weather data. HTTP error: " + String(httpCode));
      }
      http.end();
    } else {
      Serial.println("Failed to connect to weather API");
    }
  } else {
    Serial.println("Weather update skipped - WiFi not connected");
  }
}
void loop() {
  Blynk.run();
  timer.run();
}
