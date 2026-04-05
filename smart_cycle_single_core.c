/*
 * =====================================================
 * Smart Cycle - Single Core Architecture (ESP32)
 * =====================================================
 * SIMPLIFIED SINGLE-CORE DESIGN
 * - No dual-core complexity
 * - Sequential execution (like working test)
 * - Clean module separation
 * - Non-blocking operations
 * - Proven WiFi/Telegram code from test
 * 
 * Features:
 * - Dual Reed Switch speed measurement
 * - Gyro-based theft detection in lock mode
 * - GPS tracking (NEO-6M) - optional, non-blocking
 * - I2C LCD display
 * - Buzzer alarm (5s timeout)
 * - Bluetooth lock/unlock control
 * - WiFi + Telegram alerts (single core)
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include <TinyGPS++.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// =====================================================
// CONFIGURATION
// =====================================================
// Physical constants
#define WHEEL_CIRCUMFERENCE_M 2.1

// WiFi & Telegram
#define WIFI_SSID          "Tel_Laga"
#define WIFI_PASSWORD      "kuet_cse_418_Tel_Laga"
#define TELEGRAM_BOT_TOKEN "8420555116:AAHYOZOiemEQLz0BqoP74xZNNdRNDCk2nQ8"
#define TELEGRAM_CHAT_ID   "5569331875"

// GPS Configuration
#define GPS_ENABLED            true
#define GPS_RX_PIN             16
#define GPS_TX_PIN             17
#define GPS_BAUD_RATE          9600
#define GPS_UPDATE_INTERVAL_MS 60000   // 1 minute
#define GPS_READ_INTERVAL_MS   1000    // Read GPS every 1 second

// Pin Configuration
#define REED_A_PIN           18
#define REED_B_PIN           19
#define BUZZER_PIN           26
#define I2C_SDA              21
#define I2C_SCL              22

// Timing Constants
#define POLL_INTERVAL_MS        50
#define MIN_PULSE_GAP_MS        300
#define DISPLAY_UPDATE_MS       500
#define MAX_TIME_NO_PULSE_MS    3000
#define MAX_REASONABLE_SPEED    50.0
#define GYRO_CHECK_INTERVAL_MS  100
#define BUZZER_PULSE_MS         200
#define BUZZER_TIMEOUT_MS       5000

// Theft Detection
#define MOTION_THRESHOLD_G      0.5
#define TILT_THRESHOLD_DEG      20.0
#define GYRO_THRESHOLD_DPS      30.0
#define MOTION_HISTORY_SIZE     10
#define SUSTAINED_MOTION_COUNT  5

// Telegram Update Intervals
#define TELEGRAM_CHECK_INTERVAL_MS 2000  // Check for alerts every 2 seconds

// Bluetooth
#define BT_DEVICE_NAME        "SmartCycle_ESP32"
#define CMD_LOCK              "LOCK"
#define CMD_UNLOCK            "UNLOCK"
#define CMD_STATUS            "STATUS"
#define CMD_RESET             "RESET"
#define CMD_SPEED             "SPEED"

// History
#define HISTORY_SIZE            20

// Check Bluetooth availability
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled!
#endif

// =====================================================
// HARDWARE OBJECTS
// =====================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_MPU6050 mpu;
BluetoothSerial SerialBT;
TinyGPSPlus gps;
HardwareSerial GPS_Serial(2);

// =====================================================
// SYSTEM STATE
// =====================================================
enum SystemMode {
  MODE_UNLOCKED,
  MODE_LOCKED
};

SystemMode currentMode = MODE_UNLOCKED;

// WiFi & Network
bool wifiConnected = false;
bool wifiInitialized = false;

// GPS State
struct GPSData {
  double latitude;
  double longitude;
  float altitude;
  float speed;
  int satellites;
  bool valid;
  unsigned long lastUpdate;
};
GPSData currentGPS = {0, 0, 0, 0, 0, false, 0};
bool gpsEnabled = GPS_ENABLED;
bool gpsInitialized = false;

// Theft Detection
bool theftDetected = false;
bool theftAlertSent = false;
bool buzzerActive = false;
unsigned long buzzerStopTime = 0;
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;
float baselineAccelX = 0, baselineAccelY = 0, baselineAccelZ = 0;
bool motionHistory[MOTION_HISTORY_SIZE];
int motionHistoryIndex = 0;
int motionCount = 0;

// Reed Switch State
bool reedA_current = HIGH, reedA_last = HIGH;
bool reedB_current = HIGH, reedB_last = HIGH;
unsigned long reedA_lastTrigger = 0;
unsigned long reedB_lastTrigger = 0;

// Speed Measurement
unsigned long pulseHistory[HISTORY_SIZE];
int historyIndex = 0;
int validPulseCount = 0;
unsigned long lastValidPulseTime = 0;
float currentSpeed_kmh = 0.0;
float maxSpeed_kmh = 0.0;
float totalDistance_km = 0.0;
unsigned long totalRotations = 0;
unsigned long confirmedRotations = 0;

// Timing
unsigned long lastPollTime = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastGyroCheck = 0;
unsigned long lastGPSRead = 0;
unsigned long lastGPSUpdate = 0;
unsigned long lastTelegramCheck = 0;

// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
// Setup & Main Loop
void setup();
void loop();

// Network Functions
void initializeWiFi();
void checkWiFiConnection();
void sendTelegramMessage(String message);
void sendTelegramLocation(double lat, double lon, String caption);
String urlEncode(String str);

// GPS Functions
void initializeGPS();
void readGPS();
void updateGPSData();

// Speed Measurement
void pollReedSwitches();
void processReedA();
void processReedB();
bool isValidPulse(unsigned long pulseTime);
void addPulseToHistory(unsigned long pulseTime);
void calculateSpeed();
void resetTripData();

// Theft Detection
void checkGyroForTheft();
void initializeGyroBaseline();
void soundTheftAlarm();
void stopBuzzer();

// Display
void updateDisplay();
void displayLockScreen();
void displayTheftAlert();

// Bluetooth
void handleBluetoothCommands();
void lockBike();
void unlockBike();
void sendBluetoothStatus();

// Mode Handlers
void handleUnlockedMode();
void handleLockedMode();

// Telegram Alert Management
void checkTelegramAlerts();
void sendTheftAlertNow();
void sendGPSUpdateNow();

// =====================================================
// SETUP FUNCTION
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n==========================================");
  Serial.println("  Smart Cycle - Single Core Architecture  ");
  Serial.println("==========================================\n");
  
  // Initialize I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  
  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Smart Cycle v3.0");
  lcd.setCursor(0, 1);
  lcd.print("Single Core");
  delay(2000);
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Initializing...");
  Serial.println("[INIT] LCD initialized");
  
  // Initialize Bluetooth
  SerialBT.begin(BT_DEVICE_NAME);
  Serial.println("[INIT] Bluetooth: " + String(BT_DEVICE_NAME));
  
  // Initialize Reed Switches
  pinMode(REED_A_PIN, INPUT_PULLUP);
  pinMode(REED_B_PIN, INPUT_PULLUP);
  reedA_current = digitalRead(REED_A_PIN);
  reedA_last = reedA_current;
  reedB_current = digitalRead(REED_B_PIN);
  reedB_last = reedB_current;
  Serial.println("[INIT] Reed switches ready");
  
  // Initialize Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("[INIT] Buzzer ready");
  
  // Initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("[ERROR] MPU6050 not found!");
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Gyro Error!");
    delay(2000);
  } else {
    Serial.println("[INIT] MPU6050 ready");
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(100);
    initializeGyroBaseline();
  }
  
  // Initialize GPS
  if (gpsEnabled) {
    initializeGPS();
  } else {
    Serial.println("[GPS] Disabled by config");
  }
  
  // Initialize WiFi (AFTER all sensors)
  Serial.println("\n[INIT] Starting WiFi initialization...");
  delay(1000);  // Small delay before WiFi
  initializeWiFi();
  
  // Initialize arrays
  for(int i = 0; i < HISTORY_SIZE; i++) pulseHistory[i] = 0;
  for(int i = 0; i < MOTION_HISTORY_SIZE; i++) motionHistory[i] = false;
  
  // Ready
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ready to Ride!");
  lcd.setCursor(0, 1);
  lcd.print("Speed: 0.0 km/h");
  
  Serial.println("\n[READY] System initialized");
  Serial.println("Mode: UNLOCKED");
  Serial.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected"));
  Serial.println("==========================================\n");
  
  SerialBT.println("SmartCycle Ready!");
  SerialBT.println("Commands: LOCK, UNLOCK, STATUS, RESET, SPEED");
}

// =====================================================
// MAIN LOOP (SINGLE CORE - SEQUENTIAL)
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // 1. Check WiFi connection (quick check)
  checkWiFiConnection();
  
  // 2. Read GPS data (non-blocking, every 1 second)
  if (gpsEnabled && (currentTime - lastGPSRead >= GPS_READ_INTERVAL_MS)) {
    readGPS();
    lastGPSRead = currentTime;
  }
  
  // 3. Handle Bluetooth commands
  handleBluetoothCommands();
  
  // 4. Mode-specific operations
  if (currentMode == MODE_UNLOCKED) {
    handleUnlockedMode();
  } else {
    handleLockedMode();
  }
  
  // 5. Update display
  if (currentTime - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
    updateDisplay();
    lastDisplayUpdate = currentTime;
  }
  
  // 6. Check for Telegram alerts (every 2 seconds)
  if (wifiConnected && (currentTime - lastTelegramCheck >= TELEGRAM_CHECK_INTERVAL_MS)) {
    checkTelegramAlerts();
    lastTelegramCheck = currentTime;
  }
  
  // Small delay to prevent excessive CPU usage
  delay(10);
}

// =====================================================
// INITIALIZE WIFI (SIMPLE, LIKE TEST)
// =====================================================
void initializeWiFi() {
  Serial.println("[WiFi] Connecting to: " + String(WIFI_SSID));
  
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    wifiInitialized = true;
    Serial.println("[WiFi] ✅ Connected!");
    Serial.println("[WiFi] IP: " + WiFi.localIP().toString());
    Serial.println("[WiFi] Signal: " + String(WiFi.RSSI()) + " dBm");
    
    // Network stabilization (like test)
    delay(2000);
    
    // Pre-resolve DNS (like test)
    IPAddress ip;
    WiFi.hostByName("api.telegram.org", ip);
    Serial.println("[WiFi] DNS: " + ip.toString());
    
    // Send startup message
    sendTelegramMessage("🚴 SmartCycle Online!\n✅ WiFi Connected\n📡 Signal: " + String(WiFi.RSSI()) + " dBm");
  } else {
    wifiConnected = false;
    wifiInitialized = true;
    Serial.println("[WiFi] ❌ Failed to connect");
  }
}

// =====================================================
// CHECK WIFI CONNECTION (PERIODIC)
// =====================================================
void checkWiFiConnection() {
  if (!wifiInitialized) return;
  
  if (WiFi.status() != WL_CONNECTED && wifiConnected) {
    wifiConnected = false;
    Serial.println("[WiFi] Connection lost");
  } else if (WiFi.status() == WL_CONNECTED && !wifiConnected) {
    wifiConnected = true;
    Serial.println("[WiFi] Reconnected");
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE (EXACTLY LIKE TEST)
// =====================================================
void sendTelegramMessage(String message) {
  if (!wifiConnected) {
    Serial.println("[Telegram] WiFi not connected");
    return;
  }
  
  Serial.println("[Telegram] Sending message...");
  
  for (int attempt = 1; attempt <= 2; attempt++) {
    if (attempt > 1) {
      Serial.println("[Telegram] Retry " + String(attempt));
      delay(1000);
    }
    
    WiFiClientSecure client;
    client.setInsecure();
    client.setTimeout(15);
    
    HTTPClient http;
    http.setTimeout(15000);
    
    String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + 
                 "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) + 
                 "&text=" + urlEncode(message);
    
    if (!http.begin(client, url)) {
      Serial.println("[Telegram] Failed to begin HTTP");
      continue;
    }
    
    int httpCode = http.GET();
    http.end();
    
    if (httpCode == 200) {
      Serial.println("[Telegram] ✅ Message sent!");
      return;
    } else {
      Serial.println("[Telegram] HTTP error: " + String(httpCode));
    }
  }
  
  Serial.println("[Telegram] ❌ Failed to send message");
}

// =====================================================
// SEND TELEGRAM LOCATION (EXACTLY LIKE TEST)
// =====================================================
void sendTelegramLocation(double lat, double lon, String caption) {
  if (!wifiConnected) {
    Serial.println("[Telegram] WiFi not connected");
    return;
  }
  
  Serial.println("[Telegram] Sending location...");
  
  for (int attempt = 1; attempt <= 2; attempt++) {
    if (attempt > 1) delay(1000);
    
    WiFiClientSecure client;
    client.setInsecure();
    client.setTimeout(15);
    
    HTTPClient http;
    http.setTimeout(15000);
    
    String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + 
                 "/sendLocation?chat_id=" + String(TELEGRAM_CHAT_ID) + 
                 "&latitude=" + String(lat, 6) + 
                 "&longitude=" + String(lon, 6);
    
    if (!http.begin(client, url)) continue;
    
    int httpCode = http.GET();
    http.end();
    
    if (httpCode == 200) {
      Serial.println("[Telegram] ✅ Location sent!");
      if (caption.length() > 0) {
        delay(500);
        sendTelegramMessage(caption);
      }
      return;
    }
  }
  
  Serial.println("[Telegram] ❌ Failed to send location");
}

// =====================================================
// URL ENCODE HELPER
// =====================================================
String urlEncode(String str) {
  String encoded = "";
  for (int i = 0; i < str.length(); i++) {
    char c = str.charAt(i);
    if (c == ' ') encoded += "%20";
    else if (c == '\n') encoded += "%0A";
    else if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') encoded += c;
    else {
      encoded += '%';
      char hex[3];
      sprintf(hex, "%02X", c);
      encoded += hex;
    }
  }
  return encoded;
}

// =====================================================
// INITIALIZE GPS
// =====================================================
void initializeGPS() {
  Serial.println("[GPS] Initializing...");
  GPS_Serial.begin(GPS_BAUD_RATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  gpsInitialized = true;
  Serial.println("[GPS] UART2 ready (GPIO " + String(GPS_RX_PIN) + "/" + String(GPS_TX_PIN) + ")");
  Serial.println("[GPS] Waiting for satellite fix...");
}

// =====================================================
// READ GPS DATA (NON-BLOCKING)
// =====================================================
void readGPS() {
  if (!gpsInitialized) return;
  
  // Read available GPS data
  while (GPS_Serial.available() > 0) {
    char c = GPS_Serial.read();
    gps.encode(c);
  }
  
  // Update GPS data if valid
  if (gps.location.isValid()) {
    currentGPS.latitude = gps.location.lat();
    currentGPS.longitude = gps.location.lng();
    currentGPS.altitude = gps.altitude.meters();
    currentGPS.speed = gps.speed.kmph();
    currentGPS.satellites = gps.satellites.value();
    currentGPS.valid = true;
    currentGPS.lastUpdate = millis();
    
    // Print status on first fix
    static bool firstFix = true;
    if (firstFix) {
      Serial.println("[GPS] ✅ First fix acquired!");
      Serial.println("[GPS] Lat: " + String(currentGPS.latitude, 6) + ", Lon: " + String(currentGPS.longitude, 6));
      Serial.println("[GPS] Satellites: " + String(currentGPS.satellites));
      firstFix = false;
    }
  }
}

// =====================================================
// CHECK TELEGRAM ALERTS (PERIODIC)
// =====================================================
void checkTelegramAlerts() {
  // Check if theft alert needs to be sent
  if (theftDetected && !theftAlertSent) {
    sendTheftAlertNow();
    theftAlertSent = true;
  }
  
  // Check if GPS update needs to be sent
  if (millis() - lastGPSUpdate >= GPS_UPDATE_INTERVAL_MS) {
    if (currentGPS.valid) {
      sendGPSUpdateNow();
    }
    lastGPSUpdate = millis();
  }
}

// =====================================================
// SEND THEFT ALERT
// =====================================================
void sendTheftAlertNow() {
  Serial.println("[ALERT] Sending theft alert to Telegram...");
  
  String message = "🚨 THEFT ALERT! 🚨\n\n";
  message += "⚠️ Motion detected - Alarm active!\n";
  message += "⏰ Time: " + String(millis() / 1000) + "s\n\n";
  
  if (currentGPS.valid) {
    message += "📍 GPS Location:\n";
    message += "Lat: " + String(currentGPS.latitude, 6) + "\n";
    message += "Lon: " + String(currentGPS.longitude, 6) + "\n";
    message += "🛰️ Satellites: " + String(currentGPS.satellites) + "\n\n";
    message += "🗺️ Google Maps:\n";
    message += "https://www.google.com/maps?q=" + String(currentGPS.latitude, 6) + 
               "," + String(currentGPS.longitude, 6);
  } else if (gpsEnabled) {
    message += "⚠️ GPS: Searching for satellites...\n";
    message += "📍 Location not available yet";
  } else {
    message += "ℹ️ GPS disabled";
  }
  
  sendTelegramMessage(message);
  
  // Send location pin if GPS valid
  if (currentGPS.valid) {
    delay(1000);
    sendTelegramLocation(currentGPS.latitude, currentGPS.longitude, "🚨 THEFT LOCATION");
  }
}

// =====================================================
// SEND GPS UPDATE
// =====================================================
void sendGPSUpdateNow() {
  Serial.println("[GPS] Sending location update to Telegram...");
  
  String message = "📍 SmartCycle Location Update\n\n";
  message += "🌍 Coordinates:\n";
  message += "Lat: " + String(currentGPS.latitude, 6) + "\n";
  message += "Lon: " + String(currentGPS.longitude, 6) + "\n\n";
  message += "🛰️ Satellites: " + String(currentGPS.satellites) + "\n";
  
  if (currentGPS.altitude > -1000) {
    message += "📏 Altitude: " + String(currentGPS.altitude, 0) + " m\n";
  }
  
  message += "⏰ Runtime: " + String(millis() / 1000) + "s\n";
  
  if (currentMode == MODE_LOCKED) {
    message += "🔒 Status: LOCKED (Monitoring)\n";
  } else {
    message += "🚴 Status: UNLOCKED (Riding)\n";
    if (currentSpeed_kmh > 0) {
      message += "⚡ Speed: " + String(currentSpeed_kmh, 1) + " km/h\n";
      message += "📊 Distance: " + String(totalDistance_km, 2) + " km\n";
    }
  }
  
  message += "\n📌 Google Maps:\n";
  message += "https://www.google.com/maps?q=" + String(currentGPS.latitude, 6) + 
             "," + String(currentGPS.longitude, 6);
  
  sendTelegramMessage(message);
}

// =====================================================
// HANDLE UNLOCKED MODE
// =====================================================
void handleUnlockedMode() {
  unsigned long currentTime = millis();
  
  // Poll reed switches
  if (currentTime - lastPollTime >= POLL_INTERVAL_MS) {
    pollReedSwitches();
    lastPollTime = currentTime;
  }
  
  // Check if bike stopped
  if (currentTime - lastValidPulseTime > MAX_TIME_NO_PULSE_MS && currentSpeed_kmh > 0) {
    currentSpeed_kmh = 0.0;
  }
}

// =====================================================
// HANDLE LOCKED MODE
// =====================================================
void handleLockedMode() {
  unsigned long currentTime = millis();
  
  // Check gyro for theft
  if (currentTime - lastGyroCheck >= GYRO_CHECK_INTERVAL_MS) {
    checkGyroForTheft();
    lastGyroCheck = currentTime;
  }
  
  // Handle buzzer
  if (buzzerActive) {
    if (currentTime >= buzzerStopTime) {
      stopBuzzer();
    } else {
      soundTheftAlarm();
    }
  }
}

// =====================================================
// POLL REED SWITCHES
// =====================================================
void pollReedSwitches() {
  reedA_current = digitalRead(REED_A_PIN);
  reedB_current = digitalRead(REED_B_PIN);
  
  processReedA();
  processReedB();
  
  reedA_last = reedA_current;
  reedB_last = reedB_current;
}

// =====================================================
// PROCESS REED SWITCH A
// =====================================================
void processReedA() {
  if (reedA_last == HIGH && reedA_current == LOW) {
    unsigned long currentTime = millis();
    if (currentTime - reedA_lastTrigger > MIN_PULSE_GAP_MS) {
      reedA_lastTrigger = currentTime;
      confirmedRotations++;
    }
  }
}

// =====================================================
// PROCESS REED SWITCH B
// =====================================================
void processReedB() {
  if (reedB_last == HIGH && reedB_current == LOW) {
    unsigned long pulseTime = millis();
    
    if (isValidPulse(pulseTime)) {
      addPulseToHistory(pulseTime);
      lastValidPulseTime = pulseTime;
      validPulseCount++;
      totalRotations++;
      totalDistance_km += (WHEEL_CIRCUMFERENCE_M / 1000.0);
      calculateSpeed();
      reedB_lastTrigger = pulseTime;
    }
  }
}

// =====================================================
// VALIDATE PULSE
// =====================================================
bool isValidPulse(unsigned long pulseTime) {
  if (validPulseCount == 0) return true;
  
  unsigned long timeSinceLastPulse = pulseTime - lastValidPulseTime;
  
  if (timeSinceLastPulse < MIN_PULSE_GAP_MS) return false;
  
  if (validPulseCount >= 1) {
    float timeInSeconds = timeSinceLastPulse / 1000.0;
    float testSpeed_kmh = (WHEEL_CIRCUMFERENCE_M / timeInSeconds) * 3.6;
    if (testSpeed_kmh > MAX_REASONABLE_SPEED) return false;
  }
  
  return true;
}

// =====================================================
// ADD PULSE TO HISTORY
// =====================================================
void addPulseToHistory(unsigned long pulseTime) {
  pulseHistory[historyIndex] = pulseTime;
  historyIndex = (historyIndex + 1) % HISTORY_SIZE;
}

// =====================================================
// CALCULATE SPEED
// =====================================================
void calculateSpeed() {
  if (validPulseCount < 2) {
    currentSpeed_kmh = 0.0;
    return;
  }
  
  unsigned long latestPulse = 0;
  unsigned long secondLatestPulse = 0;
  
  for (int i = 0; i < HISTORY_SIZE; i++) {
    if (pulseHistory[i] > latestPulse) {
      secondLatestPulse = latestPulse;
      latestPulse = pulseHistory[i];
    } else if (pulseHistory[i] > secondLatestPulse && pulseHistory[i] != latestPulse) {
      secondLatestPulse = pulseHistory[i];
    }
  }
  
  if (secondLatestPulse > 0 && latestPulse > secondLatestPulse) {
    unsigned long timeDiff = latestPulse - secondLatestPulse;
    float timeInSeconds = timeDiff / 1000.0;
    
    if (timeInSeconds > 0) {
      float newSpeed_kmh = (WHEEL_CIRCUMFERENCE_M / timeInSeconds) * 3.6;
      
      if (validPulseCount >= 3 && abs(newSpeed_kmh - currentSpeed_kmh) > 10.0) {
        currentSpeed_kmh = (currentSpeed_kmh * 0.7) + (newSpeed_kmh * 0.3);
      } else {
        currentSpeed_kmh = newSpeed_kmh;
      }
      
      if (currentSpeed_kmh > MAX_REASONABLE_SPEED) {
        currentSpeed_kmh = MAX_REASONABLE_SPEED;
      }
      
      if (currentSpeed_kmh > maxSpeed_kmh) {
        maxSpeed_kmh = currentSpeed_kmh;
      }
    }
  }
}

// =====================================================
// CHECK GYRO FOR THEFT
// =====================================================
void checkGyroForTheft() {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);
  
  float accelDiffX = abs(accel.acceleration.x - baselineAccelX);
  float accelDiffY = abs(accel.acceleration.y - baselineAccelY);
  float accelDiffZ = abs(accel.acceleration.z - baselineAccelZ);
  float maxAccelDiff = max(accelDiffX, max(accelDiffY, accelDiffZ));
  
  float gyroX = abs(gyro.gyro.x * 57.2958);
  float gyroY = abs(gyro.gyro.y * 57.2958);
  float gyroZ = abs(gyro.gyro.z * 57.2958);
  float maxGyroRate = max(gyroX, max(gyroY, gyroZ));
  
  bool currentMotion = (maxAccelDiff > MOTION_THRESHOLD_G * 9.81) || (maxGyroRate > GYRO_THRESHOLD_DPS);
  
  motionHistory[motionHistoryIndex] = currentMotion;
  motionHistoryIndex = (motionHistoryIndex + 1) % MOTION_HISTORY_SIZE;
  
  motionCount = 0;
  for (int i = 0; i < MOTION_HISTORY_SIZE; i++) {
    if (motionHistory[i]) motionCount++;
  }
  
  bool sustainedMotion = (motionCount >= SUSTAINED_MOTION_COUNT);
  
  if (sustainedMotion) {
    unsigned long currentTime = millis();
    buzzerStopTime = currentTime + BUZZER_TIMEOUT_MS;
    
    if (!theftDetected) {
      theftDetected = true;
      buzzerActive = true;
      theftAlertSent = false;  // Will trigger alert on next Telegram check
      
      Serial.println("\n!!! THEFT DETECTED !!!");
      Serial.println("Motion: " + String(motionCount) + "/" + String(MOTION_HISTORY_SIZE));
      Serial.println("Accel: " + String(maxAccelDiff, 2) + " m/s²");
      Serial.println("Gyro: " + String(maxGyroRate, 2) + " deg/s\n");
      
      SerialBT.println("ALERT: THEFT DETECTED!");
    }
  }
}

// =====================================================
// INITIALIZE GYRO BASELINE
// =====================================================
void initializeGyroBaseline() {
  Serial.println("[GYRO] Calibrating...");
  
  float sumX = 0, sumY = 0, sumZ = 0;
  int samples = 10;
  
  for (int i = 0; i < samples; i++) {
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);
    sumX += accel.acceleration.x;
    sumY += accel.acceleration.y;
    sumZ += accel.acceleration.z;
    delay(50);
  }
  
  baselineAccelX = sumX / samples;
  baselineAccelY = sumY / samples;
  baselineAccelZ = sumZ / samples;
  
  Serial.println("[GYRO] Baseline set");
}

// =====================================================
// SOUND THEFT ALARM
// =====================================================
void soundTheftAlarm() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastBuzzerToggle >= BUZZER_PULSE_MS) {
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
    lastBuzzerToggle = currentTime;
  }
}

// =====================================================
// STOP BUZZER
// =====================================================
void stopBuzzer() {
  digitalWrite(BUZZER_PIN, LOW);
  buzzerState = false;
  buzzerActive = false;
  theftDetected = false;
}

// =====================================================
// UPDATE DISPLAY
// =====================================================
void updateDisplay() {
  lcd.clear();
  
  if (currentMode == MODE_UNLOCKED) {
    if (totalRotations == 0) {
      lcd.setCursor(0, 0);
      lcd.print("Ready to Ride!");
      lcd.setCursor(0, 1);
      lcd.print("Speed: 0.0 km/h");
    } else {
      lcd.setCursor(0, 0);
      lcd.print("Speed:" + String(currentSpeed_kmh, 1) + "km/h");
      lcd.setCursor(0, 1);
      lcd.print("Dist:" + String(totalDistance_km, 2) + "km");
    }
  } else {
    if (theftDetected || buzzerActive) {
      displayTheftAlert();
    } else {
      displayLockScreen();
    }
  }
}

// =====================================================
// DISPLAY LOCK SCREEN
// =====================================================
void displayLockScreen() {
  lcd.setCursor(0, 0);
  lcd.print("*** LOCKED ***");
  lcd.setCursor(0, 1);
  lcd.print("Monitoring...");
}

// =====================================================
// DISPLAY THEFT ALERT
// =====================================================
void displayTheftAlert() {
  static bool blink = false;
  blink = !blink;
  
  if (blink) {
    lcd.setCursor(0, 0);
    lcd.print("!!! THEFT !!!");
    lcd.setCursor(0, 1);
    lcd.print("UNLOCK TO STOP");
  } else {
    lcd.setCursor(0, 0);
    lcd.print("!!! DETECTED !!!");
    lcd.setCursor(0, 1);
    int secs = ((buzzerStopTime - millis()) / 1000) + 1;
    lcd.print("Alarm: " + String(secs) + "s     ");
  }
}

// =====================================================
// HANDLE BLUETOOTH COMMANDS
// =====================================================
void handleBluetoothCommands() {
  if (SerialBT.available()) {
    String command = SerialBT.readStringUntil('\n');
    command.trim();
    command.toUpperCase();
    
    Serial.println("[BT] Command: " + command);
    
    if (command == CMD_LOCK) {
      lockBike();
      SerialBT.println("OK: Bike LOCKED");
    } else if (command == CMD_UNLOCK) {
      unlockBike();
      SerialBT.println("OK: Bike UNLOCKED");
    } else if (command == CMD_STATUS) {
      sendBluetoothStatus();
    } else if (command == CMD_RESET) {
      resetTripData();
      SerialBT.println("OK: Trip reset");
    } else if (command == CMD_SPEED) {
      SerialBT.println("Speed: " + String(currentSpeed_kmh, 2) + " km/h");
      SerialBT.println("Distance: " + String(totalDistance_km, 3) + " km");
      SerialBT.println("Max: " + String(maxSpeed_kmh, 2) + " km/h");
    } else {
      SerialBT.println("ERROR: Unknown command");
    }
  }
}

// =====================================================
// LOCK BIKE
// =====================================================
void lockBike() {
  if (currentMode == MODE_UNLOCKED) {
    currentMode = MODE_LOCKED;
    theftDetected = false;
    theftAlertSent = false;
    buzzerActive = false;
    stopBuzzer();
    
    Serial.println("[BT] LOCKED");
    initializeGyroBaseline();
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("*** LOCKED ***");
    lcd.setCursor(0, 1);
    lcd.print("via Bluetooth");
    delay(1500);
  }
}

// =====================================================
// UNLOCK BIKE
// =====================================================
void unlockBike() {
  if (currentMode == MODE_LOCKED) {
    currentMode = MODE_UNLOCKED;
    theftDetected = false;
    theftAlertSent = false;
    buzzerActive = false;
    stopBuzzer();
    
    Serial.println("[BT] UNLOCKED");
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("*** UNLOCKED ***");
    lcd.setCursor(0, 1);
    lcd.print("via Bluetooth");
    delay(1500);
  }
}

// =====================================================
// SEND BLUETOOTH STATUS
// =====================================================
void sendBluetoothStatus() {
  SerialBT.println("=== SmartCycle Status ===");
  SerialBT.println("Mode: " + String(currentMode == MODE_LOCKED ? "LOCKED" : "UNLOCKED"));
  SerialBT.println("Speed: " + String(currentSpeed_kmh, 2) + " km/h");
  SerialBT.println("Distance: " + String(totalDistance_km, 3) + " km");
  SerialBT.println("Max Speed: " + String(maxSpeed_kmh, 2) + " km/h");
  SerialBT.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected"));
  
  if (gpsEnabled && currentGPS.valid) {
    SerialBT.println("GPS: Valid (" + String(currentGPS.satellites) + " sats)");
  } else if (gpsEnabled) {
    SerialBT.println("GPS: Searching...");
  } else {
    SerialBT.println("GPS: Disabled");
  }
  
  if (currentMode == MODE_LOCKED) {
    SerialBT.println("Theft: " + String(theftDetected ? "DETECTED" : "Monitoring"));
  }
  
  SerialBT.println("========================");
}

// =====================================================
// RESET TRIP DATA
// =====================================================
void resetTripData() {
  totalDistance_km = 0.0;
  maxSpeed_kmh = 0.0;
  totalRotations = 0;
  confirmedRotations = 0;
  validPulseCount = 0;
  
  for(int i = 0; i < HISTORY_SIZE; i++) pulseHistory[i] = 0;
  
  historyIndex = 0;
  lastValidPulseTime = 0;
  currentSpeed_kmh = 0.0;
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Trip Reset!");
  delay(1000);
  
  Serial.println("[RESET] Trip data cleared");
}

// =====================================================
// END OF CODE
// =====================================================
