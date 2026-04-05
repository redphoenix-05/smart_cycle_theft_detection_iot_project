/*
 * =====================================================
 * Smart Cycle v7 - Complete System with Telegram Alerts
 * =====================================================
 * Features:
 * - Dual Reed Switch speed measurement
 * - Gyro-based theft detection in lock mode
 * - I2C LCD display for speed
 * - Buzzer alarm system (5 sec timeout on stable state)
 * - Bluetooth lock/unlock control
 * - WiFi pre-connected at startup
 * - Telegram theft alerts
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

// Check if Bluetooth is available
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to enable it
#endif

// =====================================================
// WIFI & TELEGRAM CONFIGURATION
// =====================================================
#define WIFI_SSID          "Tel_Laga"
#define WIFI_PASSWORD      "kuet_cse_418_Tel_Laga"
#define TELEGRAM_BOT_TOKEN "8420555116:AAHYOZOiemEQLz0BqoP74xZNNdRNDCk2nQ8"
#define TELEGRAM_CHAT_ID   "5569331875"

// =====================================================
// PHYSICAL CONSTANTS - CUSTOMIZE FOR YOUR BIKE
// =====================================================
#define WHEEL_CIRCUMFERENCE_M 2.1     // Wheel circumference in meters

// =====================================================
// PIN CONFIGURATION
// =====================================================
#define REED_A_PIN           18       // Reed Switch A (Confirm/Validation)
#define REED_B_PIN           19       // Reed Switch B (Count/Primary)
#define BUZZER_PIN           26       // Buzzer output (Active HIGH)
#define I2C_SDA              21       // I2C SDA (shared: LCD + Gyro)
#define I2C_SCL              22       // I2C SCL (shared: LCD + Gyro)

// =====================================================
// TIMING CONSTANTS
// =====================================================
#define POLL_INTERVAL_MS        50    // Poll sensors every 50ms
#define MIN_PULSE_GAP_MS        300   // Minimum gap between valid pulses (debounce)
#define DISPLAY_UPDATE_MS       500   // Update LCD every 500ms
#define MAX_TIME_NO_PULSE_MS    3000  // 3 seconds - if no pulse, speed = 0
#define MAX_REASONABLE_SPEED    50.0  // Maximum reasonable bike speed in km/h
#define GYRO_CHECK_INTERVAL_MS  100   // Check gyro every 100ms in lock mode
#define BUZZER_PULSE_MS         200   // Buzzer beep duration
#define BUZZER_TIMEOUT_MS       5000  // 5 seconds - buzzer stops if no new motion

// =====================================================
// THEFT DETECTION THRESHOLDS
// =====================================================
#define MOTION_THRESHOLD_G      0.2   // Acceleration threshold (in g)
#define TILT_THRESHOLD_DEG      10.0  // Tilt angle threshold (degrees)
#define GYRO_THRESHOLD_DPS      15.0  // Gyroscope rotation threshold (deg/s)
#define MOTION_HISTORY_SIZE     10    // Store last 1 second of motion data (10 x 100ms)
#define SUSTAINED_MOTION_COUNT  3     // Need 3 out of 10 readings to trigger (30% threshold)

// =====================================================
// BLUETOOTH CONFIGURATION
// =====================================================
#define BT_DEVICE_NAME        "SmartCycle_v7"     // Bluetooth device name
#define BT_PIN                "1234"              // Bluetooth pairing PIN (optional)

// =====================================================
// BLUETOOTH COMMANDS
// =====================================================
#define CMD_LOCK              "LOCK"
#define CMD_UNLOCK            "UNLOCK"
#define CMD_STATUS            "STATUS"
#define CMD_RESET             "RESET"
#define CMD_SPEED             "SPEED"

// =====================================================
// HISTORY AND FILTERING
// =====================================================
#define HISTORY_SIZE            20    // Store last 20 pulse times

// =====================================================
// HARDWARE OBJECTS
// =====================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);   // LCD at address 0x27
Adafruit_MPU6050 mpu;                  // MPU6050 Gyro sensor
BluetoothSerial SerialBT;              // Bluetooth Serial

// =====================================================
// SYSTEM STATE
// =====================================================
enum SystemMode {
  MODE_UNLOCKED,    // Normal riding mode - measure speed
  MODE_LOCKED       // Lock mode - theft detection active
};

SystemMode currentMode = MODE_UNLOCKED;
bool theftDetected = false;
bool buzzerState = false;
bool buzzerActive = false;

// =====================================================
// WIFI & TELEGRAM STATE
// =====================================================
bool wifiConnected = false;
bool telegramAlertSent = false;

// =====================================================
// REED SWITCH TRACKING
// =====================================================
// Reed Switch A (Confirm/Validation)
bool reedA_current = HIGH;
bool reedA_last = HIGH;
unsigned long reedA_lastTrigger = 0;

// Reed Switch B (Count/Primary for speed)
bool reedB_current = HIGH;
bool reedB_last = HIGH;
unsigned long reedB_lastTrigger = 0;

// =====================================================
// SPEED MEASUREMENT VARIABLES
// =====================================================
unsigned long pulseHistory[HISTORY_SIZE];
int historyIndex = 0;
int validPulseCount = 0;
unsigned long lastValidPulseTime = 0;
unsigned long lastPollTime = 0;
unsigned long lastDisplayUpdate = 0;

float currentSpeed_kmh = 0.0;
float currentSpeed_ms = 0.0;
float maxSpeed_kmh = 0.0;
float totalDistance_km = 0.0;
unsigned long totalRotations = 0;
unsigned long confirmedRotations = 0;

// =====================================================
// GYRO/THEFT DETECTION VARIABLES
// =====================================================
float baselineAccelX = 0.0;
float baselineAccelY = 0.0;
float baselineAccelZ = 0.0;
unsigned long lastGyroCheck = 0;
unsigned long buzzerStopTime = 0;
unsigned long lastBuzzerToggle = 0;
int buzzerBeepCount = 0;
bool theftEverDetected = false;

// Motion history tracking
bool motionHistory[MOTION_HISTORY_SIZE];
int motionHistoryIndex = 0;
int motionCount = 0;

// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
void setup();
void loop();
void handleUnlockedMode();
void handleLockedMode();
void pollReedSwitches();
void processReedA();
void processReedB();
bool isValidPulse(unsigned long pulseTime);
void addPulseToHistory(unsigned long pulseTime);
void calculateSpeed();
void updateDisplay();
void checkGyroForTheft();
void soundTheftAlarm();
void stopBuzzer();
void initializeGyroBaseline();
void resetTripData();
void displayLockScreen();
void displayTheftAlert();
void handleBluetoothCommands();
void lockBike();
void unlockBike();
void sendBluetoothStatus();

// WiFi/Telegram functions
void connectWiFi();
void sendTelegramMessage(String message);
String urlEncode(String str);

// =====================================================
// SETUP FUNCTION
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n==========================================");
  Serial.println("    Smart Cycle v7 - Telegram Edition    ");
  Serial.println("==========================================\n");
  
  // Connect to WiFi FIRST
  connectWiFi();
  
  // Initialize Bluetooth
  SerialBT.begin(BT_DEVICE_NAME);
  Serial.println("[INIT] Bluetooth initialized: " + String(BT_DEVICE_NAME));
  Serial.println("[INFO] BT Commands: LOCK, UNLOCK, STATUS, RESET, SPEED");
  
  // Initialize I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  
  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("SmartCycle v7");
  lcd.setCursor(0, 1);
  lcd.print("WiFi+BT Ready");
  delay(2000);
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Initializing...");
  Serial.println("[INIT] LCD initialized");
  
  // Initialize Reed Switches
  pinMode(REED_A_PIN, INPUT_PULLUP);
  pinMode(REED_B_PIN, INPUT_PULLUP);
  reedA_current = digitalRead(REED_A_PIN);
  reedA_last = reedA_current;
  reedB_current = digitalRead(REED_B_PIN);
  reedB_last = reedB_current;
  Serial.println("[INIT] Reed switches configured (GPIO " + String(REED_A_PIN) + ", " + String(REED_B_PIN) + ")");
  
  // Initialize Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("[INIT] Buzzer configured (GPIO " + String(BUZZER_PIN) + ")");
  
  // Initialize MPU6050 Gyro
  if (!mpu.begin()) {
    Serial.println("[ERROR] Failed to find MPU6050 chip!");
    SerialBT.println("ERROR: Gyro sensor not found!");
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Gyro Error!");
    lcd.setCursor(0, 1);
    lcd.print("Check wiring");
    delay(3000);
  } else {
    Serial.println("[INIT] MPU6050 initialized successfully");
    
    // Configure MPU6050
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    
    delay(100);
    initializeGyroBaseline();
  }
  
  // Initialize pulse history
  for(int i = 0; i < HISTORY_SIZE; i++) {
    pulseHistory[i] = 0;
  }
  
  // Initialize motion history
  for(int i = 0; i < MOTION_HISTORY_SIZE; i++) {
    motionHistory[i] = false;
  }
  motionHistoryIndex = 0;
  motionCount = 0;
  
  // Startup complete
  delay(1000);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ready to Ride!");
  lcd.setCursor(0, 1);
  lcd.print("Speed: 0.0 km/h");
  
  Serial.println("\n[READY] System initialized successfully");
  Serial.println("Wheel circumference: " + String(WHEEL_CIRCUMFERENCE_M) + "m");
  Serial.println("Mode: UNLOCKED (Speed Measurement Active)");
  Serial.println("Bluetooth: " + String(BT_DEVICE_NAME) + " (Ready for pairing)");
  Serial.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected"));
  Serial.println("==========================================\n");
  
  SerialBT.println("SmartCycle v7 Ready!");
  SerialBT.println("Commands: LOCK, UNLOCK, STATUS, RESET, SPEED");
}

// =====================================================
// CONNECT TO WIFI
// =====================================================
void connectWiFi() {
  Serial.println("\n========== WiFi Connection ==========");
  Serial.println("[WiFi] SSID: " + String(WIFI_SSID));
  Serial.println("[WiFi] Starting connection...");
  
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  int attempts = 0;
  Serial.print("[WiFi] Connecting");
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
    
    if (attempts % 5 == 0) {
      Serial.println();
      Serial.print("[WiFi] Status: " + String(WiFi.status()) + " ");
    }
  }
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println("[WiFi] ✅ Connected successfully!");
    Serial.println("[WiFi] IP Address: " + WiFi.localIP().toString());
    Serial.println("[WiFi] Gateway: " + WiFi.gatewayIP().toString());
    Serial.println("[WiFi] DNS: " + WiFi.dnsIP().toString());
    Serial.println("[WiFi] Signal Strength: " + String(WiFi.RSSI()) + " dBm");
    
    // Wait for network stack to stabilize
    Serial.println("[WiFi] Waiting for network stack to stabilize...");
    delay(2000);
    
    // Pre-resolve DNS
    Serial.println("[WiFi] Pre-resolving Telegram API DNS...");
    IPAddress telegramIP;
    if (WiFi.hostByName("api.telegram.org", telegramIP)) {
      Serial.println("[WiFi] ✅ DNS resolved: " + telegramIP.toString());
    } else {
      Serial.println("[WiFi] ⚠️ DNS pre-resolve failed (will retry on demand)");
    }
    
    Serial.println("====================================\n");
  } else {
    wifiConnected = false;
    Serial.println("[WiFi] ❌ Connection failed!");
    Serial.println("[WiFi] Final status: " + String(WiFi.status()));
    Serial.println("====================================\n");
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE (WITH RETRY LOGIC)
// =====================================================
void sendTelegramMessage(String message) {
  if (!wifiConnected) {
    Serial.println("[Telegram] Cannot send - WiFi not connected");
    return;
  }
  
  Serial.println("\n[Telegram] Preparing to send message...");
  
  // Retry up to 3 times if initial attempts fail
  int maxRetries = 3;
  int retryDelay = 1000;  // 1 second between retries
  
  for (int attempt = 1; attempt <= maxRetries; attempt++) {
    if (attempt > 1) {
      Serial.println("[Telegram] Retry attempt " + String(attempt) + "/" + String(maxRetries));
      delay(retryDelay);
    }
    
    // Use WiFiClientSecure for HTTPS
    WiFiClientSecure client;
    client.setInsecure();  // Skip SSL certificate validation (standard for ESP32)
    client.setTimeout(15);  // 15 second timeout for SSL handshake
    
    HTTPClient http;
    http.setTimeout(15000);  // 15 second timeout
    
    String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + 
                 "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) + 
                 "&text=" + urlEncode(message);
    
    Serial.println("[Telegram] Connecting to Telegram API... (attempt " + String(attempt) + ")");
    
    // Begin with secure client
    if (!http.begin(client, url)) {
      Serial.println("[Telegram] ❌ Failed to begin HTTPS connection!");
      if (attempt < maxRetries) continue;
      return;
    }
    
    Serial.println("[Telegram] Sending GET request...");
    int httpCode = http.GET();
    
    Serial.println("[Telegram] Response code: " + String(httpCode));
    
    if (httpCode > 0) {
      if (httpCode == HTTP_CODE_OK || httpCode == 200) {
        String response = http.getString();
        Serial.println("[Telegram] ✅ Message sent successfully!");
        Serial.println("[Telegram] Response: " + response.substring(0, min(100, (int)response.length())));
        http.end();
        return;  // SUCCESS - exit function
      } else {
        Serial.println("[Telegram] ⚠️ Unexpected response code: " + String(httpCode));
        String response = http.getString();
        Serial.println("[Telegram] Response: " + response);
        http.end();
        if (attempt < maxRetries) continue;
        return;
      }
    } else {
      Serial.println("[Telegram] ❌ HTTP Error: " + String(httpCode));
      Serial.println("[Telegram] Error details: " + http.errorToString(httpCode));
      
      // Error diagnosis
      if (httpCode == -1) {
        Serial.println("[Telegram] Connection refused - Likely causes:");
        Serial.println("  • Network stack not fully ready (first messages often fail)");
        Serial.println("  • SSL/TLS handshake timeout");
        Serial.println("  • DNS lookup delay");
        Serial.println("[Telegram] WiFi Status: " + String(WiFi.status() == WL_CONNECTED ? "Connected" : "Disconnected"));
        Serial.println("[Telegram] Signal: " + String(WiFi.RSSI()) + " dBm");
      }
      
      http.end();
      
      // Continue to retry if not last attempt
      if (attempt < maxRetries) {
        Serial.println("[Telegram] Will retry in " + String(retryDelay) + "ms...");
        continue;
      }
    }
  }
  
  Serial.println("[Telegram] ❌ All retry attempts failed");
  Serial.println();
}

// =====================================================
// URL ENCODE HELPER FUNCTION
// =====================================================
String urlEncode(String str) {
  String encoded = "";
  char c;
  for (int i = 0; i < str.length(); i++) {
    c = str.charAt(i);
    if (c == ' ') {
      encoded += "%20";
    } else if (c == '\n') {
      encoded += "%0A";
    } else if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += c;
    } else {
      encoded += '%';
      char hex[3];
      sprintf(hex, "%02X", c);
      encoded += hex;
    }
  }
  return encoded;
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // Handle Bluetooth commands
  handleBluetoothCommands();
  
  // Handle mode-specific operations
  if (currentMode == MODE_UNLOCKED) {
    handleUnlockedMode();
  } else {
    handleLockedMode();
  }
  
  // Update display periodically
  if (currentTime - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
    updateDisplay();
    lastDisplayUpdate = currentTime;
  }
  
  // Small delay to prevent excessive CPU usage
  delay(10);
}

// =====================================================
// HANDLE BLUETOOTH COMMANDS
// =====================================================
void handleBluetoothCommands() {
  if (SerialBT.available()) {
    String command = SerialBT.readStringUntil('\n');
    command.trim();
    command.toUpperCase();
    
    Serial.println("[BT] Received: " + command);
    
    if (command == CMD_LOCK) {
      lockBike();
      SerialBT.println("OK: Bike LOCKED - Theft detection active");
      
    } else if (command == CMD_UNLOCK) {
      unlockBike();
      SerialBT.println("OK: Bike UNLOCKED - Ready to ride");
      
    } else if (command == CMD_STATUS) {
      sendBluetoothStatus();
      
    } else if (command == CMD_RESET) {
      resetTripData();
      SerialBT.println("OK: Trip data reset");
      
    } else if (command == CMD_SPEED) {
      SerialBT.println("Speed: " + String(currentSpeed_kmh, 2) + " km/h");
      SerialBT.println("Distance: " + String(totalDistance_km, 3) + " km");
      SerialBT.println("Max Speed: " + String(maxSpeed_kmh, 2) + " km/h");
      
    } else {
      SerialBT.println("ERROR: Unknown command");
      SerialBT.println("Available: LOCK, UNLOCK, STATUS, RESET, SPEED");
    }
  }
}

// =====================================================
// LOCK BIKE (BLUETOOTH)
// =====================================================
void lockBike() {
  if (currentMode == MODE_UNLOCKED) {
    currentMode = MODE_LOCKED;
    theftDetected = false;
    theftEverDetected = false;
    telegramAlertSent = false;
    buzzerBeepCount = 0;
    buzzerActive = false;
    buzzerStopTime = 0;  // Reset buzzer timer
    stopBuzzer();
    
    Serial.println("\n[BT] Entering LOCK MODE - Theft detection active");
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
// UNLOCK BIKE (BLUETOOTH)
// =====================================================
void unlockBike() {
  if (currentMode == MODE_LOCKED) {
    currentMode = MODE_UNLOCKED;
    theftDetected = false;
    buzzerActive = false;
    stopBuzzer();
    
    Serial.println("\n[BT] Entering UNLOCK MODE - Speed measurement active");
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("*** UNLOCKED ***");
    lcd.setCursor(0, 1);
    lcd.print("via Bluetooth");
    delay(1500);
  }
}

// =====================================================
// SEND STATUS VIA BLUETOOTH
// =====================================================
void sendBluetoothStatus() {
  SerialBT.println("=== SmartCycle Status ===");
  SerialBT.println("Mode: " + String(currentMode == MODE_LOCKED ? "LOCKED" : "UNLOCKED"));
  SerialBT.println("Speed: " + String(currentSpeed_kmh, 2) + " km/h");
  SerialBT.println("Distance: " + String(totalDistance_km, 3) + " km");
  SerialBT.println("Max Speed: " + String(maxSpeed_kmh, 2) + " km/h");
  SerialBT.println("Total Rotations: " + String(totalRotations));
  
  if (currentMode == MODE_LOCKED) {
    SerialBT.println("Theft Status: " + String(theftDetected ? "DETECTED!" : "Monitoring..."));
  }
  
  SerialBT.println("========================");
}

// =====================================================
// HANDLE UNLOCKED MODE (Speed Measurement)
// =====================================================
void handleUnlockedMode() {
  unsigned long currentTime = millis();
  
  // Poll reed switches every POLL_INTERVAL_MS
  if (currentTime - lastPollTime >= POLL_INTERVAL_MS) {
    pollReedSwitches();
    lastPollTime = currentTime;
  }
  
  // Check if bike has stopped
  if (currentTime - lastValidPulseTime > MAX_TIME_NO_PULSE_MS && currentSpeed_kmh > 0) {
    currentSpeed_kmh = 0.0;
    currentSpeed_ms = 0.0;
  }
}

// =====================================================
// HANDLE LOCKED MODE (Theft Detection)
// =====================================================
void handleLockedMode() {
  unsigned long currentTime = millis();
  
  // Check gyro for motion
  if (currentTime - lastGyroCheck >= GYRO_CHECK_INTERVAL_MS) {
    checkGyroForTheft();
    lastGyroCheck = currentTime;
  }
  
  // Handle buzzer
  if (buzzerActive) {
    // Check if it's time to stop the buzzer
    if (currentTime >= buzzerStopTime) {
      stopBuzzer();
    } else {
      // Continue sounding alarm
      soundTheftAlarm();
    }
  }
}

// =====================================================
// POLL BOTH REED SWITCHES
// =====================================================
void pollReedSwitches() {
  // Read current states
  reedA_current = digitalRead(REED_A_PIN);
  reedB_current = digitalRead(REED_B_PIN);
  
  // Process Reed Switch A (Confirmation)
  processReedA();
  
  // Process Reed Switch B (Primary Counter)
  processReedB();
  
  // Update last states
  reedA_last = reedA_current;
  reedB_last = reedB_current;
}

// =====================================================
// PROCESS REED SWITCH A (Confirmation/Validation)
// =====================================================
void processReedA() {
  // Detect falling edge (HIGH to LOW)
  if (reedA_last == HIGH && reedA_current == LOW) {
    unsigned long currentTime = millis();
    
    // Simple debounce check
    if (currentTime - reedA_lastTrigger > MIN_PULSE_GAP_MS) {
      reedA_lastTrigger = currentTime;
      confirmedRotations++;
    }
  }
}

// =====================================================
// PROCESS REED SWITCH B (Primary Speed Counter)
// =====================================================
void processReedB() {
  // Detect falling edge (HIGH to LOW)
  if (reedB_last == HIGH && reedB_current == LOW) {
    unsigned long pulseTime = millis();
    
    // Validate pulse
    if (isValidPulse(pulseTime)) {
      // Valid pulse detected
      addPulseToHistory(pulseTime);
      lastValidPulseTime = pulseTime;
      validPulseCount++;
      totalRotations++;
      
      // Add distance
      totalDistance_km += (WHEEL_CIRCUMFERENCE_M / 1000.0);
      
      // Calculate speed immediately
      calculateSpeed();
      
      reedB_lastTrigger = pulseTime;
    }
  }
}

// =====================================================
// VALIDATE PULSE (DEBOUNCE + SPEED SANITY CHECK)
// =====================================================
bool isValidPulse(unsigned long pulseTime) {
  // First pulse is always valid
  if (validPulseCount == 0) return true;
  
  unsigned long timeSinceLastPulse = pulseTime - lastValidPulseTime;
  
  // Check minimum gap (debounce)
  if (timeSinceLastPulse < MIN_PULSE_GAP_MS) {
    return false;
  }
  
  // Check if resulting speed would be reasonable
  if (validPulseCount >= 1) {
    float timeInSeconds = timeSinceLastPulse / 1000.0;
    float testSpeed_ms = WHEEL_CIRCUMFERENCE_M / timeInSeconds;
    float testSpeed_kmh = testSpeed_ms * 3.6;
    
    if (testSpeed_kmh > MAX_REASONABLE_SPEED) {
      return false;
    }
  }
  
  return true;
}

// =====================================================
// ADD PULSE TO CIRCULAR BUFFER
// =====================================================
void addPulseToHistory(unsigned long pulseTime) {
  pulseHistory[historyIndex] = pulseTime;
  historyIndex = (historyIndex + 1) % HISTORY_SIZE;
}

// =====================================================
// CALCULATE SPEED FROM PULSE HISTORY
// =====================================================
void calculateSpeed() {
  if (validPulseCount < 2) {
    currentSpeed_kmh = 0.0;
    currentSpeed_ms = 0.0;
    return;
  }
  
  // Find two most recent pulses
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
      currentSpeed_ms = WHEEL_CIRCUMFERENCE_M / timeInSeconds;
      float newSpeed_kmh = currentSpeed_ms * 3.6;
      
      // Apply smoothing filter for large changes
      if (validPulseCount >= 3 && abs(newSpeed_kmh - currentSpeed_kmh) > 10.0) {
        currentSpeed_kmh = (currentSpeed_kmh * 0.7) + (newSpeed_kmh * 0.3);
      } else {
        currentSpeed_kmh = newSpeed_kmh;
      }
      
      // Cap at maximum reasonable speed
      if (currentSpeed_kmh > MAX_REASONABLE_SPEED) {
        currentSpeed_kmh = MAX_REASONABLE_SPEED;
      }
      
      // Update max speed
      if (currentSpeed_kmh > maxSpeed_kmh) {
        maxSpeed_kmh = currentSpeed_kmh;
      }
    }
  }
}

// =====================================================
// UPDATE LCD DISPLAY
// =====================================================
void updateDisplay() {
  lcd.clear();
  
  if (currentMode == MODE_UNLOCKED) {
    // UNLOCKED MODE - Show speed
    if (totalRotations == 0) {
      lcd.setCursor(0, 0);
      lcd.print("Ready to Ride!");
      lcd.setCursor(0, 1);
      lcd.print("Speed: 0.0 km/h");
    } else {
      lcd.setCursor(0, 0);
      if (currentSpeed_kmh < 10.0) {
        lcd.print("Speed: " + String(currentSpeed_kmh, 1) + " km/h");
      } else {
        lcd.print("Speed:" + String(currentSpeed_kmh, 1) + "km/h");
      }
      
      lcd.setCursor(0, 1);
      if (totalDistance_km < 10.0) {
        lcd.print("Dist: " + String(totalDistance_km, 2) + " km");
      } else {
        lcd.print("Dist:" + String(totalDistance_km, 1) + "km");
      }
    }
  } else {
    // LOCKED MODE - Show theft status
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
  static bool alertBlink = false;
  alertBlink = !alertBlink;
  
  unsigned long currentTime = millis();
  
  if (buzzerActive && buzzerStopTime > currentTime) {
    // Buzzer is active - show countdown
    unsigned long timeRemaining = buzzerStopTime - currentTime;
    int secondsRemaining = (timeRemaining / 1000) + 1;
    
    if (alertBlink) {
      lcd.setCursor(0, 0);
      lcd.print("!!! THEFT !!!");
      lcd.setCursor(0, 1);
      lcd.print("Alarm: " + String(secondsRemaining) + "s     ");
    } else {
      lcd.setCursor(0, 0);
      lcd.print("!!! DETECTED !!!");
      lcd.setCursor(0, 1);
      lcd.print("UNLOCK TO STOP");
    }
  } else if (theftEverDetected) {
    // Theft was detected but alarm stopped
    lcd.setCursor(0, 0);
    lcd.print("Theft Detected");
    lcd.setCursor(0, 1);
    lcd.print("Alarm Stopped");
  } else {
    // Fallback
    lcd.setCursor(0, 0);
    lcd.print("!!! THEFT !!!");
    lcd.setCursor(0, 1);
    lcd.print("UNLOCK TO STOP");
  }
}

// =====================================================
// CHECK GYRO FOR THEFT (WITH HISTORY ANALYSIS)
// =====================================================
void checkGyroForTheft() {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);
  
  // Calculate acceleration deviation from baseline
  float accelDiffX = abs(accel.acceleration.x - baselineAccelX);
  float accelDiffY = abs(accel.acceleration.y - baselineAccelY);
  float accelDiffZ = abs(accel.acceleration.z - baselineAccelZ);
  
  float maxAccelDiff = max(accelDiffX, max(accelDiffY, accelDiffZ));
  
  // Calculate gyroscope rotation rates
  float gyroX = abs(gyro.gyro.x * 57.2958); // Convert rad/s to deg/s
  float gyroY = abs(gyro.gyro.y * 57.2958);
  float gyroZ = abs(gyro.gyro.z * 57.2958);
  
  float maxGyroRate = max(gyroX, max(gyroY, gyroZ));
  
  // Check for motion in this reading
  bool currentMotion = (maxAccelDiff > MOTION_THRESHOLD_G * 9.81) || (maxGyroRate > GYRO_THRESHOLD_DPS);
  
  // Add to circular buffer
  motionHistory[motionHistoryIndex] = currentMotion;
  motionHistoryIndex = (motionHistoryIndex + 1) % MOTION_HISTORY_SIZE;
  
  // Count motion events in history
  motionCount = 0;
  for (int i = 0; i < MOTION_HISTORY_SIZE; i++) {
    if (motionHistory[i]) {
      motionCount++;
    }
  }
  
  // Only trigger theft if sustained motion detected
  bool sustainedMotionDetected = (motionCount >= SUSTAINED_MOTION_COUNT);
  
  if (sustainedMotionDetected) {
    unsigned long currentTime = millis();
    
    // Set buzzer to stop 5 seconds from now
    buzzerStopTime = currentTime + BUZZER_TIMEOUT_MS;
    
    if (!theftDetected) {
      // First detection
      theftDetected = true;
      theftEverDetected = true;
      buzzerActive = true;
      
      Serial.println("\n!!! THEFT DETECTED !!!");
      Serial.println("Sustained motion: " + String(motionCount) + "/" + String(MOTION_HISTORY_SIZE) + " readings");
      Serial.println("Accel deviation: " + String(maxAccelDiff, 2) + " m/s²");
      Serial.println("Gyro rate: " + String(maxGyroRate, 2) + " deg/s\n");
      
      SerialBT.println("ALERT: THEFT DETECTED!");
      
      // Send Telegram alert (only once)
      if (!telegramAlertSent) {
        String alertMsg = "🚨 THEFT ALERT! 🚨\n";
        alertMsg += "⚠️ Motion detected on locked bike!\n";
        alertMsg += "📊 Accel: " + String(maxAccelDiff, 1) + " m/s²\n";
        alertMsg += "🔄 Gyro: " + String(maxGyroRate, 1) + " deg/s\n";
        alertMsg += "🔓 Unlock via Bluetooth to stop alarm";
        
        sendTelegramMessage(alertMsg);
        telegramAlertSent = true;
      }
    }
  }
}

// =====================================================
// INITIALIZE GYRO BASELINE (WHEN ENTERING LOCK MODE)
// =====================================================
void initializeGyroBaseline() {
  Serial.println("[GYRO] Calibrating baseline...");
  SerialBT.println("Calibrating gyro sensor...");
  
  // Take multiple readings and average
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
  
  Serial.println("[GYRO] Baseline set - X: " + String(baselineAccelX, 2) + 
                ", Y: " + String(baselineAccelY, 2) + 
                ", Z: " + String(baselineAccelZ, 2));
  
  SerialBT.println("Gyro calibrated - Monitoring active");
}

// =====================================================
// SOUND THEFT ALARM (BUZZER)
// =====================================================
void soundTheftAlarm() {
  unsigned long currentTime = millis();
  
  // Pulsing alarm pattern
  if (currentTime - lastBuzzerToggle >= BUZZER_PULSE_MS) {
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
    lastBuzzerToggle = currentTime;
    
    if (buzzerState) {
      buzzerBeepCount++;
    }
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
  buzzerBeepCount = 0;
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
  
  for(int i = 0; i < HISTORY_SIZE; i++) {
    pulseHistory[i] = 0;
  }
  
  historyIndex = 0;
  lastValidPulseTime = 0;
  currentSpeed_kmh = 0.0;
  currentSpeed_ms = 0.0;
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Trip Reset!");
  delay(1000);
  
  Serial.println("[RESET] Trip data cleared");
}

// =====================================================
// END OF CODE
// =====================================================
