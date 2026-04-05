/*
 * =====================================================
 * Smart Cycle AR - Complete System with Telegram
 * =====================================================
 * Features:
 * - Dual Reed Switch speed measurement
 * - Gyro-based theft detection in lock mode
 * - I2C LCD display for speed
 * - Buzzer alarm system (5 sec timeout)
 * - Bluetooth lock/unlock control
 * - Telegram notifications for all events
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <AsyncTCP.h>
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
#define WIFI_CHECK_INTERVAL_MS  30000 // Check WiFi every 30 seconds

// =====================================================
// THEFT DETECTION THRESHOLDS
// =====================================================
#define MOTION_THRESHOLD_G      0.2   // Acceleration threshold (in g)
#define TILT_THRESHOLD_DEG      10.0  // Tilt angle threshold (degrees)
#define GYRO_THRESHOLD_DPS      15.0  // Gyroscope rotation threshold (deg/s)
#define MOTION_HISTORY_SIZE     10    // Store last 1 second of motion data
#define SUSTAINED_MOTION_COUNT  3     // Need 3 out of 10 readings to trigger

// =====================================================
// BLUETOOTH CONFIGURATION
// =====================================================
#define BT_DEVICE_NAME        "SmartCycle_ESP32"
#define BT_PIN                "1234"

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
bool wifiConnected = false;
unsigned long lastWiFiCheck = 0;
bool startupMessageSent = false;

// =====================================================
// TELEGRAM MESSAGE QUEUE
// =====================================================
#define MESSAGE_QUEUE_SIZE 10
String messageQueue[MESSAGE_QUEUE_SIZE];
int queueHead = 0;
int queueTail = 0;
int queueCount = 0;
unsigned long lastTelegramAttempt = 0;
#define TELEGRAM_RETRY_INTERVAL 3000  // Wait 3 seconds between queue processing
bool telegramSendInProgress = false;  // Track if async send is in progress

// For async state machine
WiFiClientSecure* telegramClient = nullptr;
String currentTelegramMessage = "";
enum TelegramState {
  TELEGRAM_IDLE,
  TELEGRAM_CONNECTING,
  TELEGRAM_SENDING,
  TELEGRAM_READING,
  TELEGRAM_CLEANUP
};
TelegramState telegramState = TELEGRAM_IDLE;
unsigned long telegramStateStartTime = 0;

// =====================================================
// REED SWITCH TRACKING
// =====================================================
bool reedA_current = HIGH;
bool reedA_last = HIGH;
unsigned long reedA_lastTrigger = 0;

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
bool theftAlertSent = false;  // Track if theft alert was sent

bool motionHistory[MOTION_HISTORY_SIZE];
int motionHistoryIndex = 0;
int motionCount = 0;

// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
void setup();
void loop();
void connectWiFi();
void checkWiFiConnection();
void queueTelegramMessage(String message);
void processTelegramQueue();
void sendTelegramMessageAsync(String message);
String urlEncode(String str);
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

// =====================================================
// SETUP FUNCTION
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n==========================================");
  Serial.println("    Smart Cycle AR - Complete System      ");
  Serial.println("      with Telegram Notifications          ");
  Serial.println("==========================================\n");
  
  // Initialize I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  
  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Smart Cycle AR");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");
  Serial.println("[INIT] LCD initialized");
  
  // Initialize WiFi first (critical for Telegram)
  connectWiFi();
  
  // Initialize Bluetooth
  SerialBT.begin(BT_DEVICE_NAME);
  Serial.println("[INIT] Bluetooth initialized: " + String(BT_DEVICE_NAME));
  
  // Initialize Reed Switches
  pinMode(REED_A_PIN, INPUT_PULLUP);
  pinMode(REED_B_PIN, INPUT_PULLUP);
  reedA_current = digitalRead(REED_A_PIN);
  reedA_last = reedA_current;
  reedB_current = digitalRead(REED_B_PIN);
  reedB_last = reedB_current;
  Serial.println("[INIT] Reed switches configured");
  
  // Initialize Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("[INIT] Buzzer configured");
  
  // Initialize MPU6050 Gyro
  if (!mpu.begin()) {
    Serial.println("[ERROR] Failed to find MPU6050 chip!");
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Gyro Error!");
    lcd.setCursor(0, 1);
    lcd.print("Check wiring");
    queueTelegramMessage("⚠️ SmartCycle Error: Gyro sensor not found!");
    delay(3000);
  } else {
    Serial.println("[INIT] MPU6050 initialized successfully");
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
  
  // Startup complete
  delay(1000);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ready to Ride!");
  lcd.setCursor(0, 1);
  lcd.print("Speed: 0.0 km/h");
  
  Serial.println("\n[READY] System initialized successfully");
  Serial.println("Mode: UNLOCKED (Speed Measurement Active)");
  Serial.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected"));
  Serial.println("==========================================\n");
  
  // Queue startup message
  queueTelegramMessage("🚴 SmartCycle AR Online!\n✅ All systems ready\n📡 WiFi: " + 
                       String(wifiConnected ? "Connected" : "Disconnected") + 
                       "\n🔓 Mode: UNLOCKED");
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // Check WiFi connection periodically
  if (currentTime - lastWiFiCheck >= WIFI_CHECK_INTERVAL_MS) {
    checkWiFiConnection();
    lastWiFiCheck = currentTime;
  }
  
  // Process Telegram message queue
  processTelegramQueue();
  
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
  
  delay(10);
}

// =====================================================
// CONNECT TO WIFI (WITH STABILIZATION)
// =====================================================
void connectWiFi() {
  Serial.println("\n========== WiFi Connection ==========");
  Serial.println("[WiFi] SSID: " + String(WIFI_SSID));
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Connecting WiFi");
  lcd.setCursor(0, 1);
  lcd.print(WIFI_SSID);
  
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
  }
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println("[WiFi] ✅ Connected successfully!");
    Serial.println("[WiFi] IP Address: " + WiFi.localIP().toString());
    Serial.println("[WiFi] Signal Strength: " + String(WiFi.RSSI()) + " dBm");
    
    // Critical: Wait for network stack to stabilize
    Serial.println("[WiFi] Stabilizing network stack...");
    delay(2000);
    
    // Pre-resolve DNS for Telegram API
    Serial.println("[WiFi] Pre-resolving Telegram API DNS...");
    IPAddress telegramIP;
    if (WiFi.hostByName("api.telegram.org", telegramIP)) {
      Serial.println("[WiFi] ✅ DNS resolved: " + telegramIP.toString());
    } else {
      Serial.println("[WiFi] ⚠️ DNS pre-resolve failed (will retry on demand)");
    }
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("WiFi Connected!");
    lcd.setCursor(0, 1);
    lcd.print(WiFi.localIP().toString());
    delay(1500);
  } else {
    wifiConnected = false;
    Serial.println("[WiFi] ❌ Connection failed!");
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("WiFi Failed!");
    lcd.setCursor(0, 1);
    lcd.print("Continuing...");
    delay(2000);
  }
  
  Serial.println("====================================\n");
}

// =====================================================
// CHECK WIFI CONNECTION (PERIODIC)
// =====================================================
void checkWiFiConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    if (wifiConnected) {
      Serial.println("[WiFi] Connection lost, reconnecting...");
      wifiConnected = false;
    }
    connectWiFi();
  } else {
    wifiConnected = true;
  }
}

// =====================================================
// QUEUE TELEGRAM MESSAGE
// =====================================================
void queueTelegramMessage(String message) {
  if (queueCount >= MESSAGE_QUEUE_SIZE) {
    Serial.println("[Telegram] Queue full, dropping oldest message");
    // Remove oldest message
    queueHead = (queueHead + 1) % MESSAGE_QUEUE_SIZE;
    queueCount--;
  }
  
  messageQueue[queueTail] = message;
  queueTail = (queueTail + 1) % MESSAGE_QUEUE_SIZE;
  queueCount++;
  
  Serial.println("[Telegram] Message queued (Queue size: " + String(queueCount) + ")");
}

// =====================================================
// PROCESS TELEGRAM QUEUE (NON-BLOCKING STATE MACHINE)
// =====================================================
void processTelegramQueue() {
  if (queueCount == 0 && telegramState == TELEGRAM_IDLE) return;
  if (!wifiConnected) {
    if (telegramState != TELEGRAM_IDLE) {
      // Reset if WiFi disconnected mid-send
      if (telegramClient) {
        telegramClient->stop();
        delete telegramClient;
        telegramClient = nullptr;
      }
      telegramState = TELEGRAM_IDLE;
      telegramSendInProgress = false;
    }
    return;
  }
  
  unsigned long currentTime = millis();
  
  // State machine for non-blocking Telegram send
  switch (telegramState) {
    case TELEGRAM_IDLE:
      // Check if we should start a new send
      if (queueCount > 0 && currentTime - lastTelegramAttempt >= TELEGRAM_RETRY_INTERVAL) {
        lastTelegramAttempt = currentTime;
        currentTelegramMessage = messageQueue[queueHead];
        
        Serial.println("[Telegram] Starting async send (Queue: " + String(queueCount) + ")");
        
        // Create client
        telegramClient = new WiFiClientSecure();
        telegramClient->setInsecure();
        telegramClient->setTimeout(1);  // Non-blocking
        
        telegramState = TELEGRAM_CONNECTING;
        telegramStateStartTime = currentTime;
        telegramSendInProgress = true;
      }
      break;
      
    case TELEGRAM_CONNECTING:
      // Try to connect (non-blocking)
      if (telegramClient->connect("api.telegram.org", 443)) {
        Serial.println("[Telegram] Connected!");
        telegramState = TELEGRAM_SENDING;
        telegramStateStartTime = currentTime;
      } else if (currentTime - telegramStateStartTime > 10000) {
        // Timeout after 10 seconds
        Serial.println("[Telegram] Connection timeout");
        telegramState = TELEGRAM_CLEANUP;
      }
      break;
      
    case TELEGRAM_SENDING:
      // Send the HTTP request
      {
        String url = "/bot" + String(TELEGRAM_BOT_TOKEN) + 
                     "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) + 
                     "&text=" + urlEncode(currentTelegramMessage);
        
        String request = "GET " + url + " HTTP/1.1\r\n";
        request += "Host: api.telegram.org\r\n";
        request += "Connection: close\r\n";
        request += "User-Agent: ESP32\r\n\r\n";
        
        telegramClient->print(request);
        Serial.println("[Telegram] Request sent");
        
        telegramState = TELEGRAM_READING;
        telegramStateStartTime = currentTime;
      }
      break;
      
    case TELEGRAM_READING:
      // Check for response (non-blocking)
      if (telegramClient->available()) {
        String response = telegramClient->readString();
        bool success = false;
        
        if (response.indexOf("200 OK") > 0 && response.indexOf("\"ok\":true") > 0) {
          success = true;
          Serial.println("[Telegram] ✅ Success!");
        } else {
          Serial.println("[Telegram] ⚠️ Unexpected response");
        }
        
        // Remove from queue if successful
        if (success && queueCount > 0) {
          queueHead = (queueHead + 1) % MESSAGE_QUEUE_SIZE;
          queueCount--;
          Serial.println("[Telegram] Dequeued (Remaining: " + String(queueCount) + ")");
        }
        
        telegramState = TELEGRAM_CLEANUP;
      } else if (!telegramClient->connected()) {
        Serial.println("[Telegram] Connection closed before response");
        telegramState = TELEGRAM_CLEANUP;
      } else if (currentTime - telegramStateStartTime > 10000) {
        Serial.println("[Telegram] Response timeout");
        telegramState = TELEGRAM_CLEANUP;
      }
      break;
      
    case TELEGRAM_CLEANUP:
      // Clean up resources
      if (telegramClient) {
        telegramClient->stop();
        delete telegramClient;
        telegramClient = nullptr;
      }
      
      telegramState = TELEGRAM_IDLE;
      telegramSendInProgress = false;
      currentTelegramMessage = "";
      Serial.println("[Telegram] Cleanup complete");
      break;
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE ASYNC (DEPRECATED - USE QUEUE)
// =====================================================
void sendTelegramMessageAsync(String message) {
  // This function is now just a wrapper for queueing
  queueTelegramMessage(message);
}

// =====================================================
// URL ENCODE HELPER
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
      SerialBT.println("OK: Bike LOCKED");
      
    } else if (command == CMD_UNLOCK) {
      unlockBike();
      SerialBT.println("OK: Bike UNLOCKED");
      
    } else if (command == CMD_STATUS) {
      sendBluetoothStatus();
      
    } else if (command == CMD_RESET) {
      resetTripData();
      SerialBT.println("OK: Trip data reset");
      
    } else if (command == CMD_SPEED) {
      SerialBT.println("Speed: " + String(currentSpeed_kmh, 2) + " km/h");
      SerialBT.println("Distance: " + String(totalDistance_km, 3) + " km");
      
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
    theftEverDetected = false;
    theftAlertSent = false;
    buzzerBeepCount = 0;
    buzzerActive = false;
    buzzerStopTime = 0;
    stopBuzzer();
    
    Serial.println("\n[BT] Entering LOCK MODE");
    initializeGyroBaseline();
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("*** LOCKED ***");
    lcd.setCursor(0, 1);
    lcd.print("via Bluetooth");
    
    queueTelegramMessage("🔒 SmartCycle LOCKED\n✅ Theft detection: ACTIVE\n🔔 You will be notified of any movement");
    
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
    buzzerActive = false;
    stopBuzzer();
    
    Serial.println("\n[BT] Entering UNLOCK MODE");
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("*** UNLOCKED ***");
    lcd.setCursor(0, 1);
    lcd.print("via Bluetooth");
    
    String theftStatus = theftEverDetected ? "\n⚠️ Theft was detected while locked!" : "";
    queueTelegramMessage("🔓 SmartCycle UNLOCKED\n✅ Ready to ride" + theftStatus);
    
    theftEverDetected = false;
    theftAlertSent = false;
    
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
  SerialBT.println("WiFi: " + String(wifiConnected ? "Connected" : "Disconnected"));
  SerialBT.println("Telegram Queue: " + String(queueCount) + " messages");
  
  if (currentMode == MODE_LOCKED) {
    SerialBT.println("Theft: " + String(theftDetected ? "DETECTED!" : "Monitoring"));
  }
  
  SerialBT.println("========================");
}

// =====================================================
// HANDLE UNLOCKED MODE
// =====================================================
void handleUnlockedMode() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastPollTime >= POLL_INTERVAL_MS) {
    pollReedSwitches();
    lastPollTime = currentTime;
  }
  
  if (currentTime - lastValidPulseTime > MAX_TIME_NO_PULSE_MS && currentSpeed_kmh > 0) {
    currentSpeed_kmh = 0.0;
    currentSpeed_ms = 0.0;
  }
}

// =====================================================
// HANDLE LOCKED MODE
// =====================================================
void handleLockedMode() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastGyroCheck >= GYRO_CHECK_INTERVAL_MS) {
    checkGyroForTheft();
    lastGyroCheck = currentTime;
  }
  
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
  
  if (timeSinceLastPulse < MIN_PULSE_GAP_MS) {
    return false;
  }
  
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
    currentSpeed_ms = 0.0;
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
      currentSpeed_ms = WHEEL_CIRCUMFERENCE_M / timeInSeconds;
      float newSpeed_kmh = currentSpeed_ms * 3.6;
      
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
// UPDATE LCD DISPLAY
// =====================================================
void updateDisplay() {
  lcd.clear();
  
  if (currentMode == MODE_UNLOCKED) {
    if (totalRotations == 0) {
      lcd.setCursor(0, 0);
      lcd.print("Ready to Ride!");
      lcd.setCursor(0, 1);
      lcd.print("WiFi:" + String(wifiConnected ? "OK" : "NO"));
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
  lcd.print("WiFi:" + String(wifiConnected ? "OK" : "NO") + " Q:" + String(queueCount));
}

// =====================================================
// DISPLAY THEFT ALERT
// =====================================================
void displayTheftAlert() {
  static bool alertBlink = false;
  alertBlink = !alertBlink;
  
  unsigned long currentTime = millis();
  
  if (buzzerActive && buzzerStopTime > currentTime) {
    unsigned long timeRemaining = buzzerStopTime - currentTime;
    int secondsRemaining = (timeRemaining / 1000) + 1;
    
    if (alertBlink) {
      lcd.setCursor(0, 0);
      lcd.print("!!! THEFT !!!");
      lcd.setCursor(0, 1);
      lcd.print("Alarm: " + String(secondsRemaining) + "s");
    } else {
      lcd.setCursor(0, 0);
      lcd.print("!!! DETECTED !!!");
      lcd.setCursor(0, 1);
      lcd.print("UNLOCK TO STOP");
    }
  } else if (theftEverDetected) {
    lcd.setCursor(0, 0);
    lcd.print("Theft Detected");
    lcd.setCursor(0, 1);
    lcd.print("Alarm Stopped");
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
  
  bool sustainedMotionDetected = (motionCount >= SUSTAINED_MOTION_COUNT);
  
  if (sustainedMotionDetected) {
    unsigned long currentTime = millis();
    buzzerStopTime = currentTime + BUZZER_TIMEOUT_MS;
    
    if (!theftDetected) {
      theftDetected = true;
      theftEverDetected = true;
      buzzerActive = true;
      
      Serial.println("\n!!! THEFT DETECTED !!!");
      Serial.println("Motion: " + String(motionCount) + "/" + String(MOTION_HISTORY_SIZE));
      
      SerialBT.println("ALERT: THEFT DETECTED!");
      
      // Send Telegram alert (only once per lock session)
      if (!theftAlertSent) {
        queueTelegramMessage("🚨 THEFT ALERT! 🚨\n⚠️ SmartCycle movement detected!\n🔒 Bike is LOCKED\n🔔 Alarm activated\n📍 Check your bike immediately!");
        theftAlertSent = true;
      }
    }
  }
}

// =====================================================
// INITIALIZE GYRO BASELINE
// =====================================================
void initializeGyroBaseline() {
  Serial.println("[GYRO] Calibrating baseline...");
  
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
    
    if (buzzerState) buzzerBeepCount++;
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
  queueTelegramMessage("🔄 Trip data reset\n✅ Distance: 0 km\n✅ Max speed: 0 km/h");
}

// =====================================================
// END OF CODE
// =====================================================
