/*
 * =====================================================
 * Smart Cycle - Complete Embedded System (ESP32)
 * =====================================================
 * Features:
 * - Dual Reed Switch speed measurement
 * - Gyro-based theft detection in lock mode
 * - GPS tracking (NEO-6M) with location logging
 * - I2C LCD display for speed
 * - Buzzer alarm system (5 sec timeout on stable state)
 * - Bluetooth lock/unlock control
 * - WiFi + Telegram alerts (Core 1 task)
 * - GPS location updates every 1 minute
 * - Instant theft alerts with GPS coordinates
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

// Check if Bluetooth is available
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to enable it
#endif

// =====================================================
// PHYSICAL CONSTANTS - CUSTOMIZE FOR YOUR BIKE
// =====================================================
#define WHEEL_CIRCUMFERENCE_M 2.1     // Wheel circumference in meters

// =====================================================
// WIFI & TELEGRAM CONFIGURATION
// =====================================================
// #define WIFI_SSID          "418-Guest"
// #define WIFI_PASSWORD      "11221133"
#define WIFI_SSID          "Tel_Laga"
#define WIFI_PASSWORD      "kuet_cse_418_Tel_Laga"
#define TELEGRAM_BOT_TOKEN "8420555116:AAHYOZOiemEQLz0BqoP74xZNNdRNDCk2nQ8"
#define TELEGRAM_CHAT_ID   "5569331875"

// =====================================================
// GPS CONFIGURATION (OPTIONAL - Can work without GPS)
// =====================================================
#define GPS_ENABLED            true   // Set to false to disable GPS completely
#define GPS_RX_PIN             16     // GPS TX -> ESP32 RX (GPIO 16)
#define GPS_TX_PIN             17     // GPS RX -> ESP32 TX (GPIO 17)
#define GPS_BAUD_RATE          9600   // NEO-6M default baud rate
#define GPS_UPDATE_INTERVAL_MS 60000  // Send GPS location every 1 minute
#define GPS_DEBUG_INTERVAL_MS  10000  // Print GPS status every 10 seconds
#define GPS_TIMEOUT_MS         120000 // Consider GPS failed if no fix after 2 minutes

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
// THEFT DETECTION THRESHOLDS (TIGHTENED)
// =====================================================
#define MOTION_THRESHOLD_G      0.5   // Acceleration threshold (in g)
#define TILT_THRESHOLD_DEG      20.0  // Tilt angle threshold (degrees)
#define GYRO_THRESHOLD_DPS      30.0  // Gyroscope rotation threshold (deg/s)
#define MOTION_HISTORY_SIZE     10    // Store last 1 second of motion data (10 x 100ms)
#define SUSTAINED_MOTION_COUNT  5     // Need 5 out of 10 readings to trigger (50% threshold)

// =====================================================
// LCD BACKLIGHT CONTROL
// =====================================================
#define LCD_BACKLIGHT_LOCK_MODE  true  // Set to false to turn off LCD backlight when locked

// =====================================================
// BLUETOOTH CONFIGURATION
// =====================================================
#define BT_DEVICE_NAME        "SmartCycle_ESP32"  // Bluetooth device name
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
TinyGPSPlus gps;                       // GPS parser
HardwareSerial GPS_Serial(2);          // Use UART2 for GPS (GPIO 16, 17)

// =====================================================
// WIFI & TELEGRAM
// =====================================================
bool wifiConnected = false;
unsigned long lastGPSUpdate = 0;

// =====================================================
// GPS DATA & STATUS
// =====================================================
struct GPSData {
  double latitude;
  double longitude;
  float altitude;
  float speed;
  int satellites;
  bool valid;
  unsigned long timestamp;
};

GPSData currentGPS = {0, 0, 0, 0, 0, false, 0};

// GPS Status Tracking
bool gpsEnabled = GPS_ENABLED;
bool gpsInitialized = false;
bool gpsHadFix = false;
unsigned long gpsStartTime = 0;
unsigned long lastGPSDebugPrint = 0;
int gpsCharsProcessed = 0;
int gpsValidSentences = 0;

// =====================================================
// INTER-CORE COMMUNICATION (IPC)
// =====================================================
QueueHandle_t theftAlertQueue;

struct TheftAlert {
  double latitude;
  double longitude;
  unsigned long timestamp;
  bool isTheft;
};

// =====================================================
// CORE 1 TASK HANDLE
// =====================================================
TaskHandle_t wifiTaskHandle = NULL;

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
unsigned long buzzerStopTime = 0;         // When to stop the buzzer
unsigned long lastBuzzerToggle = 0;
int buzzerBeepCount = 0;
bool theftEverDetected = false;           // Track if theft was ever detected

// Motion history tracking
bool motionHistory[MOTION_HISTORY_SIZE];  // Circular buffer of motion detections
int motionHistoryIndex = 0;               // Current index in circular buffer
int motionCount = 0;                      // Count of motion events in history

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
void readGPS();
void printGPSStatus();
void initializeGPS();
void updateGPSData();
void wifiTask(void* parameter);
void connectWiFi();
void sendTelegramMessage(String message);
void sendTelegramLocation(double lat, double lon, String caption);
void sendGPSUpdate();
void sendTheftAlert(TheftAlert alert);

// =====================================================
// SETUP FUNCTION
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n==========================================");
  Serial.println("    Smart Cycle - Embedded System v2.0    ");
  Serial.println("         (Bluetooth Enabled)              ");
  Serial.println("==========================================\n");
  
  // Initialize Bluetooth
  SerialBT.begin(BT_DEVICE_NAME);
  Serial.println("[INIT] Bluetooth initialized: " + String(BT_DEVICE_NAME));
  Serial.println("[INFO] Bluetooth commands: LOCK, UNLOCK, STATUS, RESET, SPEED");
  
  // Initialize GPS (Optional - Non-blocking)
  if (gpsEnabled) {
    initializeGPS();
  } else {
    Serial.println("[GPS] GPS disabled by configuration");
  }
  
  // Create IPC Queue for theft alerts
  theftAlertQueue = xQueueCreate(5, sizeof(TheftAlert));
  if (theftAlertQueue == NULL) {
    Serial.println("[ERROR] Failed to create theft alert queue!");
  } else {
    Serial.println("[INIT] IPC Queue created for theft alerts");
  }
  
  // Initialize I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  
  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Smart Cycle v2.0");
  lcd.setCursor(0, 1);
  lcd.print("BT:" + String(BT_DEVICE_NAME));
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
  Serial.println("==========================================\n");
  
  SerialBT.println("SmartCycle Ready!");
  SerialBT.println("Commands: LOCK, UNLOCK, STATUS, RESET, SPEED");
  
  // Start WiFi + Telegram task on Core 1
  xTaskCreatePinnedToCore(
    wifiTask,           // Task function
    "WiFi_Telegram",    // Task name
    16384,              // Stack size: 16KB (increased from 10KB for WiFiClientSecure)
    NULL,               // Parameters
    1,                  // Priority
    &wifiTaskHandle,    // Task handle
    1                   // Core 1 (Core 0 runs main sensors)
  );
  
  Serial.println("[INIT] WiFi/Telegram task started on Core 1");
  Serial.println("[INIT] Task stack size: 16KB (for WiFiClientSecure + HTTPClient)");
}

// =====================================================
// MAIN LOOP (CORE 0 - SENSORS)
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // Read GPS data continuously (non-blocking, optional)
  if (gpsEnabled) {
    readGPS();
  }
  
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
    buzzerBeepCount = 0;
    buzzerActive = false;
    buzzerStopTime = 0;  // Reset buzzer timer
    stopBuzzer();
    
    // Control LCD backlight based on setting
    if (!LCD_BACKLIGHT_LOCK_MODE) {
      lcd.noBacklight();
    }
    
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
    
    // Turn LCD backlight back on
    lcd.backlight();
    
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
    // Removed serial print - silent stop detection
  }
}

// =====================================================
// HANDLE LOCKED MODE (Theft Detection) - SIMPLIFIED
// =====================================================
void handleLockedMode() {
  unsigned long currentTime = millis();
  
  // Check gyro for motion
  if (currentTime - lastGyroCheck >= GYRO_CHECK_INTERVAL_MS) {
    checkGyroForTheft();
    lastGyroCheck = currentTime;
  }
  
  // Handle buzzer - simple approach
  if (buzzerActive) {
    // Check if it's time to stop the buzzer
    if (currentTime >= buzzerStopTime) {
      stopBuzzer();
      // Removed serial prints - silent buzzer stop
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
      // Removed serial print - silent operation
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
      
      // Removed serial print - silent operation
      
      reedB_lastTrigger = pulseTime;
    }
    // Removed debounce rejection print - silent operation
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
      // Removed serial print - silent rejection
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
        Serial.println("[FILTER] Smoothed speed from " + String(newSpeed_kmh, 1) + " to " + String(currentSpeed_kmh, 1) + " km/h");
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
// DISPLAY THEFT ALERT - SIMPLIFIED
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
// CHECK GYRO FOR THEFT (MOTION DETECTION) - WITH HISTORY ANALYSIS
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
  
  // Only trigger theft if sustained motion detected (8+ out of 20 readings = 40%)
  bool sustainedMotionDetected = (motionCount >= SUSTAINED_MOTION_COUNT);
  
  if (sustainedMotionDetected) {
    unsigned long currentTime = millis();
    
    // Set buzzer to stop 5 seconds from now
    buzzerStopTime = currentTime + BUZZER_TIMEOUT_MS;
    
    if (!theftDetected) {
      // First detection - only print on initial trigger
      theftDetected = true;
      theftEverDetected = true;
      buzzerActive = true;
      
      Serial.println("\n!!! THEFT DETECTED !!!");
      Serial.println("Sustained motion: " + String(motionCount) + "/" + String(MOTION_HISTORY_SIZE) + " readings");
      Serial.println("Accel deviation: " + String(maxAccelDiff, 2) + " m/s²");
      Serial.println("Gyro rate: " + String(maxGyroRate, 2) + " deg/s\n");
      
      SerialBT.println("ALERT: THEFT DETECTED!");
      SerialBT.println("Sustained motion detected - Alarm activated");
      
      // Send theft alert to Core 1 for Telegram notification
      TheftAlert alert;
      alert.latitude = currentGPS.latitude;
      alert.longitude = currentGPS.longitude;
      alert.timestamp = millis();
      alert.isTheft = true;
      xQueueSend(theftAlertQueue, &alert, 0);
    }
    // Silent extension - no prints for continued motion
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
// SOUND THEFT ALARM (BUZZER) - SAME AS BEFORE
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
// STOP BUZZER - NEW FUNCTION
// =====================================================
void stopBuzzer() {
  digitalWrite(BUZZER_PIN, LOW);
  buzzerState = false;
  buzzerActive = false;
  theftDetected = false;
  buzzerBeepCount = 0;
}

// =====================================================
// RESET TRIP DATA (OPTIONAL FUNCTION)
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
// INITIALIZE GPS (NON-BLOCKING)
// =====================================================
void initializeGPS() {
  Serial.println("[GPS] Initializing GPS module...");
  GPS_Serial.begin(GPS_BAUD_RATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  
  gpsInitialized = true;
  gpsStartTime = millis();
  
  Serial.println("[GPS] UART2 initialized (GPIO " + String(GPS_RX_PIN) + "/" + String(GPS_TX_PIN) + ")");
  Serial.println("[GPS] Baud rate: " + String(GPS_BAUD_RATE));
  Serial.println("[GPS] Waiting for satellite fix... (This may take 30-120 seconds)");
  Serial.println("[GPS] Status updates will be printed every " + String(GPS_DEBUG_INTERVAL_MS/1000) + " seconds");
  Serial.println("[GPS] NOTE: GPS is optional - system works without it!");
  
  SerialBT.println("GPS: Initializing... May take 1-2 minutes for first fix");
}

// =====================================================
// READ GPS DATA (NON-BLOCKING)
// =====================================================
void readGPS() {
  if (!gpsInitialized) return;
  
  unsigned long currentTime = millis();
  
  // Read available GPS data (non-blocking)
  while (GPS_Serial.available() > 0) {
    char c = GPS_Serial.read();
    gpsCharsProcessed++;
    
    if (gps.encode(c)) {
      gpsValidSentences++;
    }
  }
  
  // Update GPS data if we have a valid location
  if (gps.location.isUpdated() && gps.location.isValid()) {
    if (!gpsHadFix) {
      // First fix achieved!
      unsigned long timeToFix = (currentTime - gpsStartTime) / 1000;
      Serial.println("\n[GPS] ✅ FIRST FIX ACHIEVED!");
      Serial.println("[GPS] Time to fix: " + String(timeToFix) + " seconds");
      gpsHadFix = true;
    }
    
    currentGPS.latitude = gps.location.lat();
    currentGPS.longitude = gps.location.lng();
    currentGPS.altitude = gps.altitude.meters();
    currentGPS.speed = gps.speed.kmph();
    currentGPS.satellites = gps.satellites.value();
    currentGPS.valid = true;
    currentGPS.timestamp = currentTime;
  }
  
  // Print GPS status periodically for debugging
  if (currentTime - lastGPSDebugPrint >= GPS_DEBUG_INTERVAL_MS) {
    printGPSStatus();
    lastGPSDebugPrint = currentTime;
  }
}

// =====================================================
// PRINT GPS STATUS (FOR DEBUGGING)
// =====================================================
void printGPSStatus() {
  unsigned long currentTime = millis();
  unsigned long runtime = (currentTime - gpsStartTime) / 1000;
  
  Serial.println("\n========== GPS STATUS ==========");
  Serial.println("Runtime: " + String(runtime) + " seconds");
  Serial.println("Chars processed: " + String(gpsCharsProcessed));
  Serial.println("Valid sentences: " + String(gpsValidSentences));
  
  if (gps.satellites.isValid()) {
    Serial.println("Satellites: " + String(gps.satellites.value()));
  } else {
    Serial.println("Satellites: Waiting...");
  }
  
  if (gps.location.isValid()) {
    Serial.println("Status: ✅ FIX ACQUIRED");
    Serial.println("Latitude: " + String(gps.location.lat(), 6));
    Serial.println("Longitude: " + String(gps.location.lng(), 6));
    Serial.println("Altitude: " + String(gps.altitude.meters(), 1) + " m");
    Serial.println("Speed: " + String(gps.speed.kmph(), 1) + " km/h");
    Serial.println("HDOP: " + String(gps.hdop.value() / 100.0, 2));
  } else {
    if (gpsCharsProcessed == 0) {
      Serial.println("Status: ⚠️ NO DATA FROM GPS MODULE");
      Serial.println("Check: Wiring, Power (3.3V), Baud rate");
    } else if (gpsValidSentences == 0) {
      Serial.println("Status: ⚠️ RECEIVING DATA BUT INVALID");
      Serial.println("Check: Baud rate mismatch");
    } else {
      Serial.println("Status: 🔍 SEARCHING FOR SATELLITES");
      Serial.println("Tip: Move to open area with clear sky view");
      
      if (runtime > GPS_TIMEOUT_MS / 1000) {
        Serial.println("⚠️ WARNING: No fix after " + String(runtime) + "s");
        Serial.println("GPS will continue trying in background");
      }
    }
  }
  
  Serial.println("================================\n");
}

// =====================================================
// WIFI TASK (CORE 1) - SIMPLIFIED
// =====================================================
void wifiTask(void* parameter) {
  Serial.println("[Core 1] WiFi task starting...");
  
  // Small delay to let Core 0 finish setup
  delay(3000);
  
  Serial.println("[Core 1] Connecting to WiFi...");
  connectWiFi();
  
  unsigned long lastGPSSend = 0;
  TheftAlert alert;
  
  while (1) {
    // Check WiFi status
    if (WiFi.status() != WL_CONNECTED) {
      wifiConnected = false;
      Serial.println("[Core 1] WiFi lost, reconnecting...");
      connectWiFi();
      delay(5000);  // Wait before retry
      continue;
    }
    wifiConnected = true;
    
    // Check for theft alerts (non-blocking)
    if (xQueueReceive(theftAlertQueue, &alert, 0) == pdTRUE) {
      if (alert.isTheft) {
        Serial.println("[Core 1] Theft alert received!");
        sendTheftAlert(alert);
      }
    }
    
    // GPS updates (if enabled and valid)
    if (gpsEnabled && currentGPS.valid && (millis() - lastGPSSend >= GPS_UPDATE_INTERVAL_MS)) {
      sendGPSUpdate();
      lastGPSSend = millis();
    }
    
    // Yield to other tasks
    delay(500);  // Check every 500ms
  }
}

// =====================================================
// CONNECT TO WIFI (ULTRA-SIMPLIFIED)
// =====================================================
void connectWiFi() {
  Serial.println("\n[WiFi] Connecting to: " + String(WIFI_SSID));
  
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
    Serial.println("[WiFi] ✅ Connected!");
    Serial.println("[WiFi] IP: " + WiFi.localIP().toString());
    Serial.println("[WiFi] Signal: " + String(WiFi.RSSI()) + " dBm");
    
    // Network stabilization
    delay(2000);
    
    // Pre-resolve DNS
    IPAddress ip;
    WiFi.hostByName("api.telegram.org", ip);
    Serial.println("[WiFi] DNS: " + ip.toString());
    
    // Send startup message
    sendTelegramMessage("🚴 SmartCycle Online!\n✅ WiFi Connected\n📡 Signal: " + String(WiFi.RSSI()) + " dBm");
  } else {
    wifiConnected = false;
    Serial.println("[WiFi] ❌ Connection failed!");
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE (ULTRA-SIMPLIFIED)
// =====================================================
void sendTelegramMessage(String message) {
  if (!wifiConnected) return;
  
  Serial.println("[Telegram] Sending...");
  
  // Only 2 attempts max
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
    
    if (!http.begin(client, url)) continue;
    
    int httpCode = http.GET();
    http.end();
    
    if (httpCode == 200) {
      Serial.println("[Telegram] ✅ Sent!");
      return;
    } else {
      Serial.println("[Telegram] Error: " + String(httpCode));
    }
  }
  
  Serial.println("[Telegram] ❌ Failed");
}

// =====================================================
// SEND TELEGRAM LOCATION (ULTRA-SIMPLIFIED)
// =====================================================
void sendTelegramLocation(double lat, double lon, String caption) {
  if (!wifiConnected) return;
  
  Serial.println("[Telegram] Sending location...");
  
  // Only 2 attempts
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
  
  Serial.println("[Telegram] ❌ Location failed");
}

// =====================================================
// SEND GPS UPDATE (EVERY 1 MINUTE)
// =====================================================
void sendGPSUpdate() {
  if (!currentGPS.valid) {
    Serial.println("[GPS] No valid GPS data for update");
    return;
  }
  
  String message = "📍 SmartCycle Location Update\n\n";
  message += "🌍 Coordinates:\n";
  message += "Lat: " + String(currentGPS.latitude, 6) + "\n";
  message += "Lon: " + String(currentGPS.longitude, 6) + "\n\n";
  message += "🛰️ Satellites: " + String(currentGPS.satellites) + "\n";
  
  if (currentGPS.altitude > -1000) {  // Valid altitude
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
  
  Serial.println("[GPS] Location update sent to Telegram");
}

// =====================================================
// SEND THEFT ALERT (INSTANT) - Works with or without GPS
// =====================================================
void sendTheftAlert(TheftAlert alert) {
  String message = "🚨 THEFT ALERT! 🚨\n\n";
  message += "⚠️ Motion detected - Alarm active!\n";
  message += "⏰ Time: " + String(millis() / 1000) + "s\n\n";
  
  if (gpsEnabled && currentGPS.valid && alert.latitude != 0 && alert.longitude != 0) {
    // GPS available - send full location
    message += "📍 GPS Location:\n";
    message += "Lat: " + String(alert.latitude, 6) + "\n";
    message += "Lon: " + String(alert.longitude, 6) + "\n";
    message += "🛰️ Satellites: " + String(currentGPS.satellites) + "\n\n";
    message += "🗺️ Google Maps:\n";
    message += "https://www.google.com/maps?q=" + String(alert.latitude, 6) + 
               "," + String(alert.longitude, 6);
  } else if (gpsEnabled && !currentGPS.valid) {
    // GPS enabled but no fix yet
    message += "⚠️ GPS: Searching for satellites...\n";
    message += "📍 Location not available yet";
  } else {
    // GPS disabled
    message += "ℹ️ GPS disabled - Location tracking off";
  }
  
  sendTelegramMessage(message);
  
  // Also send location as pin if GPS is valid
  if (gpsEnabled && currentGPS.valid && alert.latitude != 0 && alert.longitude != 0) {
    delay(1000);
    sendTelegramLocation(alert.latitude, alert.longitude, "🚨 THEFT LOCATION");
  }
  
  Serial.println("[ALERT] Theft notification sent to Telegram" + 
                String(currentGPS.valid ? " (with GPS)" : " (no GPS)"));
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
// END OF CODE
// =====================================================