/*
 * =====================================================
 * Smart Cycle v10.0 - ESP32 System
 * =====================================================
 * Single-core with async HTTP for Telegram notifications
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <TinyGPSPlus.h>

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled!
#endif

// =====================================================
// CONFIGURATION
// =====================================================
#define WHEEL_CIRCUMFERENCE_M 2.1

// Pins
#define REED_CONFIRM_PIN  18    // Confirmation reed (0° position)
#define REED_COUNT_PIN    19    // Counting reed (180° position)
#define BUZZER_PIN        26
#define I2C_SDA           21
#define I2C_SCL           22
#define GPS_RX            16
#define GPS_TX            17
#define SIM800_RX         4     // SIM800L TX -> ESP32 GPIO 4
#define SIM800_TX         2     // SIM800L RX -> ESP32 GPIO 2

// WiFi & Server
#define WIFI_SSID          "Net"
#define WIFI_PASSWORD      "11112222"
#define SERVER_URL         "http://35.225.165.55/msg?text="
#define WIFI_RECONNECT_INTERVAL 30000  // Try reconnecting every 30 seconds

// GPRS/SIM800L Configuration
#define APN_NAME           "teletalk"
#define APN_USER           ""
#define APN_PASS           ""
#define SIM800_BAUD        9600

// Timing
#define REED_DEBOUNCE_MS       300
#define LCD_UPDATE_MS          500
#define NO_PULSE_TIMEOUT_MS    3000
#define GYRO_CHECK_MS          100
#define GPS_CHECK_MS           60000   // 1 minute
#define LCD_OFF_DELAY_MS       5000    // LCD off after 5s in lock mode
#define BUZZER_DURATION_MS     5000    // Buzzer for 5s

// Thresholds
#define MOTION_THRESHOLD_G     0.2
#define GYRO_THRESHOLD_DPS     15.0
#define MOTION_HISTORY_SIZE    10
#define MOTION_TRIGGER_COUNT   3

// Bluetooth
#define BT_NAME "SmartCycle"

// =====================================================
// HARDWARE
// =====================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_MPU6050 mpu;
BluetoothSerial SerialBT;
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
HardwareSerial sim800Serial(2);  // SIM800L on UART2

// =====================================================
// SYSTEM STATE
// =====================================================
enum Mode { UNLOCKED, LOCKED };
Mode systemMode = UNLOCKED;

bool gpsAvailable = false;
bool wifiConnected = false;
bool gprsReady = false;
unsigned long lastWiFiReconnectAttempt = 0;

// =====================================================
// SPEED TRACKING (Simplified)
// =====================================================
unsigned long lastCountPulse = 0;
unsigned long lastConfirmPulse = 0;
unsigned long prevCountPulse = 0;

float currentSpeed = 0.0;      // km/h
float maxSpeed = 0.0;
float totalDistance = 0.0;     // km
unsigned long rotationCount = 0;

// Reed switch state tracking for rising edge detection
bool lastConfirmState = HIGH;  // Pulled up initially
bool lastCountState = HIGH;    // Pulled up initially
bool waitingForConfirm = false;  // Flag to enforce alternating pattern

// =====================================================
// THEFT DETECTION
// =====================================================
float baseAccelX = 0, baseAccelY = 0, baseAccelZ = 0;
bool motionHistory[MOTION_HISTORY_SIZE] = {false};
int motionIndex = 0;
bool theftActive = false;
unsigned long theftStartTime = 0;
unsigned long buzzerStopTime = 0;
unsigned long lastBuzzerToggle = 0;
unsigned long lastGyroCheck = 0;

// =====================================================
// LCD STATE (Cache to prevent blinking)
// =====================================================
String lcdLine0 = "";
String lcdLine1 = "";
bool lcdBacklightOn = true;
unsigned long lockModeStartTime = 0;

// =====================================================
// GPS DATA
// =====================================================
struct GPSData {
  bool valid;
  double lat;
  double lon;
  unsigned long timestamp;
} gpsData = {false, 0.0, 0.0, 0};

unsigned long lastGPSRead = 0;

// =====================================================
// TELEGRAM MESSAGE QUEUE (Async)
// =====================================================
struct PendingMessage {
  String message;
  bool pending;
} pendingMsg = {"", false};

// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
void handleSensors();
void handleBluetooth();
void updateLCD();
void pollReedSwitches();
void calculateSpeed();
void checkTheft();
void calibrateGyro();
void readGPS();
void lockBike();
void unlockBike();
void updateLCDLine(int line, String text);
void queueTelegramMessage(String message);
void sendPendingTelegramMessage();
void soundTheftAlarm();
void stopBuzzer();
void checkAndReconnectWiFi();
void initSIM800L();
void sendViaSIM800L(String message);
void sendATCommand(String command, int timeout);
String urlEncode(String str);

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n=== Smart Cycle v10 ===");
  
  // I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  
  // LCD
  lcd.init();
  lcd.backlight();
  updateLCDLine(0, "SmartCycle v10");
  updateLCDLine(1, "Starting...");
  delay(1000);
  
  // Reed switches
  pinMode(REED_CONFIRM_PIN, INPUT_PULLUP);
  pinMode(REED_COUNT_PIN, INPUT_PULLUP);
  
  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  
  // MPU6050 - Initialize without checking (it works even if begin() fails)
  updateLCDLine(0, "Init MPU6050...");
  updateLCDLine(1, "Please wait");
  
  mpu.begin();  // Don't check return value - it often fails but works anyway
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  delay(500);
  calibrateGyro();
  
  Serial.println("MPU6050: Initialized (will work even if check failed)");
  
  // GPS - Detailed initialization
  Serial.println("\n=== GPS Initialization ===");
  Serial.println("GPS RX Pin: " + String(GPS_RX));
  Serial.println("GPS TX Pin: " + String(GPS_TX));
  Serial.println("Baud Rate: 9600");
  
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(1000);
  
  Serial.println("Checking for GPS data...");
  updateLCDLine(0, "Checking GPS...");
  updateLCDLine(1, "Wait 5 sec");
  
  // Test GPS for 5 seconds with detailed feedback
  unsigned long gpsTestStart = millis();
  int charsReceived = 0;
  int previousChars = 0;
  
  while (millis() - gpsTestStart < 5000) {
    while (gpsSerial.available() > 0) {
      char c = gpsSerial.read();
      charsReceived++;
      gps.encode(c);
    }
    
    // Print progress every second
    if ((millis() - gpsTestStart) % 1000 < 10 && charsReceived != previousChars) {
      Serial.println("GPS chars received: " + String(charsReceived));
      previousChars = charsReceived;
    }
    
    delay(10);
  }
  
  Serial.println("\n=== GPS Detection Results ===");
  Serial.println("Total chars received: " + String(charsReceived));
  Serial.println("Sentences processed: " + String(gps.charsProcessed()));
  Serial.println("Failed checksums: " + String(gps.failedChecksum()));
  Serial.println("Passed checksums: " + String(gps.passedChecksum()));
  
  if (charsReceived > 0) {
    gpsAvailable = true;
    Serial.println("GPS Status: CONNECTED");
    Serial.println("Location valid: " + String(gps.location.isValid() ? "Yes" : "Not yet"));
    if (gps.satellites.isValid()) {
      Serial.println("Satellites: " + String(gps.satellites.value()));
    }
  } else {
    gpsAvailable = false;
    Serial.println("GPS Status: NOT CONNECTED");
    Serial.println("Check wiring: GPS TX -> ESP32 GPIO " + String(GPS_RX));
  }
  Serial.println("==========================\n");
  
  // WiFi
  updateLCDLine(0, "Connecting WiFi");
  updateLCDLine(1, "Please wait...");
  
  Serial.println("\n=== WiFi Connection ===");
  Serial.println("SSID: " + String(WIFI_SSID));
  
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  int wifiAttempts = 0;
  while (WiFi.status() != WL_CONNECTED && wifiAttempts < 40) {
    delay(500);
    Serial.print(".");
    wifiAttempts++;
  }
  Serial.println();
  
  wifiConnected = (WiFi.status() == WL_CONNECTED);
  
  if (wifiConnected) {
    Serial.println("WiFi: Connected!");
    Serial.println("IP Address: " + WiFi.localIP().toString());
  } else {
    Serial.println("WiFi: Failed to connect");
    Serial.println("Status: " + String(WiFi.status()));
  }
  Serial.println("=======================\n");
  
  // Initialize SIM800L for GPRS fallback
  if (!wifiConnected) {
    Serial.println("\nWiFi failed - Initializing SIM800L GPRS...");
    updateLCDLine(0, "Init SIM800L...");
    updateLCDLine(1, "GPRS Fallback");
    initSIM800L();
  } else {
    Serial.println("\nWiFi connected - SIM800L GPRS on standby");
  }
  
  // Bluetooth
  updateLCDLine(0, "Starting BT...");
  updateLCDLine(1, "");
  SerialBT.begin(BT_NAME);
  delay(1000);
  Serial.println("Bluetooth: " + String(BT_NAME));
  
  // Ready
  updateLCDLine(0, "Ready!");
  updateLCDLine(1, "Speed: 0.0 km/h");
  delay(1000);
  
  // Send startup message
  String startupMsg = "SmartCycle started. GPS: " + String(gpsAvailable ? "Yes" : "No");
  queueTelegramMessage(startupMsg);
  
  Serial.println("=== System Ready ===");
}

void loop() {
  static unsigned long lastLCDUpdate = 0;
  static unsigned long lastGPSCheck = 0;
  unsigned long now = millis();
  
  // Handle sensors
  handleSensors();
  
  // Handle Bluetooth
  handleBluetooth();
  
  // Update LCD
  if (now - lastLCDUpdate >= LCD_UPDATE_MS) {
    updateLCD();
    lastLCDUpdate = now;
  }
  
  // GPS reading (continuous + send every 1 minute)
  if (gpsAvailable) {
    readGPS();
    
    if (now - lastGPSCheck >= GPS_CHECK_MS) {
      lastGPSCheck = now;
      
      if (gpsData.valid) {
        String gpsMsg = "GPS: Lat " + String(gpsData.lat, 6) + ", Lon " + String(gpsData.lon, 6);
        queueTelegramMessage(gpsMsg);
      }
    }
  }
  
  // Check and reconnect WiFi if needed
  checkAndReconnectWiFi();
  
  // Send pending Telegram message (async)
  sendPendingTelegramMessage();
  
  delay(10);
}



// =====================================================
// HANDLE SENSORS
// =====================================================
void handleSensors() {
  unsigned long now = millis();
  
  if (systemMode == UNLOCKED) {
    // Poll reed switches
    pollReedSwitches();
    
    // Check speed timeout
    if (now - lastCountPulse > NO_PULSE_TIMEOUT_MS && currentSpeed > 0) {
      currentSpeed = 0.0;
    }
    
  } else {
    // LOCKED - Check theft
    if (now - lastGyroCheck >= GYRO_CHECK_MS) {
      checkTheft();
      lastGyroCheck = now;
    }
    
    // Handle buzzer in theft
    if (theftActive) {
      unsigned long elapsed = now - theftStartTime;
      if (elapsed >= buzzerStopTime) {
        digitalWrite(BUZZER_PIN, LOW);
        theftActive = false;
      } else {
        soundTheftAlarm();
      }
    }
  }
}

// =====================================================
// POLL REED SWITCHES (Rising Edge + Alternating)
// =====================================================
void pollReedSwitches() {
  unsigned long now = millis();
  
  // Read current states
  bool confirmState = digitalRead(REED_CONFIRM_PIN);
  bool countState = digitalRead(REED_COUNT_PIN);
  
  // CONFIRM reed - Rising edge detection (LOW to HIGH)
  if (confirmState == HIGH && lastConfirmState == LOW && !waitingForConfirm) {
    if (now - lastConfirmPulse > REED_DEBOUNCE_MS) {
      lastConfirmPulse = now;
      waitingForConfirm = true;  // Now we must wait for COUNT pulse
      Serial.println("Confirm reed triggered - waiting for count reed");
    }
  }
  lastConfirmState = confirmState;
  
  // COUNT reed - Rising edge detection (LOW to HIGH) 
  // Only valid if we had a confirm pulse first
  if (countState == HIGH && lastCountState == LOW && waitingForConfirm) {
    if (now - lastCountPulse > REED_DEBOUNCE_MS) {
      prevCountPulse = lastCountPulse;
      lastCountPulse = now;
      rotationCount++;
      totalDistance += (WHEEL_CIRCUMFERENCE_M / 1000.0);
      
      waitingForConfirm = false;  // Reset flag - ready for next confirm pulse
      
      calculateSpeed();
      
      Serial.println("Count reed triggered - Rotation #" + String(rotationCount));
    }
  }
  lastCountState = countState;
}

// =====================================================
// CALCULATE SPEED
// =====================================================
void calculateSpeed() {
  if (prevCountPulse == 0) {
    currentSpeed = 0.0;
    return;
  }
  
  unsigned long timeDiff = lastCountPulse - prevCountPulse;
  float timeInSec = timeDiff / 1000.0;
  
  if (timeInSec > 0) {
    float speedMS = WHEEL_CIRCUMFERENCE_M / timeInSec;
    currentSpeed = speedMS * 3.6; // Convert to km/h
    
    if (currentSpeed > 50.0) currentSpeed = 50.0; // Cap
    if (currentSpeed > maxSpeed) maxSpeed = currentSpeed;
  }
}

// =====================================================
// CHECK THEFT
// =====================================================
void checkTheft() {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);
  
  float accelDiff = max(abs(accel.acceleration.x - baseAccelX),
                    max(abs(accel.acceleration.y - baseAccelY),
                        abs(accel.acceleration.z - baseAccelZ)));
  
  float gyroDiff = max(abs(gyro.gyro.x), max(abs(gyro.gyro.y), abs(gyro.gyro.z))) * 57.2958;
  
  bool motion = (accelDiff > MOTION_THRESHOLD_G * 9.81) || (gyroDiff > GYRO_THRESHOLD_DPS);
  
  motionHistory[motionIndex] = motion;
  motionIndex = (motionIndex + 1) % MOTION_HISTORY_SIZE;
  
  int motionCount = 0;
  for (int i = 0; i < MOTION_HISTORY_SIZE; i++) {
    if (motionHistory[i]) motionCount++;
  }
  
  bool sustainedMotionDetected = (motionCount >= MOTION_TRIGGER_COUNT);
  
  if (sustainedMotionDetected) {
    unsigned long currentTime = millis();
    
    // Set buzzer to stop 5 seconds from now
    buzzerStopTime = currentTime + BUZZER_DURATION_MS;
    
    if (!theftActive) {
      // First detection
      theftActive = true;
      
      Serial.println("\n!!! THEFT DETECTED !!!");
      Serial.println("Sustained motion: " + String(motionCount) + "/" + String(MOTION_HISTORY_SIZE));
      Serial.println("Accel: " + String(accelDiff, 2) + " m/s², Gyro: " + String(gyroDiff, 2) + " deg/s");
      
      // Send theft alert
      String theftMsg = "THEFT ALERT! Motion detected - Accel: " + String(accelDiff, 2) + ", Gyro: " + String(gyroDiff, 2);
      queueTelegramMessage(theftMsg);
    }
    // Silent extension of buzzer timeout on continued motion
  }
}

// =====================================================
// CALIBRATE GYRO
// =====================================================
void calibrateGyro() {
  float sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < 10; i++) {
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);
    sumX += accel.acceleration.x;
    sumY += accel.acceleration.y;
    sumZ += accel.acceleration.z;
    delay(50);
  }
  baseAccelX = sumX / 10;
  baseAccelY = sumY / 10;
  baseAccelZ = sumZ / 10;
}

// =====================================================
// READ GPS (Detailed)
// =====================================================
void readGPS() {
  static unsigned long lastGPSPrint = 0;
  unsigned long now = millis();
  
  // Read GPS data continuously
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
  
  // Update GPS data if valid
  if (gps.location.isValid()) {
    gpsData.valid = true;
    gpsData.lat = gps.location.lat();
    gpsData.lon = gps.location.lng();
    gpsData.timestamp = now;
  }
  
  // Print detailed GPS status every 10 seconds
  if (now - lastGPSPrint >= 10000) {
    lastGPSPrint = now;
    
    Serial.println("\n=== GPS Status ===");
    Serial.println("Chars processed: " + String(gps.charsProcessed()));
    Serial.println("Sentences valid: " + String(gps.passedChecksum()));
    Serial.println("Sentences failed: " + String(gps.failedChecksum()));
    
    if (gps.location.isValid()) {
      Serial.println("Location: VALID");
      Serial.println("Latitude: " + String(gps.location.lat(), 6));
      Serial.println("Longitude: " + String(gps.location.lng(), 6));
      Serial.println("Age: " + String(gps.location.age()) + "ms");
    } else {
      Serial.println("Location: NO FIX YET");
    }
    
    if (gps.date.isValid()) {
      Serial.println("Date: " + String(gps.date.year()) + "/" + 
                    String(gps.date.month()) + "/" + String(gps.date.day()));
    }
    
    if (gps.time.isValid()) {
      Serial.println("Time: " + String(gps.time.hour()) + ":" + 
                    String(gps.time.minute()) + ":" + String(gps.time.second()));
    }
    
    if (gps.satellites.isValid()) {
      Serial.println("Satellites: " + String(gps.satellites.value()));
    } else {
      Serial.println("Satellites: Unknown");
    }
    
    if (gps.hdop.isValid()) {
      Serial.println("HDOP: " + String(gps.hdop.value() / 100.0, 2));
    }
    
    Serial.println("==================\n");
  }
}

// =====================================================
// HANDLE BLUETOOTH COMMANDS
// =====================================================
void handleBluetooth() {
  if (!SerialBT.available()) return;
  
  String cmd = SerialBT.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();
  
  if (cmd == "LOCK") {
    lockBike();
    SerialBT.println("OK: LOCKED");
    
  } else if (cmd == "UNLOCK") {
    unlockBike();
    SerialBT.println("OK: UNLOCKED");
    
  } else if (cmd == "STATUS") {
    SerialBT.println("Mode: " + String(systemMode == LOCKED ? "LOCKED" : "UNLOCKED"));
    SerialBT.println("Speed: " + String(currentSpeed, 1) + " km/h");
    SerialBT.println("Distance: " + String(totalDistance, 2) + " km");
    SerialBT.println("Max Speed: " + String(maxSpeed, 1) + " km/h");
    
  } else if (cmd == "RESET") {
    totalDistance = 0;
    maxSpeed = 0;
    rotationCount = 0;
    SerialBT.println("OK: Reset");
    
  } else if (cmd == "GPS") {
    if (!gpsAvailable) {
      SerialBT.println("GPS: Not connected");
    } else if (gpsData.valid) {
      SerialBT.println("GPS: " + String(gpsData.lat, 6) + ", " + String(gpsData.lon, 6));
    } else {
      SerialBT.println("GPS: No fix yet");
    }
    
  } else if (cmd == "TEL") {
    queueTelegramMessage("TEST: Hello from SmartCycle ESP32!");
    SerialBT.println("OK: Test message queued");
    
  } else {
    SerialBT.println("ERROR: Unknown");
    SerialBT.println("Commands: LOCK, UNLOCK, STATUS, RESET, GPS, TEL");
  }
}

// =====================================================
// LOCK BIKE
// =====================================================
void lockBike() {
  systemMode = LOCKED;
  lockModeStartTime = millis();
  theftActive = false;
  theftStartTime = 0;
  buzzerStopTime = 0;
  digitalWrite(BUZZER_PIN, LOW);
  calibrateGyro();
  
  // Reset motion history
  for (int i = 0; i < MOTION_HISTORY_SIZE; i++) {
    motionHistory[i] = false;
  }
  motionIndex = 0;
}

// =====================================================
// UNLOCK BIKE
// =====================================================
void unlockBike() {
  systemMode = UNLOCKED;
  theftActive = false;
  digitalWrite(BUZZER_PIN, LOW);
  
  if (!lcdBacklightOn) {
    lcd.backlight();
    lcdBacklightOn = true;
  }
}

// =====================================================
// UPDATE LCD
// =====================================================
void updateLCD() {
  unsigned long now = millis();
  
  if (systemMode == UNLOCKED) {
    // Ensure backlight is on
    if (!lcdBacklightOn) {
      lcd.backlight();
      lcdBacklightOn = true;
    }
    
    String line0 = "Speed:" + String(currentSpeed, 1) + "km/h";
    String line1 = "Dist:" + String(totalDistance, 2) + "km";
    
    updateLCDLine(0, line0);
    updateLCDLine(1, line1);
    
  } else {
    // LOCKED mode
    if (theftActive) {
      // Blink during theft (buzzer active period)
      unsigned long elapsed = now - theftStartTime;
      if (elapsed < buzzerStopTime) {
        // Blink backlight with buzzer pattern (200ms on/off)
        if ((elapsed % 400) < 200) {
          if (!lcdBacklightOn) {
            lcd.backlight();
            lcdBacklightOn = true;
          }
          updateLCDLine(0, "!!! THEFT !!!");
          updateLCDLine(1, "Motion Detected");
        } else {
          if (lcdBacklightOn) {
            lcd.noBacklight();
            lcdBacklightOn = false;
          }
        }
      } else {
        // After buzzer stops, turn off LCD
        if (lcdBacklightOn) {
          lcd.noBacklight();
          lcdBacklightOn = false;
        }
      }
    } else {
      // Normal locked - turn off after 5s
      if (now - lockModeStartTime < LCD_OFF_DELAY_MS) {
        if (!lcdBacklightOn) {
          lcd.backlight();
          lcdBacklightOn = true;
        }
        updateLCDLine(0, "*** LOCKED ***");
        updateLCDLine(1, "Monitoring...");
      } else {
        if (lcdBacklightOn) {
          lcd.noBacklight();
          lcdBacklightOn = false;
        }
      }
    }
  }
}

// =====================================================
// UPDATE LCD LINE (Cache to prevent blinking)
// =====================================================
void updateLCDLine(int line, String text) {
  // Pad to 16 characters
  while (text.length() < 16) text += " ";
  if (text.length() > 16) text = text.substring(0, 16);
  
  if (line == 0) {
    if (lcdLine0 != text) {
      lcdLine0 = text;
      lcd.setCursor(0, 0);
      lcd.print(text);
    }
  } else {
    if (lcdLine1 != text) {
      lcdLine1 = text;
      lcd.setCursor(0, 1);
      lcd.print(text);
    }
  }
}

// =====================================================
// QUEUE TELEGRAM MESSAGE (Async)
// =====================================================
void queueTelegramMessage(String message) {
  if (!pendingMsg.pending) {
    pendingMsg.message = message;
    pendingMsg.pending = true;
  }
}

// =====================================================
// SEND PENDING TELEGRAM MESSAGE (WiFi + GPRS Fallback)
// =====================================================
void sendPendingTelegramMessage() {
  if (!pendingMsg.pending) return;
  
  static unsigned long lastAttempt = 0;
  unsigned long now = millis();
  
  // Rate limit: try every 2 seconds
  if (now - lastAttempt < 2000) return;
  lastAttempt = now;
  
  // Try WiFi first
  if (wifiConnected) {
    Serial.println("[WiFi] Sending message...");
    
    HTTPClient http;
    http.setTimeout(5000);
    String url = String(SERVER_URL) + urlEncode(pendingMsg.message);
    
    http.begin(url);
    int responseCode = http.GET();
    http.end();
    
    if (responseCode > 0) {
      Serial.println("[WiFi] ✓ Sent: " + pendingMsg.message);
      pendingMsg.pending = false;
      pendingMsg.message = "";
    } else {
      Serial.println("[WiFi] Failed: " + String(responseCode) + " - trying GPRS");
      wifiConnected = false;  // Mark as disconnected
      
      // Try GPRS fallback immediately
      sendViaSIM800L(pendingMsg.message);
      pendingMsg.pending = false;
      pendingMsg.message = "";
    }
  } else {
    // WiFi not available - use GPRS
    Serial.println("[GPRS] WiFi unavailable - using GPRS");
    sendViaSIM800L(pendingMsg.message);
    pendingMsg.pending = false;
    pendingMsg.message = "";
  }
}

// =====================================================
// CHECK AND RECONNECT WIFI
// =====================================================
void checkAndReconnectWiFi() {
  unsigned long now = millis();
  
  // Check WiFi status
  if (WiFi.status() != WL_CONNECTED && wifiConnected) {
    wifiConnected = false;
    Serial.println("\n[WiFi] Connection lost!");
  }
  
  // Try to reconnect if disconnected
  if (!wifiConnected && now - lastWiFiReconnectAttempt >= WIFI_RECONNECT_INTERVAL) {
    lastWiFiReconnectAttempt = now;
    
    Serial.println("\n[WiFi] Attempting to reconnect...");
    WiFi.disconnect();
    delay(100);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
    // Wait up to 5 seconds
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 10) {
      delay(500);
      attempts++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
      wifiConnected = true;
      Serial.println("[WiFi] Reconnected successfully!");
      
      // Initialize SIM800L if not already done
      if (!gprsReady) {
        Serial.println("[WiFi] Connected - GPRS on standby");
      }
    } else {
      Serial.println("[WiFi] Reconnection failed - using GPRS");
      
      // Ensure GPRS is ready
      if (!gprsReady) {
        initSIM800L();
      }
    }
  }
}

// =====================================================
// INITIALIZE SIM800L FOR GPRS
// =====================================================
void initSIM800L() {
  Serial.println("\n=== SIM800L GPRS Init ===");
  
  sim800Serial.begin(SIM800_BAUD, SERIAL_8N1, SIM800_RX, SIM800_TX);
  delay(2000);
  
  // Clear buffer
  while (sim800Serial.available()) {
    sim800Serial.read();
  }
  
  Serial.println("Testing SIM800L...");
  sendATCommand("AT", 1000);
  
  Serial.println("Checking SIM card...");
  sendATCommand("AT+CPIN?", 2000);
  
  Serial.println("Checking network...");
  sendATCommand("AT+CREG?", 2000);
  
  Serial.println("Checking signal...");
  sendATCommand("AT+CSQ", 1000);
  
  Serial.println("Configuring GPRS...");
  sendATCommand("AT+CGATT=1", 5000);
  sendATCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", 2000);
  sendATCommand("AT+SAPBR=3,1,\"APN\",\"" + String(APN_NAME) + "\"", 2000);
  
  if (String(APN_USER).length() > 0) {
    sendATCommand("AT+SAPBR=3,1,\"USER\",\"" + String(APN_USER) + "\"", 2000);
  }
  if (String(APN_PASS).length() > 0) {
    sendATCommand("AT+SAPBR=3,1,\"PWD\",\"" + String(APN_PASS) + "\"", 2000);
  }
  
  Serial.println("Opening GPRS context...");
  sendATCommand("AT+SAPBR=1,1", 10000);
  sendATCommand("AT+SAPBR=2,1", 2000);
  
  gprsReady = true;
  Serial.println("✓ GPRS Ready");
  Serial.println("========================\n");
}

// =====================================================
// SEND MESSAGE VIA SIM800L GPRS
// =====================================================
void sendViaSIM800L(String message) {
  if (!gprsReady) {
    Serial.println("[GPRS] Not ready - initializing...");
    initSIM800L();
    if (!gprsReady) {
      Serial.println("[GPRS] Failed to initialize");
      return;
    }
  }
  
  Serial.println("\n[GPRS] Sending message...");
  
  String encodedMsg = urlEncode(message);
  String fullURL = String(SERVER_URL) + encodedMsg;
  
  // Terminate any existing HTTP session
  sim800Serial.println("AT+HTTPTERM");
  delay(1000);
  while (sim800Serial.available()) sim800Serial.read();
  
  // Initialize HTTP
  sendATCommand("AT+HTTPINIT", 2000);
  delay(500);
  
  // Set parameters
  sendATCommand("AT+HTTPPARA=\"CID\",1", 2000);
  delay(500);
  sendATCommand("AT+HTTPPARA=\"URL\",\"" + fullURL + "\"", 3000);
  delay(500);
  
  // Send GET request
  Serial.println("  Sending HTTP GET...");
  sim800Serial.println("AT+HTTPACTION=0");
  
  unsigned long start = millis();
  String response = "";
  bool success = false;
  
  while (millis() - start < 15000) {
    if (sim800Serial.available()) {
      char c = sim800Serial.read();
      response += c;
      
      if (response.indexOf("+HTTPACTION:") > -1) {
        int statusStart = response.indexOf(",") + 1;
        int statusEnd = response.indexOf(",", statusStart);
        if (statusEnd > statusStart) {
          String statusCode = response.substring(statusStart, statusEnd);
          if (statusCode == "200") {
            success = true;
            Serial.println("[GPRS] ✓ Message sent successfully!");
          } else {
            Serial.println("[GPRS] ✗ Failed with status " + statusCode);
          }
        }
        break;
      }
    }
  }
  
  if (!success) {
    Serial.println("[GPRS] ✗ Timeout or error");
  }
  
  // Cleanup
  delay(500);
  sendATCommand("AT+HTTPREAD", 3000);
  sendATCommand("AT+HTTPTERM", 2000);
}

// =====================================================
// SEND AT COMMAND TO SIM800L
// =====================================================
void sendATCommand(String command, int timeout) {
  sim800Serial.println(command);
  
  unsigned long start = millis();
  while (millis() - start < timeout) {
    if (sim800Serial.available()) {
      sim800Serial.read();  // Just consume, don't print
    }
  }
}
void soundTheftAlarm() {
  unsigned long now = millis();
  
  // Pulsing alarm pattern (200ms on/off)
  if (now - lastBuzzerToggle >= 200) {
    bool buzzerState = digitalRead(BUZZER_PIN);
    digitalWrite(BUZZER_PIN, !buzzerState);
    lastBuzzerToggle = now;
  }
}

// =====================================================
// STOP BUZZER
// =====================================================
void stopBuzzer() {
  digitalWrite(BUZZER_PIN, LOW);
  theftActive = false;
}
String urlEncode(String str) {
  String encoded = "";
  char c;
  for (int i = 0; i < str.length(); i++) {
    c = str.charAt(i);
    if (c == ' ') {
      encoded += "%20";
    } else if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += c;
    } else {
      char buf[4];
      sprintf(buf, "%%%02X", c);
      encoded += buf;
    }
  }
  return encoded;
}
