#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// Physical constants - modify based on your bicycle
#define WHEEL_DIAMETER_CM     66.0    // 26" wheel = ~66cm diameter
#define WHEEL_RADIUS_CM       33.0    // Half of diameter
#define WHEEL_CIRCUMFERENCE_CM 207.35 // 2 * PI * radius (approximately)
#define WHEEL_CIRCUMFERENCE_M  2.0735 // In meters
#define REED_SWITCH_PIN       15      // Digital pin for reed switch (GPIO 15 - tested working)
#define POLL_INTERVAL_MS      50      // Poll reed switch every 50ms
#define MIN_PULSE_GAP_MS      300     // Minimum gap between valid pulses (increased from 100ms)
#define DISPLAY_UPDATE_MS     500     // Update display every 500ms
#define MAX_TIME_NO_PULSE_MS  3000    // 3 seconds - if no pulse, speed = 0
#define MAX_REASONABLE_SPEED  50.0    // Maximum reasonable bike speed in km/h (spike filter)
#define HISTORY_SIZE          20      // Store last 20 pulse times for analysis

// LCD setup
LiquidCrystal_I2C lcd(0x27, 16, 2); // address, cols, rows

// Reed switch state tracking
bool currentReedState = HIGH;
bool lastReedState = HIGH;
unsigned long lastPollTime = 0;

// Pulse history and timing
unsigned long pulseHistory[HISTORY_SIZE];
int historyIndex = 0;
int validPulseCount = 0;
unsigned long lastValidPulseTime = 0;
unsigned long lastDisplayUpdate = 0;

// Speed and distance tracking
float currentSpeed_kmh = 0.0;
float maxSpeed_kmh = 0.0;
float totalDistance_km = 0.0;
unsigned long totalPulses = 0;

// Function prototypes
void pollReedSwitch();
void processPulseHistory();
void calculateSpeed();
void updateDisplay();
void addPulseToHistory(unsigned long pulseTime);
bool isValidPulse(unsigned long pulseTime);
void resetTrip();

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n=== ESP32 Bike Speedometer (Polling Method) ===");
  Serial.println("Reed Switch Pin: GPIO " + String(REED_SWITCH_PIN));
  Serial.println("Poll Interval: " + String(POLL_INTERVAL_MS) + "ms");
  
  // Initialize LCD
  Wire.begin(21, 22);  // SDA, SCL for ESP32
  lcd.init();
  lcd.backlight();
  Serial.println("LCD initialized");
  
  // Initialize reed switch pin
  pinMode(REED_SWITCH_PIN, INPUT_PULLUP);
  currentReedState = digitalRead(REED_SWITCH_PIN);
  lastReedState = currentReedState;
  Serial.println("Reed switch initialized - Initial state: " + String(currentReedState ? "HIGH" : "LOW"));
  
  // Initialize pulse history
  for(int i = 0; i < HISTORY_SIZE; i++) {
    pulseHistory[i] = 0;
  }
  
  // Display startup
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Bike Speedometer");
  lcd.setCursor(0, 1);
  lcd.print("Polling Mode");
  delay(2000);
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Waiting for");
  lcd.setCursor(0, 1);
  lcd.print("magnet pulse...");
  
  Serial.println("System ready - polling every " + String(POLL_INTERVAL_MS) + "ms");
  Serial.println("Wheel circumference: " + String(WHEEL_CIRCUMFERENCE_M) + "m");
  Serial.println("===================================\n");
}

void loop() {
  unsigned long currentTime = millis();
  
  // Poll reed switch every 50ms
  if (currentTime - lastPollTime >= POLL_INTERVAL_MS) {
    pollReedSwitch();
    lastPollTime = currentTime;
  }
  
  // Process pulse history and calculate speed
  processPulseHistory();
  
  // Update display every 500ms
  if (currentTime - lastDisplayUpdate >= DISPLAY_UPDATE_MS) {
    updateDisplay();
    lastDisplayUpdate = currentTime;
  }
  
  // Check if bike has stopped
  if (currentTime - lastValidPulseTime > MAX_TIME_NO_PULSE_MS && currentSpeed_kmh > 0) {
    currentSpeed_kmh = 0.0;
    Serial.println("Speed reset to 0 - no pulse detected");
  }
  
  // Small delay to prevent excessive CPU usage
  delay(10);
}

// Poll reed switch and detect state changes
void pollReedSwitch() {
  currentReedState = digitalRead(REED_SWITCH_PIN);
  
  // Debug output like your working test
  if (currentReedState == LOW) {
    Serial.print("1"); // Reed closed (magnet near)
  } else {
    Serial.print("0"); // Reed open (magnet away)
  }
  
  // Detect falling edge (HIGH to LOW transition) - magnet approaching
  if (lastReedState == HIGH && currentReedState == LOW) {
    Serial.println(""); // New line for pulse detection
    unsigned long pulseTime = millis();
    
    // Check if this is a valid pulse (debounce)
    if (isValidPulse(pulseTime)) {
      addPulseToHistory(pulseTime);
      lastValidPulseTime = pulseTime;
      validPulseCount++;
      totalPulses++;
      
      // Add distance
      totalDistance_km += (WHEEL_CIRCUMFERENCE_M / 1000.0);
      
      // Calculate and update speed immediately
      calculateSpeed();
      
      Serial.println("*** VALID PULSE #" + String(totalPulses) + " at " + String(pulseTime) + "ms ***");
      Serial.println("*** Current speed: " + String(currentSpeed_kmh, 2) + " km/h ***");
    } else {
      Serial.println("*** Pulse rejected - too close to previous pulse ***");
    }
  }
  
  lastReedState = currentReedState;
}

// Add pulse to circular buffer history
void addPulseToHistory(unsigned long pulseTime) {
  pulseHistory[historyIndex] = pulseTime;
  historyIndex = (historyIndex + 1) % HISTORY_SIZE;
}

// Check if pulse is valid (not too close to previous pulse)
bool isValidPulse(unsigned long pulseTime) {
  if (validPulseCount == 0) return true; // First pulse is always valid
  
  unsigned long timeSinceLastPulse = pulseTime - lastValidPulseTime;
  
  // Check minimum gap
  if (timeSinceLastPulse < MIN_PULSE_GAP_MS) {
    Serial.println("*** Rejected: Too close (" + String(timeSinceLastPulse) + "ms gap) ***");
    return false;
  }
  
  // Check if resulting speed would be reasonable
  if (validPulseCount >= 1) {
    float timeInSeconds = timeSinceLastPulse / 1000.0;
    float testSpeed_ms = WHEEL_CIRCUMFERENCE_M / timeInSeconds;
    float testSpeed_kmh = testSpeed_ms * 3.6;
    
    if (testSpeed_kmh > MAX_REASONABLE_SPEED) {
      Serial.println("*** Rejected: Speed too high (" + String(testSpeed_kmh, 1) + " km/h) ***");
      return false;
    }
  }
  
  return true;
}

// Process pulse history to find patterns and calculate speed
void processPulseHistory() {
  // This function can be enhanced to detect patterns, 
  // remove outliers, or implement more sophisticated filtering
  // For now, we rely on the immediate calculation in pollReedSwitch()
}

void calculateSpeed() {
  if (validPulseCount < 2) {
    currentSpeed_kmh = 0.0;
    return;
  }
  
  // Find the two most recent valid pulses
  unsigned long latestPulse = 0;
  unsigned long secondLatestPulse = 0;
  
  // Scan through history to find two most recent pulses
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
      float speed_ms = WHEEL_CIRCUMFERENCE_M / timeInSeconds;
      float newSpeed_kmh = speed_ms * 3.6; // Convert to km/h
      
      // Apply simple smoothing filter to reduce spikes
      if (validPulseCount >= 3 && abs(newSpeed_kmh - currentSpeed_kmh) > 10.0) {
        // Large change detected, use weighted average
        currentSpeed_kmh = (currentSpeed_kmh * 0.7) + (newSpeed_kmh * 0.3);
        Serial.println("*** Smoothed speed from " + String(newSpeed_kmh, 1) + " to " + String(currentSpeed_kmh, 1) + " km/h ***");
      } else {
        // Normal update
        currentSpeed_kmh = newSpeed_kmh;
      }
      
      // Cap maximum speed as final safety
      if (currentSpeed_kmh > MAX_REASONABLE_SPEED) {
        currentSpeed_kmh = MAX_REASONABLE_SPEED;
        Serial.println("*** Speed capped at " + String(MAX_REASONABLE_SPEED, 1) + " km/h ***");
      }
      
      // Update max speed
      if (currentSpeed_kmh > maxSpeed_kmh) {
        maxSpeed_kmh = currentSpeed_kmh;
      }
    }
  }
}

void updateDisplay() {
  lcd.clear();
  
  // If no valid pulses yet, show status with real-time reed state
  if (totalPulses == 0) {
    lcd.setCursor(0, 0);
    if (currentReedState == LOW) {
      lcd.print("REED: CLOSED   ");
    } else {
      lcd.print("REED: OPEN     ");
    }
    lcd.setCursor(0, 1);
    lcd.print("Waiting pulse...");
  } else {
    // Normal display after first pulse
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
  
  // Debug info to serial (less frequent now due to continuous reed output)
  static unsigned long lastDetailedDebug = 0;
  if (millis() - lastDetailedDebug > 2000) { // Every 2 seconds
    Serial.println("");
    Serial.println("=== DEBUG: Speed: " + String(currentSpeed_kmh, 2) + 
                  " km/h, Distance: " + String(totalDistance_km, 3) + 
                  " km, Pulses: " + String(totalPulses) + " ===");
    lastDetailedDebug = millis();
  }
}
  

void resetTrip() {
  // Function to reset trip data (can be called manually or with a button)
  totalDistance_km = 0.0;
  maxSpeed_kmh = 0.0;
  totalPulses = 0;
  validPulseCount = 0;
  
  // Clear pulse history
  for(int i = 0; i < HISTORY_SIZE; i++) {
    pulseHistory[i] = 0;
  }
  historyIndex = 0;
  lastValidPulseTime = 0;
  currentSpeed_kmh = 0.0;
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Trip Reset!");
  delay(1000);
}
