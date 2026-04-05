#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include <addons/RTDBHelper.h>

// -------------------- Wi-Fi Credentials --------------------
#define WIFI_SSID "Tel_Laga"
#define WIFI_PASSWORD "kuet_cse_418_Tel_Laga"

// -------------------- Firebase Credentials --------------------
#define API_KEY "AIzaSyBdE2-QO6nCsEaHLCLCF2e7W6fcw6YUlU4"
#define DATABASE_URL "https://abcd-7d912-default-rtdb.asia-southeast1.firebasedatabase.app"  // e.g., https://project-id.firebaseio.com
#define USER_EMAIL "firstbytedatathon.1@gmail.com"
#define USER_PASSWORD "KuetDataThon#2025"

// -------------------- Vibration/Buzzer Pins --------------------
const int vibrationPin = 34;
const int buzzerPin = 26;

// -------------------- Sampling/Analysis --------------------
const int sampleInterval = 100;       // ms
const int windowDuration = 5000;      // 5 seconds
const int analysisInterval = 2000;    // 2 seconds
const float vibrationRatioThreshold = 0.08;

const int maxSamples = windowDuration / sampleInterval;
int samples[maxSamples];
int sampleIndex = 0;

unsigned long lastSampleTime = 0;
unsigned long lastAnalysisTime = 0;

// -------------------- Buzzer --------------------
bool buzzerActive = false;
unsigned long buzzerStartTime = 0;
const int buzzerDuration = 2000; // 2 seconds

// -------------------- Firebase Objects --------------------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// -------------------- Timing --------------------
unsigned long currentMillis = 0;

void setup() {
  pinMode(27, OUTPUT);
  digitalWrite(27, HIGH);
  Serial.begin(115200);

  // Initialize pins
  pinMode(vibrationPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  // Initialize sample buffer
  for(int i = 0; i < maxSamples; i++) samples[i] = 0;

  // Connect to Wi-Fi
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println("\nWiFi connected, IP: " + String(WiFi.localIP()));

  // Configure Firebase
  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  config.token_status_callback = tokenStatusCallback; // optional callback

  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;

  Firebase.begin(&config, &auth);
  Firebase.reconnectNetwork(true);

  // Optional buffer size for large payloads
  fbdo.setBSSLBufferSize(4096, 1024);
  fbdo.setResponseSize(2048);
}

void loop() {
  currentMillis = millis();

  // Take vibration sample every 100 ms
  if(currentMillis - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentMillis;
    samples[sampleIndex] = digitalRead(vibrationPin);
    sampleIndex = (sampleIndex + 1) % maxSamples;
  }

  // Analyze last 5 seconds every 2 seconds
  if(currentMillis - lastAnalysisTime >= analysisInterval) {
    lastAnalysisTime = currentMillis;

    int highCount = 0;
    for(int i = 0; i < maxSamples; i++) {
      if(samples[i] == HIGH) highCount++;
    }
    float ratio = (float)highCount / maxSamples;
    Serial.print("Vibration ratio: ");
    Serial.println(ratio);

    if(ratio >= vibrationRatioThreshold && !buzzerActive && Firebase.ready()) {
      Serial.println("THEFT DETECTED! Activating buzzer!");
      digitalWrite(buzzerPin, HIGH);
      buzzerActive = true;
      buzzerStartTime = currentMillis;

      // Send alert to Firebase
      String path = "/alerts/" + String(currentMillis);
      if(Firebase.RTDB.setString(&fbdo, path + "/status", "active"))
        Serial.println("Alert sent to Firebase");
      else
        Serial.println(fbdo.errorReason());

      if(Firebase.RTDB.setInt(&fbdo, path + "/duration", buzzerDuration))
        Serial.println("Duration sent to Firebase");
      else
        Serial.println(fbdo.errorReason());
    }
  }

  // Turn off buzzer after 2 seconds
  if(buzzerActive && (currentMillis - buzzerStartTime >= buzzerDuration)) {
    digitalWrite(buzzerPin, LOW);
    buzzerActive = false;
    Serial.println("Buzzer OFF");

    if(Firebase.ready()) {
      String path = "/alerts/" + String(currentMillis);
      if(Firebase.RTDB.setString(&fbdo, path + "/status", "inactive"))
        Serial.println("Status updated to inactive in Firebase");
      else
        Serial.println(fbdo.errorReason());
    }
  }
}
