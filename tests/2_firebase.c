// ----------------------- Libraries -----------------------
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <FirebaseClient.h>

// ----------------------- Pins ----------------------------
const int vibrationPin = 34; // vibration sensor input
const int buzzerPin = 26;    // buzzer output

// ----------------------- Sampling & Analysis -----------------------
const int sampleInterval = 100;       // 100 ms
const int windowDuration = 5000;      // 5 seconds
const int analysisInterval = 2000;    // 2 seconds
const float vibrationRatioThreshold = 0.08; // 8% of samples

const int maxSamples = windowDuration / sampleInterval;
int samples[maxSamples];
int sampleIndex = 0;

unsigned long lastSampleTime = 0;
unsigned long lastAnalysisTime = 0;

// ----------------------- Buzzer -----------------------
bool buzzerActive = false;
unsigned long buzzerStartTime = 0;
const int buzzerDuration = 2000; // 2 seconds

// ----------------------- Wi-Fi -----------------------
const char* ssid = "418-Guest";
const char* password = "11221133";

// ----------------------- Firebase -----------------------
// Replace with your Firebase project credentials
UserAuth user_auth("AIzaSyBdE2-QO6nCsEaHLCLCF2e7W6fcw6YUlU4", "firstbytedatathon.1@gmail.com", "KuetDataThon#2025");
FirebaseApp app;
WiFiClientSecure ssl_client1, ssl_client2;
AsyncClient async_client1(ssl_client1), async_client2(ssl_client2);
RealtimeDatabase Database;
AsyncResult dbResult;

// ----------------------- Function Declarations -----------------------
void asyncCB(AsyncResult &aResult);
void processData(AsyncResult &aResult);

void setup() {
  Serial.begin(115200);

  // --- Initialize pins ---
  pinMode(vibrationPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  // --- Initialize sample buffer ---
  for(int i = 0; i < maxSamples; i++) samples[i] = 0;

  // --- Connect Wi-Fi ---
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println("\nWiFi connected, IP: " + String(WiFi.localIP()));

  // --- SSL client options ---
  ssl_client1.setInsecure();
  ssl_client2.setInsecure();

  // --- Initialize Firebase ---
  initializeApp(async_client1, app, getAuth(user_auth), processData, "AuthTask");
  app.getApp<RealtimeDatabase>(Database);
  Database.url("https://abcd-7d912-default-rtdb.asia-southeast1.firebasedatabase.app"); // Example: https://your-project-id.firebaseio.com/
}

void loop() {
  unsigned long currentTime = millis();

  // --- Keep Firebase async tasks running ---
  app.loop();

  // --- Take vibration samples every 100ms ---
  if(currentTime - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentTime;
    samples[sampleIndex] = digitalRead(vibrationPin);
    sampleIndex = (sampleIndex + 1) % maxSamples;
  }

  // --- Analyze samples every 2s ---
  if(currentTime - lastAnalysisTime >= analysisInterval) {
    lastAnalysisTime = currentTime;

    int highCount = 0;
    for(int i = 0; i < maxSamples; i++) {
      if(samples[i] == HIGH) highCount++;
    }
    float ratio = (float)highCount / maxSamples;
    Serial.print("Vibration ratio: ");
    Serial.println(ratio);

    // --- Activate buzzer and send Firebase alert ---
    if(ratio >= vibrationRatioThreshold && !buzzerActive && app.ready()) {
      Serial.println("THEFT DETECTED! Activating buzzer!");
      digitalWrite(buzzerPin, HIGH);
      buzzerActive = true;
      buzzerStartTime = currentTime;

      // --- Send alert to Firebase asynchronously ---
      String path = "/alerts/" + String(currentTime);
      Database.set<String>(async_client1, path + "/status", "active", processData, "AlertTask");
      Database.set<int>(async_client1, path + "/duration", buzzerDuration, processData, "AlertTask");
    }
  }

  // --- Turn off buzzer after 2s ---
  if(buzzerActive && (currentTime - buzzerStartTime >= buzzerDuration)) {
    digitalWrite(buzzerPin, LOW);
    buzzerActive = false;
    Serial.println("Buzzer OFF");

    // --- Update Firebase status ---
    if(app.ready()) {
      String path = "/alerts/" + String(currentTime);
      Database.set<String>(async_client1, path + "/status", "inactive", processData, "AlertTask");
    }
  }

  // --- Process async Firebase results ---
  processData(dbResult);
}

// ----------------------- Firebase Callback -----------------------
void asyncCB(AsyncResult &aResult) {
  processData(aResult);
}

void processData(AsyncResult &aResult) {
  if (!aResult.isResult()) return;

  if(aResult.isError())
    Firebase.printf("Error task: %s, msg: %s, code: %d\n", 
                    aResult.uid().c_str(), 
                    aResult.error().message().c_str(), 
                    aResult.error().code());
  
  if(aResult.available())
    Firebase.printf("Task: %s, payload: %s\n", aResult.uid().c_str(), aResult.c_str());
}
