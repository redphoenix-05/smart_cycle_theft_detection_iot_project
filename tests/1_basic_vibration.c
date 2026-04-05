// Pins
const int vibrationPin = 34; // Digital input from vibration sensor
const int buzzerPin = 26;    // Digital output to buzzer

// Constants
const int sampleInterval = 100;       // ms
const int windowDuration = 5000;      // 5 seconds
const int analysisInterval = 2000;    // 2 seconds
const float vibrationRatioThreshold = 0.08; // 30% of samples HIGH triggers alarm

// Variables
const int maxSamples = windowDuration / sampleInterval; // 50 samples
int samples[maxSamples];
int sampleIndex = 0;

unsigned long lastSampleTime = 0;
unsigned long lastAnalysisTime = 0;

bool buzzerActive = false;
unsigned long buzzerStartTime = 0;
const int buzzerDuration = 2000; // 2 seconds

void setup() {
  pinMode(27, OUTPUT);
  digitalWrite(27, HIGH);
  
  Serial.begin(115200);
  pinMode(vibrationPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  // Initialize sample buffer
  for(int i=0; i<maxSamples; i++) samples[i] = 0;
}

void loop() {
  unsigned long currentTime = millis();

  // 1. Take digital vibration sample every 100 ms
  if (currentTime - lastSampleTime >= sampleInterval) {
    lastSampleTime = currentTime;

    int vibrationValue = digitalRead(vibrationPin);
    samples[sampleIndex] = vibrationValue;
    sampleIndex = (sampleIndex + 1) % maxSamples; // circular buffer

    //Serial.print("Sample: ");
    //Serial.println(vibrationValue);
  }

  // 2. Analyze last 5 seconds every 2 seconds
  if (currentTime - lastAnalysisTime >= analysisInterval) {
    lastAnalysisTime = currentTime;

    int highCount = 0;
    for (int i = 0; i < maxSamples; i++) {
      if (samples[i] == HIGH) highCount++;
    }

    float ratio = (float)highCount / maxSamples;
    Serial.print("Vibration ratio: ");
    Serial.println(ratio);

    if (ratio >= vibrationRatioThreshold && !buzzerActive) {
      Serial.println("THEFT DETECTED! Activating buzzer!");
      digitalWrite(buzzerPin, HIGH);
      buzzerActive = true;
      buzzerStartTime = currentTime; // start timer for buzzer
    }
  }

  // 3. Turn off buzzer after 2 seconds without blocking
  if (buzzerActive && (currentTime - buzzerStartTime >= buzzerDuration)) {
    digitalWrite(buzzerPin, LOW);
    buzzerActive = false;
    Serial.println("Buzzer OFF");
  }
}
