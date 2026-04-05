#define REED_PIN 15  // GPIO where reed switch is connected

void setup() {
  Serial.begin(115200);
  pinMode(REED_PIN, INPUT_PULLUP); // enable internal pull-up
  Serial.println("Reed switch test started");
}

void loop() {
  if (digitalRead(REED_PIN) == LOW) {
    Serial.println("REED CLOSED (magnet near)");
  } else {
    // Serial.println("REED OPEN (magnet away)");
  }
  delay(300); // print every 0.3 seconds
}
