/*
 * =====================================================
 * SIM800L SMS Demo - Send "Hi" SMS
 * =====================================================
 * Hardware: ESP32 + SIM800L GSM Module
 * Purpose: Send SMS to +8801968199036
 * =====================================================
 */

#include <HardwareSerial.h>

// =====================================================
// SIM800L CONFIGURATION
// =====================================================
#define SIM800_RX_PIN  4    // ESP32 RX -> SIM800L TX
#define SIM800_TX_PIN  2    // ESP32 TX -> SIM800L RX
#define SIM800_BAUD    9600

// Phone number to send SMS to
#define PHONE_NUMBER "+8801968199036"

// =====================================================
// HARDWARE
// =====================================================
HardwareSerial sim800(2);  // Use UART2

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n=== SIM800L SMS Demo ===");
  Serial.println("Target: " + String(PHONE_NUMBER));
  Serial.println("========================\n");
  
  // Initialize SIM800L
  sim800.begin(SIM800_BAUD, SERIAL_8N1, SIM800_RX_PIN, SIM800_TX_PIN);
  
  Serial.println("Initializing SIM800L...");
  delay(3000);  // Wait for module to boot
  
  // Test AT command
  Serial.println("Testing AT...");
  sendATCommand("AT", 1000);
  
  // Check if SIM card is ready
  Serial.println("Checking SIM card...");
  sendATCommand("AT+CPIN?", 2000);
  
  // Check network registration
  Serial.println("Checking network...");
  sendATCommand("AT+CREG?", 2000);
  
  // Check signal strength
  Serial.println("Checking signal...");
  sendATCommand("AT+CSQ", 1000);
  
  // Set SMS mode to text
  Serial.println("Setting SMS text mode...");
  sendATCommand("AT+CMGF=1", 1000);
  
  delay(2000);
  
  // Send SMS
  Serial.println("\n=== Sending SMS ===");
  sendSMS(PHONE_NUMBER, "Hi");
  
  Serial.println("\n=== Demo Complete ===");
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  // Print any incoming data from SIM800L
  if (sim800.available()) {
    Serial.write(sim800.read());
  }
  
  // Send any Serial input to SIM800L (for testing)
  if (Serial.available()) {
    sim800.write(Serial.read());
  }
}

// =====================================================
// SEND AT COMMAND
// =====================================================
void sendATCommand(String command, int timeout) {
  Serial.println(">> " + command);
  
  sim800.println(command);
  
  unsigned long start = millis();
  String response = "";
  
  while (millis() - start < timeout) {
    if (sim800.available()) {
      char c = sim800.read();
      response += c;
      Serial.write(c);
    }
  }
  
  Serial.println();
}

// =====================================================
// SEND SMS
// =====================================================
void sendSMS(String phoneNumber, String message) {
  Serial.println("To: " + phoneNumber);
  Serial.println("Message: " + message);
  Serial.println();
  
  // Set recipient
  sim800.print("AT+CMGS=\"");
  sim800.print(phoneNumber);
  sim800.println("\"");
  
  delay(1000);
  
  // Print response
  while (sim800.available()) {
    Serial.write(sim800.read());
  }
  
  // Send message
  sim800.print(message);
  delay(500);
  
  // Send Ctrl+Z to send SMS
  sim800.write(26);
  
  Serial.println("Sending...");
  
  // Wait for response (up to 10 seconds)
  unsigned long start = millis();
  while (millis() - start < 10000) {
    if (sim800.available()) {
      String response = sim800.readString();
      Serial.print(response);
      
      if (response.indexOf("OK") != -1) {
        Serial.println("\n✓ SMS sent successfully!");
        return;
      }
      
      if (response.indexOf("ERROR") != -1) {
        Serial.println("\n✗ SMS failed!");
        return;
      }
    }
  }
  
  Serial.println("\n⚠ Timeout - check if SMS was sent");
}
