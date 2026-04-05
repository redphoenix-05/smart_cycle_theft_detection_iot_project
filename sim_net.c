/*
 * =====================================================
 * SIM800L Telegram Demo - Send Message via GPRS
 * =====================================================
 * Hardware: ESP32 + SIM800L GSM Module
 * Purpose: Send Telegram message using GPRS/Internet
 * =====================================================
 */

#include <HardwareSerial.h>

// =====================================================
// SIM800L CONFIGURATION
// =====================================================
#define SIM800_RX_PIN  4    // ESP32 RX -> SIM800L TX
#define SIM800_TX_PIN  2    // ESP32 TX -> SIM800L RX
#define SIM800_BAUD    9600

// APN Settings (Change according to your carrier)
#define APN_NAME     "teletalk"    // For most carriers in Bangladesh: "internet" or "gpinternet"
#define APN_USER     ""            // Usually empty
#define APN_PASS     ""            // Usually empty

// Telegram Configuration
#define SERVER_URL   "http://35.225.165.55/msg?text="
#define MESSAGE      "Hi from SIM800L via GPRS!"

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
  
  Serial.println("\n=== SIM800L Telegram GPRS Demo ===");
  Serial.println("Server: " + String(SERVER_URL));
  Serial.println("===================================\n");
  
  // Initialize SIM800L
  sim800.begin(SIM800_BAUD, SERIAL_8N1, SIM800_RX_PIN, SIM800_TX_PIN);
  
  Serial.println("Waiting for SIM800L to boot...");
  delay(5000);  // Wait for module to boot
  
  // Test AT command
  Serial.println("\n1. Testing AT...");
  sendATCommand("AT", 1000);
  
  // Check if SIM card is ready
  Serial.println("\n2. Checking SIM card...");
  sendATCommand("AT+CPIN?", 2000);
  
  // Check network registration
  Serial.println("\n3. Checking network registration...");
  sendATCommand("AT+CREG?", 2000);
  
  // Check signal strength
  Serial.println("\n4. Checking signal strength...");
  sendATCommand("AT+CSQ", 1000);
  
  // Check operator
  Serial.println("\n5. Checking operator...");
  sendATCommand("AT+COPS?", 3000);
  
  // Configure GPRS
  Serial.println("\n6. Configuring GPRS...");
  setupGPRS();
  
  // Send Telegram message
  Serial.println("\n7. Sending Telegram message...");
  sendTelegramMessage(MESSAGE);
  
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
// SETUP GPRS CONNECTION
// =====================================================
void setupGPRS() {
  // Attach to GPRS
  Serial.println("  Attaching to GPRS...");
  sendATCommand("AT+CGATT=1", 5000);
  
  // Set connection type to GPRS
  Serial.println("  Setting connection type...");
  sendATCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", 2000);
  
  // Set APN
  Serial.println("  Setting APN: " + String(APN_NAME));
  sendATCommand("AT+SAPBR=3,1,\"APN\",\"" + String(APN_NAME) + "\"", 2000);
  
  // Set APN user (if needed)
  if (String(APN_USER).length() > 0) {
    sendATCommand("AT+SAPBR=3,1,\"USER\",\"" + String(APN_USER) + "\"", 2000);
  }
  
  // Set APN password (if needed)
  if (String(APN_PASS).length() > 0) {
    sendATCommand("AT+SAPBR=3,1,\"PWD\",\"" + String(APN_PASS) + "\"", 2000);
  }
  
  // Open GPRS context
  Serial.println("  Opening GPRS context...");
  sendATCommand("AT+SAPBR=1,1", 10000);
  
  // Query GPRS context (get IP address)
  Serial.println("  Getting IP address...");
  sendATCommand("AT+SAPBR=2,1", 2000);
  
  Serial.println("✓ GPRS configured");
}

// =====================================================
// SEND TELEGRAM MESSAGE VIA HTTP
// =====================================================
void sendTelegramMessage(String message) {
  Serial.println("Message: " + message);
  Serial.println();
  
  // URL encode the message
  String encodedMsg = urlEncode(message);
  String fullURL = String(SERVER_URL) + encodedMsg;
  
  Serial.println("URL: " + fullURL);
  Serial.println();
  
  // Initialize HTTP
  Serial.println("  Initializing HTTP...");
  sendATCommand("AT+HTTPINIT", 2000);
  
  // Set HTTP parameters
  Serial.println("  Setting HTTP parameters...");
  sendATCommand("AT+HTTPPARA=\"CID\",1", 2000);
  sendATCommand("AT+HTTPPARA=\"URL\",\"" + fullURL + "\"", 2000);
  
  // Set HTTP action (GET request)
  Serial.println("  Sending HTTP GET request...");
  sendATCommand("AT+HTTPACTION=0", 10000);
  
  // Read HTTP response
  Serial.println("  Reading response...");
  sendATCommand("AT+HTTPREAD", 5000);
  
  // Terminate HTTP
  Serial.println("  Terminating HTTP...");
  sendATCommand("AT+HTTPTERM", 2000);
  
  Serial.println("\n✓ Telegram message sent!");
}

// =====================================================
// URL ENCODE
// =====================================================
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
