/*
 * =====================================================
 * Smart Cycle - SIMPLIFIED FOR TESTING
 * =====================================================
 * Single Core - WiFi/Telegram ONLY
 * No GPS, No Sensors - Just Telegram Test
 * =====================================================
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

// =====================================================
// WIFI & TELEGRAM CONFIGURATION
// =====================================================
#define WIFI_SSID          "Tel_Laga"
#define WIFI_PASSWORD      "kuet_cse_418_Tel_Laga"
#define TELEGRAM_BOT_TOKEN "8420555116:AAHYOZOiemEQLz0BqoP74xZNNdRNDCk2nQ8"
#define TELEGRAM_CHAT_ID   "5569331875"

// =====================================================
// GLOBAL VARIABLES
// =====================================================
bool wifiConnected = false;
unsigned long lastMessageTime = 0;
int messageCount = 0;

// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
void connectWiFi();
void sendTelegramMessage(String message);
String urlEncode(String str);

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(2000);  // Give serial time to initialize
  
  Serial.println("\n==========================================");
  Serial.println("   SmartCycle - Telegram Test (Simplified)");
  Serial.println("==========================================\n");
  
  // Connect to WiFi (blocking - wait for connection)
  connectWiFi();
  
  Serial.println("\n[READY] Setup complete");
  Serial.println("Sending message every 10 seconds...\n");
}

// =====================================================
// MAIN LOOP (SINGLE CORE)
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // Check WiFi
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    Serial.println("[WiFi] Connection lost, reconnecting...");
    connectWiFi();
  } else {
    wifiConnected = true;
  }
  
  // Send message every 10 seconds
  if (wifiConnected && (currentTime - lastMessageTime >= 10000)) {
    messageCount++;
    
    String message = "📨 SmartCycle Test #" + String(messageCount) + "\n";
    message += "⏰ Uptime: " + String(currentTime / 1000) + "s\n";
    message += "📡 Signal: " + String(WiFi.RSSI()) + " dBm\n";
    message += "✅ Working!";
    
    sendTelegramMessage(message);
    lastMessageTime = currentTime;
  }
  
  delay(100);
}

// =====================================================
// CONNECT TO WIFI
// =====================================================
void connectWiFi() {
  Serial.println("[WiFi] SSID: " + String(WIFI_SSID));
  Serial.print("[WiFi] Connecting");
  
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
    
    // Stabilize network
    Serial.println("[WiFi] Stabilizing...");
    delay(2000);
    
    // Pre-resolve DNS
    IPAddress ip;
    if (WiFi.hostByName("api.telegram.org", ip)) {
      Serial.println("[WiFi] DNS OK: " + ip.toString());
    }
    
    // Send startup message
    sendTelegramMessage("🚴 SmartCycle Test Started!\n✅ WiFi Connected");
  } else {
    wifiConnected = false;
    Serial.println("[WiFi] ❌ Failed!");
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE
// =====================================================
void sendTelegramMessage(String message) {
  if (!wifiConnected) {
    Serial.println("[Telegram] No WiFi");
    return;
  }
  
  Serial.println("\n[Telegram] Sending message #" + String(messageCount) + "...");
  
  // Single attempt - no retries in this test
  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15);
  
  HTTPClient http;
  http.setTimeout(15000);
  
  String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + 
               "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) + 
               "&text=" + urlEncode(message);
  
  if (!http.begin(client, url)) {
    Serial.println("[Telegram] ❌ Begin failed");
    return;
  }
  
  int httpCode = http.GET();
  Serial.println("[Telegram] Response: " + String(httpCode));
  
  if (httpCode == 200) {
    Serial.println("[Telegram] ✅ SUCCESS!");
  } else {
    Serial.println("[Telegram] ❌ Error: " + String(httpCode));
    Serial.println("[Telegram] Details: " + http.errorToString(httpCode));
  }
  
  http.end();
}

// =====================================================
// URL ENCODE
// =====================================================
String urlEncode(String str) {
  String encoded = "";
  for (int i = 0; i < str.length(); i++) {
    char c = str.charAt(i);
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
