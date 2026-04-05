/*
 * =====================================================
 * Basic ESP32 Telegram Test
 * =====================================================
 * Simple code to test Telegram messaging via WiFi
 * Sends a message every 10 seconds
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
// TIMING
// =====================================================
#define MESSAGE_INTERVAL_MS 10000  // 10 seconds

// =====================================================
// GLOBAL VARIABLES
// =====================================================
unsigned long lastMessageTime = 0;
int messageCount = 0;
bool wifiConnected = false;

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
  delay(1000);
  
  Serial.println("\n==========================================");
  Serial.println("    ESP32 Telegram Test - Basic Version   ");
  Serial.println("==========================================\n");
  
  // Connect to WiFi
  connectWiFi();
  
  // Send startup message
  if (wifiConnected) {
    sendTelegramMessage("🤖 ESP32 Online!\n✅ Telegram test started\n📤 Sending messages every 10 seconds");
  }
  
  Serial.println("\n[READY] System initialized");
  Serial.println("Sending messages every 10 seconds...\n");
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  unsigned long currentTime = millis();
  
  // Check WiFi connection
  if (WiFi.status() != WL_CONNECTED) {
    wifiConnected = false;
    Serial.println("[WiFi] Connection lost, reconnecting...");
    connectWiFi();
  } else {
    wifiConnected = true;
  }
  
  // Send message every 10 seconds
  if (wifiConnected && (currentTime - lastMessageTime >= MESSAGE_INTERVAL_MS)) {
    messageCount++;
    
    String message = "📨 Message #" + String(messageCount) + "\n";
    message += "⏰ Uptime: " + String(currentTime / 1000) + " seconds\n";
    message += "📡 WiFi Signal: " + String(WiFi.RSSI()) + " dBm\n";
    message += "✅ ESP32 is working!";
    
    sendTelegramMessage(message);
    
    lastMessageTime = currentTime;
  }
  
  delay(100);  // Small delay to prevent watchdog issues
}

// =====================================================
// CONNECT TO WIFI
// =====================================================
void connectWiFi() {
  Serial.println("\n========== WiFi Connection ==========");
  Serial.println("[WiFi] SSID: " + String(WIFI_SSID));
  Serial.println("[WiFi] Starting connection...");
  
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  int attempts = 0;
  Serial.print("[WiFi] Connecting");
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
    
    if (attempts % 5 == 0) {
      Serial.println();
      Serial.print("[WiFi] Status: " + String(WiFi.status()) + " ");
    }
  }
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println("[WiFi] ✅ Connected successfully!");
    Serial.println("[WiFi] IP Address: " + WiFi.localIP().toString());
    Serial.println("[WiFi] Gateway: " + WiFi.gatewayIP().toString());
    Serial.println("[WiFi] DNS: " + WiFi.dnsIP().toString());
    Serial.println("[WiFi] Signal Strength: " + String(WiFi.RSSI()) + " dBm");
    
    // FIX: Wait for network stack to fully stabilize
    Serial.println("[WiFi] Waiting for network stack to stabilize...");
    delay(2000);  // 2 second stabilization delay
    
    // FIX: Pre-resolve DNS to populate cache
    Serial.println("[WiFi] Pre-resolving Telegram API DNS...");
    IPAddress telegramIP;
    if (WiFi.hostByName("api.telegram.org", telegramIP)) {
      Serial.println("[WiFi] ✅ DNS resolved: " + telegramIP.toString());
    } else {
      Serial.println("[WiFi] ⚠️ DNS pre-resolve failed (will retry on demand)");
    }
    
    Serial.println("====================================\n");
  } else {
    wifiConnected = false;
    Serial.println("[WiFi] ❌ Connection failed!");
    Serial.println("[WiFi] Final status: " + String(WiFi.status()));
    Serial.println("====================================\n");
  }
}

// =====================================================
// SEND TELEGRAM MESSAGE (WITH RETRY LOGIC)
// =====================================================
void sendTelegramMessage(String message) {
  if (!wifiConnected) {
    Serial.println("[Telegram] Cannot send - WiFi not connected");
    return;
  }
  
  Serial.println("\n[Telegram] Preparing to send message #" + String(messageCount) + "...");
  
  // Retry up to 3 times if initial attempts fail
  int maxRetries = 3;
  int retryDelay = 1000;  // 1 second between retries
  
  for (int attempt = 1; attempt <= maxRetries; attempt++) {
    if (attempt > 1) {
      Serial.println("[Telegram] Retry attempt " + String(attempt) + "/" + String(maxRetries));
      delay(retryDelay);
    }
    
    // Use WiFiClientSecure for HTTPS
    WiFiClientSecure client;
    client.setInsecure();  // Skip SSL certificate validation (standard for ESP32)
    client.setTimeout(15);  // 15 second timeout for SSL handshake
    
    HTTPClient http;
    http.setTimeout(15000);  // 15 second timeout
    
    String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + 
                 "/sendMessage?chat_id=" + String(TELEGRAM_CHAT_ID) + 
                 "&text=" + urlEncode(message);
    
    Serial.println("[Telegram] Connecting to Telegram API... (attempt " + String(attempt) + ")");
    
    // Begin with secure client
    if (!http.begin(client, url)) {
      Serial.println("[Telegram] ❌ Failed to begin HTTPS connection!");
      if (attempt < maxRetries) continue;
      return;
    }
    
    Serial.println("[Telegram] Sending GET request...");
    int httpCode = http.GET();
    
    Serial.println("[Telegram] Response code: " + String(httpCode));
    
    if (httpCode > 0) {
      if (httpCode == HTTP_CODE_OK || httpCode == 200) {
        String response = http.getString();
        Serial.println("[Telegram] ✅ Message sent successfully!");
        Serial.println("[Telegram] Response: " + response.substring(0, min(100, (int)response.length())));
        http.end();
        return;  // SUCCESS - exit function
      } else {
        Serial.println("[Telegram] ⚠️ Unexpected response code: " + String(httpCode));
        String response = http.getString();
        Serial.println("[Telegram] Response: " + response);
        http.end();
        if (attempt < maxRetries) continue;
        return;
      }
    } else {
      Serial.println("[Telegram] ❌ HTTP Error: " + String(httpCode));
      Serial.println("[Telegram] Error details: " + http.errorToString(httpCode));
      
      // Error diagnosis
      if (httpCode == -1) {
        Serial.println("[Telegram] Connection refused - Likely causes:");
        Serial.println("  • Network stack not fully ready (first messages often fail)");
        Serial.println("  • SSL/TLS handshake timeout");
        Serial.println("  • DNS lookup delay");
        Serial.println("[Telegram] WiFi Status: " + String(WiFi.status() == WL_CONNECTED ? "Connected" : "Disconnected"));
        Serial.println("[Telegram] Signal: " + String(WiFi.RSSI()) + " dBm");
      }
      
      http.end();
      
      // Continue to retry if not last attempt
      if (attempt < maxRetries) {
        Serial.println("[Telegram] Will retry in " + String(retryDelay) + "ms...");
        continue;
      }
    }
  }
  
  Serial.println("[Telegram] ❌ All retry attempts failed");
  Serial.println();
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
