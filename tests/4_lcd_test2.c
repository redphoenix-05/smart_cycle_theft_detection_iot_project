#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2); // address, cols, rows

void setup() {
  Wire.begin(21, 22);  // SDA, SCL
  lcd.init();           // initialize LCD
  lcd.backlight();      // turn on backlight
  lcd.print("Hello ESP32!");
}

void loop() {
  lcd.setCursor(0, 1);
  lcd.print(millis() / 1000);
  delay(1000);
}
