// GPS check for GY-GPS6MV2 (NEO-6M) on W55RP20-EVB-Pico
// Arduino framework (Earle Philhower arduino-pico core).
//
// Wiring: GPS TX -> GP5 (pin 7), GPS RX -> GP4 (pin 6),
//         GPS VCC -> 3V3 (pin 36), GPS GND -> GND (pin 38).
//         5V on VBUS (pin 40) is also allowed by the module.
//
// Board: select "WIZnet W55RP20-EVB-Pico" if present, otherwise
// "Raspberry Pi Pico". Open Serial Monitor at 115200 baud after upload.
// Raw NMEA sentences will appear at 1 Hz even before a fix.

#include <Arduino.h>

const uint32_t GPS_BAUD = 9600;
const int GPS_TX_PIN = 4;   // GP4 -> GPS RX (optional)
const int GPS_RX_PIN = 5;   // GP5 <- GPS TX (yellow wire)
const int LED_PIN = 19;     // onboard user LED

void setup() {
  pinMode(LED_PIN, OUTPUT);

  Serial.begin(115200);          // USB serial to the computer
  Serial2.setTX(GPS_TX_PIN);     // UART1, header pins 6/7
  Serial2.setRX(GPS_RX_PIN);
  Serial2.begin(GPS_BAUD);       // GPS UART

  delay(1500);                   // give USB serial time to enumerate
  Serial.println();
  Serial.println("GPS check: UART1 GP4/GP5 @ 9600 8N1");
  Serial.println("Raw NMEA follows. No output = check wiring/power.");
}

void loop() {
  while (Serial2.available()) {
    int c = Serial2.read();
    Serial.write(c);
    if (c == '\n') {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));  // blink on data
    }
  }
}
