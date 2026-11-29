// Module test — Bluetooth link (HC-06)
//
// Uses SoftwareSerial on D2/D3 so it can be tested WITHOUT touching the
// hardware serial port the firmware uses. Move the HC-06 lines to D2/D3 for
// this test only.
//
// Wiring for this test
//   HC-06 TXD -> D2        (no divider needed, 3.3 V output is safe)
//   HC-06 RXD -> divider -> D3
//   HC-06 VCC/GND as normal
//
// PASS criteria
//   * the phone can connect at the configured baud rate
//   * every character the phone sends is echoed back with its line ending
//     shown (`\\n` or `\\r\\n`), so the app's terminator is known
//   * the firmware's real status lines arrive intact on the phone
//
// This sketch echoes the exact protocol strings the firmware sends, so the
// phone app can be tested before the robot is ever driven.

#include <Arduino.h>
#include <SoftwareSerial.h>

#include "src/config/RobotConfig.h"

// D2 = Arduino RX <- HC-06 TXD, D3 = Arduino TX -> HC-06 RXD
SoftwareSerial bt(2, 3);

void setup() {
    Serial.begin(9600);
    bt.begin(cfg::SERIAL_BAUD);

    Serial.println(F("BLUETOOTH LINK TEST (HC-06 on D2/D3)"));
    Serial.print(F("baud="));
    Serial.println(cfg::SERIAL_BAUD);
    Serial.println(F("Connect from the phone and type. Line endings are shown."));
    Serial.println(F("Keys: 1=STATUS 2=ACK 3=RESULT 4=ERROR 5=all"));

    bt.println(F("STATUS:IDLE"));
}

void showChar(char c) {
    if (c == '\n') {
        Serial.println(F("<LF>"));
    } else if (c == '\r') {
        Serial.println(F("<CR>"));
    } else if (c >= 32 && c < 127) {
        Serial.print(c);
    } else {
        Serial.print(F("<0x"));
        Serial.print(static_cast<uint8_t>(c), HEX);
        Serial.print(F(">"));
    }
}

void loop() {
    while (bt.available() > 0) {
        const char c = static_cast<char>(bt.read());
        Serial.print(F("RX "));
        showChar(c);
        if (c == '\n') Serial.println();
    }

    if (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        switch (c) {
            case '1': bt.println(F("STATUS:IDLE")); break;
            case '2': bt.println(F("ACK:HOUSE_3")); break;
            case '3': bt.println(F("RESULT:SUCCESS")); break;
            case '4': bt.println(F("ERROR:LINE_LOST")); break;
            case '5':
                bt.println(F("STATUS:DISPATCH"));
                bt.println(F("STATUS:FIRE_CHECK"));
                bt.println(F("STATUS:SUPPRESS"));
                bt.println(F("RESULT:SUCCESS"));
                bt.println(F("STATUS:RETURN"));
                bt.println(F("STATUS:IDLE"));
                break;
            default:
                bt.write(c);  // transparent echo
                break;
        }
    }
}
