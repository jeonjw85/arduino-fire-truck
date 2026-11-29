// Module test — HW-871 5-channel line sensor
//
// Self-scoring bench test. The robot does not drive: you move the array by hand.
//
// Wiring: VCC=5V, GND=GND, OUT1..OUT5 -> A0..A4
//
// Procedure
//   1. Upload, open the Serial Monitor at 9600.
//   2. Adjust each channel's potentiometer so black and white separate cleanly.
//   3. Slide the array slowly across the printed line.
//   4. The sketch scores every channel as it sees black and white.
//
// PASS criteria
//   * all five channels see black at least once   -> wiring + polarity OK
//   * all five channels see white at least once   -> no stuck channels
//   * bit order is left..right                     -> checked visually below
//
// The sketch prints the raw pin levels and the decoded mask so you can confirm
// the physical order: hold a finger (black) under the LEFTMOST sensor and only
// bit0 should be set.

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/sensors/LineSensor.h"

LineSensor sensor;

const uint8_t kLinePins[5] = {pins::LINE_1, pins::LINE_2, pins::LINE_3,
                              pins::LINE_4, pins::LINE_5};

bool g_seenBlack[5] = {false, false, false, false, false};
bool g_seenWhite[5] = {false, false, false, false, false};
uint32_t g_bootAt = 0;
bool g_reported = false;

void printMask() {
    Serial.print(F("raw["));
    for (uint8_t i = 0; i < 5; ++i) {
        Serial.print(digitalRead(kLinePins[i]) == HIGH ? 'H' : 'L');
    }
    Serial.print(F("]  mask["));
    for (uint8_t i = 0; i < 5; ++i) {
        Serial.print((sensor.mask() & (1u << i)) ? '#' : '.');
    }
    Serial.print(F("]  count="));
    Serial.print(sensor.blackCount());
    Serial.print(F("  pos="));
    Serial.print(sensor.position());
}

void printScore() {
    Serial.println();
    Serial.println(F("---- per-channel coverage (B=black seen, W=white seen) ----"));
    bool pass = true;
    for (uint8_t i = 0; i < 5; ++i) {
        Serial.print(F("ch"));
        Serial.print(i);
        Serial.print(F(": "));
        Serial.print(g_seenBlack[i] ? 'B' : '-');
        Serial.print(g_seenWhite[i] ? 'W' : '-');
        Serial.print(F("  "));
        if (!g_seenBlack[i] || !g_seenWhite[i]) pass = false;
    }
    Serial.println();
    Serial.println(pass ? F("RESULT: PASS")
                        : F("RESULT: INCOMPLETE (slide over line/white)"));
}

void setup() {
    Serial.begin(9600);
    sensor.begin();
    g_bootAt = millis();

    Serial.println(F("LINE ARRAY TEST  (HW-871 5-channel, A0..A4)"));
    Serial.println(F("Slowly slide the array across the black line."));
    Serial.println(F("Cover each sensor with a finger to confirm bit order."));
    Serial.println(F("raw: H/L pin level   mask: '#' black   pos: -200..200"));
}

void loop() {
    sensor.update();

    for (uint8_t i = 0; i < 5; ++i) {
        if (sensor.mask() & (1u << i)) {
            g_seenBlack[i] = true;
        } else {
            g_seenWhite[i] = true;
        }
    }

    printMask();
    Serial.println();

    const uint32_t now = millis();
    const bool settled = (now - g_bootAt) > 1500;

    if (!g_reported && settled) {
        bool allCovered = true;
        for (uint8_t i = 0; i < 5; ++i) {
            if (!g_seenBlack[i] || !g_seenWhite[i]) allCovered = false;
        }
        if (allCovered) {
            printScore();
            g_reported = true;
        }
    }

    // Re-print the summary on demand with 's'.
    if (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == 's') printScore();
        if (c == 'r') {
            for (uint8_t i = 0; i < 5; ++i) {
                g_seenBlack[i] = false;
                g_seenWhite[i] = false;
            }
            g_reported = false;
            Serial.println(F("-- reset --"));
        }
    }

    delay(100);
}
