// Module test — KY-026 flame sensor (single, D8)
//
// Self-scoring bench test. No flame is required: a lighter at 20-30 cm, or a
// bright IR source, works. An LED "fire" prop is safer for a demo.
//
// PASS criteria
//   * idle reading is NOT active (polarity correct)
//   * present turns on while the source is near the sensor
//   * present clears within FLAME_CLEAR_MS after the source is removed
//
// Watched while running:
//   * no phantom detection in an empty room for 10 s

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/sensors/FlameSensor.h"

FlameSensor flame;

bool g_sawFlame = false;
bool g_sawClear = false;
bool g_falsePositive = false;
bool g_anyDetection = false;
uint32_t g_lastPresentAt = 0;
uint32_t g_quietUntil = 0;

void printState() {
    Serial.print(F("D8="));
    Serial.print(digitalRead(pins::FLAME) ? 'H' : 'L');
    Serial.print(F("  present="));
    Serial.println(flame.present() ? F("YES") : F("no"));
}

void printScore() {
    Serial.println(F("---- flame sensor ----"));
    Serial.print(F("detected:      "));
    Serial.println(g_sawFlame ? F("OK") : F("missing"));
    Serial.print(F("cleared:       "));
    Serial.println(g_sawClear ? F("OK") : F("missing"));
    Serial.print(F("idle false positives: "));
    Serial.println(g_falsePositive ? F("YES -> flip FLAME_ACTIVE_LOW")
                                   : F("none"));

    const bool pass = g_sawFlame && g_sawClear && !g_falsePositive;
    Serial.println(pass ? F("RESULT: PASS") : F("RESULT: INCOMPLETE"));
}

void setup() {
    Serial.begin(9600);
    flame.begin();
    // Ignore the first seconds so the sensor can settle.
    g_quietUntil = millis() + 2000;

    Serial.println(F("FLAME SENSOR TEST  (D8)"));
    Serial.println(F("1) Leave the room quiet for 10 s (false-positive check)"));
    Serial.println(F("2) Bring a lighter near the sensor and hold it"));
    Serial.println(F("3) Remove it and watch present clear"));
    Serial.println(F("Send 's' for the score, 'r' to reset."));
}

void loop() {
    flame.update(millis());
    printState();

    const uint32_t now = millis();

    // Idle false positives are only meaningful before the operator brings
    // any source near the robot.
    if (now > g_quietUntil && !g_anyDetection && flame.present()) {
        g_falsePositive = true;
    }

    if (flame.present()) {
        g_anyDetection = true;
        g_sawFlame = true;
        g_lastPresentAt = now;
    } else if (g_sawFlame &&
               (now - g_lastPresentAt) >= cfg::FLAME_CLEAR_MS) {
        g_sawClear = true;
    }

    if (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == 's') printScore();
        if (c == 'r') {
            g_sawFlame = g_sawClear = false;
            g_falsePositive = false;
            g_anyDetection = false;
            g_quietUntil = millis() + 2000;
            Serial.println(F("-- reset --"));
        }
    }

    delay(100);
}
