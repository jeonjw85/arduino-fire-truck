// Module test — water level sensor (A5, hysteresis check)
//
// Self-scoring bench test. The sensor must be in the tank and the pump
// DISCONNECTED from its battery for this test.
//
// PASS criteria
//   * the ADC value changes clearly between dry and submerged
//   * isLow() turns on below the threshold and only off above threshold+hysteresis
//   * no chatter: 10 slow transitions produce 10 clean flips, not dozens
//
// The sketch records the min/max ADC seen so you can choose WATER_LOW_THRESHOLD.

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/sensors/WaterLevelSensor.h"

WaterLevelSensor water;

uint16_t g_minRaw = 1023;
uint16_t g_maxRaw = 0;
uint16_t g_lastRaw = 0;
bool g_lastLow = false;
uint32_t g_flips = 0;
uint32_t g_lastFlipAt = 0;
bool g_sawLow = false;
bool g_sawHigh = false;

void report() {
    Serial.print(F("raw="));
    Serial.print(water.raw());
    Serial.print(F("  low="));
    Serial.print(water.isLow() ? F("YES") : F("no"));
    Serial.print(F("  min="));
    Serial.print(g_minRaw);
    Serial.print(F(" max="));
    Serial.print(g_maxRaw);
    Serial.print(F(" flips="));
    Serial.println(g_flips);
}

void printScore() {
    Serial.println();
    Serial.println(F("---- water sensor score ----"));

    const uint16_t span =
        g_maxRaw > g_minRaw ? static_cast<uint16_t>(g_maxRaw - g_minRaw) : 0;

    Serial.print(F("dry/wet span = "));
    Serial.print(span);
    Serial.println(span > 150 ? F("  OK") : F("  TOO SMALL -> check wiring"));

    Serial.print(F("saw low state:  "));
    Serial.println(g_sawLow ? F("yes") : F("no"));
    Serial.print(F("saw high state: "));
    Serial.println(g_sawHigh ? F("yes") : F("no"));

    Serial.print(F("threshold flips: "));
    Serial.print(g_flips);
    Serial.println(g_flips <= 12 ? F("  OK (no chatter)")
                                 : F("  TOO MANY -> increase hysteresis"));

    Serial.print(F("suggest WATER_LOW_THRESHOLD ~ "));
    Serial.println(static_cast<uint16_t>((g_minRaw + g_maxRaw) / 2));

    const bool pass = span > 150 && g_sawLow && g_sawHigh && g_flips <= 12;
    Serial.println(pass ? F("RESULT: PASS") : F("RESULT: INCOMPLETE"));
}

void setup() {
    Serial.begin(9600);
    water.begin();
    g_lastLow = water.isLow();

    Serial.println(F("WATER LEVEL TEST  (A5)  pump battery DISCONNECTED"));
    Serial.println(F("1) Note the reading in air"));
    Serial.println(F("2) Submerge the sensor and note the reading"));
    Serial.println(F("3) Move it slowly in and out of the water several times"));
    Serial.println(F("Send 's' for the score, 'r' to reset."));
}

void loop() {
    water.update();

    if (water.raw() < g_minRaw) g_minRaw = water.raw();
    if (water.raw() > g_maxRaw) g_maxRaw = water.raw();

    if (water.isLow()) g_sawLow = true;
    if (!water.isLow()) g_sawHigh = true;

    // Count state changes. A clean test should give one flip per crossing.
    if (water.isLow() != g_lastLow) {
        g_lastLow = water.isLow();
        ++g_flips;
        g_lastFlipAt = millis();
    }

    if (water.raw() != g_lastRaw) {
        g_lastRaw = water.raw();
        report();
    }

    if (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == 's') printScore();
        if (c == 'r') {
            g_flips = 0;
            g_sawLow = g_sawHigh = false;
            g_minRaw = 1023;
            g_maxRaw = 0;
            Serial.println(F("-- reset --"));
        }
    }

    delay(100);
}
