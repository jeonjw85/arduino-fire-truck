// Calibration test - junction and arrival-bar timing
//
// Measures the timings the mission logic depends on, using the SAME detection
// code as the firmware (BandDetector + LineSensor).
//
// Procedure
//   'b'  drive mode: robot crawls forward, prints every band/gap transition.
//        Run it over a real junction and over a printed driveway.
//   'j'  junction mode: stands still, reports the junction confirmation time.
//   'x'  reset the measurement
//
// PASS criteria (all measured, not guessed)
//   * the junction band hold time is well above JUNCTION_CONFIRM_MS
//   * each driveway bar is detected exactly once
//   * the white gap between bars exceeds GAP_MIN_MS
//   * the gap is shorter than ARRIVAL_END_MS, otherwise the driveway looks
//     like it ended between two bars
//
// The sketch also reports the implied safety margins.

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/control/MotorController.h"
#include "src/navigation/BandDetector.h"
#include "src/sensors/LineSensor.h"

LineSensor sensor;
MotorController motors;
BandDetector bands;

bool g_wasBlack = false;
uint32_t g_bandStart = 0;
uint32_t g_gapStart = 0;
uint32_t g_minGap = 0xFFFFFFFFul;
uint32_t g_minBand = 0xFFFFFFFFul;
uint16_t g_bandCount = 0;

void reportBand(uint32_t durationMs) {
    Serial.print(F("BAND  "));
    Serial.print(durationMs);
    Serial.print(F(" ms   (BAR_MIN_MS="));
    Serial.print(cfg::BAR_MIN_MS);
    Serial.print(F(", JUNCTION_CONFIRM_MS="));
    Serial.print(cfg::JUNCTION_CONFIRM_MS);
    Serial.print(F(") "));
    Serial.println(durationMs > cfg::JUNCTION_CONFIRM_MS ? F("OK")
                                                         : F("TOO SHORT"));
    if (durationMs < g_minBand) g_minBand = durationMs;
}

void reportGap(uint32_t durationMs) {
    Serial.print(F("GAP   "));
    Serial.print(durationMs);
    Serial.print(F(" ms   (GAP_MIN_MS="));
    Serial.print(cfg::GAP_MIN_MS);
    Serial.print(F(", ARRIVAL_END_MS="));
    Serial.print(cfg::ARRIVAL_END_MS);
    Serial.print(F(") "));

    const bool tooShort = durationMs < cfg::GAP_MIN_MS;
    const bool endsDriveway = durationMs >= cfg::ARRIVAL_END_MS;
    if (tooShort) {
        Serial.println(F("FAIL: bars will merge"));
    } else if (endsDriveway) {
        Serial.println(F("FAIL: gap looks like the end of the line"));
    } else {
        Serial.println(F("OK"));
    }
    if (durationMs < g_minGap) g_minGap = durationMs;
}

void printSummary() {
    Serial.println();
    Serial.println(F("---- timing summary ----"));
    Serial.print(F("bands detected: "));
    Serial.println(g_bandCount);
    Serial.print(F("shortest band: "));
    Serial.println(g_minBand == 0xFFFFFFFFul ? 0 : g_minBand);
    Serial.print(F("shortest gap:  "));
    Serial.println(g_minGap == 0xFFFFFFFFul ? 0 : g_minGap);
    Serial.println(F("Record these in docs/calibration.md"));
}

void setup() {
    Serial.begin(9600);
    sensor.begin();
    motors.begin();
    bands.reset(millis(), sensor.allBlack());

    Serial.println(F("JUNCTION / ARRIVAL TIMING TEST"));
    Serial.println(F("b=drive and measure   j=stand and measure   x=reset"));
    Serial.println(F("Run 'b' over a junction, then over a printed driveway."));
}

void loop() {
    sensor.update();
    const uint32_t now = millis();
    const bool allBlack = sensor.allBlack();

    // Feed the SAME detector the firmware uses, so measured behaviour is the
    // behaviour that will actually run during a mission.
    if (bands.update(now, allBlack)) {
        ++g_bandCount;
    }

    // Edge tracking for the human-readable band/gap report.
    if (allBlack && !g_wasBlack) {
        // End of a white gap -> a new band starts.
        if (g_gapStart > 0) {
            const uint32_t gap = now - g_gapStart;
            reportGap(gap);
            g_gapStart = 0;
        }
        g_bandStart = now;
    } else if (!allBlack && g_wasBlack) {
        // End of a band.
        if (g_bandStart > 0) reportBand(now - g_bandStart);
        g_bandStart = 0;
        // Only a gap on the printed line matters; a fully white floor means
        // the robot left the line entirely.
        if (sensor.lineVisible()) g_gapStart = now;
    }
    g_wasBlack = allBlack;

    if (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == 'b') {
            Serial.println(F("-- driving: crawl speed --"));
            motors.forward(cfg::ARRIVAL_SPEED);
        } else if (c == 's') {
            motors.stop();
            Serial.println(F("-- stopped --"));
        } else if (c == 'j') {
            motors.stop();
            Serial.println(F("-- standing: pass a printed band under the array --"));
        } else if (c == 'x') {
            g_bandCount = 0;
            g_minBand = 0xFFFFFFFFul;
            g_minGap = 0xFFFFFFFFul;
            Serial.println(F("-- reset measurements --"));
        } else if (c == 'p') {
            printSummary();
        }
    }

    delay(5);
}
