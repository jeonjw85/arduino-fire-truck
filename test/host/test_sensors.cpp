// Sensor-level unit tests on the host.
//
// Every sensor module is compiled with the small Arduino shim in
// test/host/shim, and its pins are driven directly. This covers the logic that
// is easy to get wrong and hard to reproduce by hand on the bench:
//
//   LineSensor        polarity, mask, weighted position, simulation override
//   FlameSensor       debounce, confirmation delay, clear delay, direction
//   WaterLevelSensor  hysteresis (chatter around the threshold)
//
// The sketches in tools/01..06 are the physical counterparts (polarity, wiring,
// timing, thresholds). This file is the logic counterpart.

#include <cstdio>
#include <cstring>

#include <Arduino.h>

#include "../../../FireRescueRobot/src/config/PinConfig.h"
#include "../../../FireRescueRobot/src/config/RobotConfig.h"
#include "../../../FireRescueRobot/src/sensors/FlameSensor.h"
#include "../../../FireRescueRobot/src/sensors/LineSensor.h"
#include "../../../FireRescueRobot/src/sensors/WaterLevelSensor.h"

// ---- shim storage --------------------------------------------------------
namespace sim {
uint32_t nowMs = 1000;
uint8_t digitalPins[24];
uint16_t analogPins[24];
uint16_t servoUs[24];
uint8_t relayPin = 255;
}  // namespace sim
SimSerial Serial;

namespace {

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const char* expression, const char* file, int line) {
    ++g_checks;
    if (condition) return;
    ++g_failures;
    std::printf("FAIL %s:%d  %s\n", file, line, expression);
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)
#define CHECK_EQ(e, a)                                                      \
    do {                                                                    \
        const long e_ = static_cast<long>(e);                               \
        const long a_ = static_cast<long>(a);                               \
        check(e_ == a_, #e " == " #a, __FILE__, __LINE__);                  \
        if (e_ != a_) std::printf("      expected %ld, got %ld\n", e_, a_); \
    } while (0)

const uint8_t kLinePins[5] = {pins::LINE_1, pins::LINE_2, pins::LINE_3,
                              pins::LINE_4, pins::LINE_5};

const uint8_t kBlackLevel = cfg::LINE_BLACK_IS_HIGH ? HIGH : LOW;
const uint8_t kWhiteLevel = cfg::LINE_BLACK_IS_HIGH ? LOW : HIGH;

void resetPins() {
    for (int i = 0; i < 24; ++i) {
        sim::digitalPins[i] = HIGH;
        sim::analogPins[i] = 0;
        sim::servoUs[i] = cfg::SERVO_STOP_US;
    }
    for (int i = 0; i < 5; ++i) sim::digitalPins[kLinePins[i]] = kWhiteLevel;
    sim::digitalPins[pins::FLAME] = cfg::FLAME_ACTIVE_LOW ? HIGH : LOW;
}

void setLineMask(uint8_t mask) {
    for (int i = 0; i < 5; ++i) {
        sim::digitalPins[kLinePins[i]] = (mask & (1u << i)) ? kBlackLevel
                                                           : kWhiteLevel;
    }
}

// ===========================================================================
// LineSensor
// ===========================================================================

void testLineAllWhite() {
    std::printf("-- LineSensor: all white\n");
    resetPins();
    setLineMask(0x00);
    LineSensor sensor;
    sensor.begin();
    sensor.update();

    CHECK_EQ(0, sensor.mask());
    CHECK(!sensor.lineVisible());
    CHECK(!sensor.allBlack());
    CHECK(!sensor.centerBlack());
    CHECK_EQ(0, sensor.blackCount());
    CHECK_EQ(0, sensor.position());
}

void testLineAllBlack() {
    std::printf("-- LineSensor: all black\n");
    resetPins();
    setLineMask(0x1F);
    LineSensor sensor;
    sensor.begin();
    sensor.update();

    CHECK_EQ(0x1F, sensor.mask());
    CHECK(sensor.allBlack());
    CHECK(sensor.lineVisible());
    CHECK_EQ(5, sensor.blackCount());
    CHECK_EQ(0, sensor.position());  // symmetric: centre of the array
}

void testLineCentre() {
    std::printf("-- LineSensor: centre channel only\n");
    resetPins();
    setLineMask(0x04);
    LineSensor sensor;
    sensor.begin();
    sensor.update();

    CHECK_EQ(0x04, sensor.mask());
    CHECK(sensor.centerBlack());
    CHECK(!sensor.allBlack());
    CHECK_EQ(1, sensor.blackCount());
    CHECK_EQ(0, sensor.position());
}

void testLinePositionSign() {
    std::printf("-- LineSensor: position sign and magnitude\n");
    resetPins();
    LineSensor sensor;
    sensor.begin();

    setLineMask(0x01);  // leftmost
    sensor.update();
    CHECK_EQ(-200, sensor.position());

    setLineMask(0x02);
    sensor.update();
    CHECK_EQ(-100, sensor.position());

    setLineMask(0x08);
    sensor.update();
    CHECK_EQ(100, sensor.position());

    setLineMask(0x10);  // rightmost
    sensor.update();
    CHECK_EQ(200, sensor.position());
}

void testLinePositionAveraging() {
    std::printf("-- LineSensor: multi-channel averaging\n");
    resetPins();
    LineSensor sensor;
    sensor.begin();

    // Left two channels: mean of -200 and -100.
    setLineMask(0x03);
    sensor.update();
    CHECK_EQ(-150, sensor.position());

    // Right two channels: mean of +100 and +200.
    setLineMask(0x18);
    sensor.update();
    CHECK_EQ(150, sensor.position());

    // Centre three channels: mean of -100, 0, +100.
    setLineMask(0x0E);
    sensor.update();
    CHECK_EQ(0, sensor.position());
    CHECK_EQ(3, sensor.blackCount());
    CHECK(!sensor.allBlack());
}

// The simulation override is what makes the bench rehearsal possible, so it
// must take priority over the pins and be releasable.
void testLineSimulationOverride() {
    std::printf("-- LineSensor: simulation override\n");
    resetPins();
    setLineMask(0x04);
    LineSensor sensor;
    sensor.begin();
    sensor.update();
    CHECK_EQ(0x04, sensor.mask());
    CHECK(!sensor.simulated());

    sensor.setSimulatedMask(0x1F);
    CHECK(sensor.simulated());
    CHECK_EQ(0x1F, sensor.mask());
    CHECK(sensor.allBlack());

    // The pins still read the old value, so this proves the override wins.
    sensor.update();
    CHECK_EQ(0x1F, sensor.mask());

    sensor.setSimulatedMask(LineSensor::SIM_NONE);
    CHECK(!sensor.simulated());
    sensor.update();
    CHECK_EQ(0x04, sensor.mask());
}

// ===========================================================================
// FlameSensor
// ===========================================================================

void setFlameRaw(bool active) {
    const uint8_t detected = cfg::FLAME_ACTIVE_LOW ? LOW : HIGH;
    const uint8_t idle = cfg::FLAME_ACTIVE_LOW ? HIGH : LOW;
    sim::digitalPins[pins::FLAME] = active ? detected : idle;
}

void testFlameNoFire() {
    std::printf("-- FlameSensor: no flame\n");
    resetPins();
    FlameSensor sensor;
    sensor.begin();
    for (int i = 0; i < 30; ++i) {
        sensor.update(sim::nowMs);
        sim::nowMs += 20;
    }
    CHECK(!sensor.present());
}

// A short flicker (lighter, reflected sunlight) must not count as a fire.
void testFlameRejectsShortFlicker() {
    std::printf("-- FlameSensor: short flicker is rejected\n");
    resetPins();
    FlameSensor sensor;
    sensor.begin();

    setFlameRaw(true);
    sim::nowMs += 10;
    sensor.update(sim::nowMs);
    // Less than FLAME_CONFIRM_MS has elapsed.
    CHECK(!sensor.present());

    setFlameRaw(false);
    sim::nowMs += 10;
    sensor.update(sim::nowMs);
    CHECK(!sensor.present());
}

void testFlameConfirmDelay() {
    std::printf("-- FlameSensor: confirmation delay honoured\n");
    resetPins();
    FlameSensor sensor;
    sensor.begin();

    setFlameRaw(true);

    // The sensor is polled continuously; the confirmation window is measured
    // from the first sample that saw the flame.
    sensor.update(sim::nowMs);
    const uint32_t start = sim::nowMs;
    CHECK(!sensor.present());

    // Just before the confirmation window closes.
    sim::nowMs = start + cfg::FLAME_CONFIRM_MS - 10;
    sensor.update(sim::nowMs);
    CHECK(!sensor.present());

    // Just after.
    sim::nowMs = start + cfg::FLAME_CONFIRM_MS + 10;
    sensor.update(sim::nowMs);
    CHECK(sensor.present());
}

void testFlameClearDelay() {
    std::printf("-- FlameSensor: clear delay and re-detect\n");
    resetPins();
    sim::nowMs = 1000;
    FlameSensor sensor;
    sensor.begin();

    setFlameRaw(true);
    sensor.update(sim::nowMs);
    sim::nowMs += cfg::FLAME_CONFIRM_MS + 20;
    sensor.update(sim::nowMs);
    CHECK(sensor.present());

    // Flame removed, but not yet for long enough.
    setFlameRaw(false);
    sim::nowMs += 10;
    sensor.update(sim::nowMs);
    CHECK(sensor.present());

    sim::nowMs += cfg::FLAME_CLEAR_MS - 20;
    sensor.update(sim::nowMs);
    CHECK(sensor.present());

    sim::nowMs += 60;
    sensor.update(sim::nowMs);
    CHECK(!sensor.present());
}

void testFlameSimulation() {
    std::printf("-- FlameSensor: simulation\n");
    resetPins();
    FlameSensor sensor;
    sensor.begin();

    sensor.simulate(true);
    sensor.update(sim::nowMs);
    CHECK(sensor.present());

    sensor.simulate(false);
    sensor.update(sim::nowMs);
    CHECK(!sensor.present());

    // clearSimulation() returns control to the (idle) real pin.
    sensor.clearSimulation();
    sensor.update(sim::nowMs);
    CHECK(!sensor.present());
}

// ===========================================================================
// WaterLevelSensor
// ===========================================================================

void setWater(uint16_t raw) { sim::analogPins[pins::WATER_LEVEL] = raw; }

void testWaterThreshold() {
    std::printf("-- WaterLevelSensor: threshold\n");
    resetPins();
    WaterLevelSensor sensor;
    sensor.begin();

    setWater(cfg::WATER_LOW_THRESHOLD + 100);
    sensor.update();
    CHECK(!sensor.isLow());
    CHECK_EQ(cfg::WATER_LOW_THRESHOLD + 100, sensor.raw());

    setWater(cfg::WATER_LOW_THRESHOLD - 1);
    sensor.update();
    CHECK(sensor.isLow());
}

// Critical: water sloshing around the threshold must not make the pump chatter.
void testWaterHysteresis() {
    std::printf("-- WaterLevelSensor: hysteresis prevents chatter\n");
    resetPins();
    WaterLevelSensor sensor;
    sensor.begin();

    const uint16_t threshold = cfg::WATER_LOW_THRESHOLD;
    const uint16_t release = threshold + cfg::WATER_HYSTERESIS;

    setWater(threshold + 100);
    sensor.update();
    CHECK(!sensor.isLow());

    // Fall just below the threshold -> low.
    setWater(threshold - 5);
    sensor.update();
    CHECK(sensor.isLow());

    // Rise just above the threshold but below the release point: stay low.
    setWater(threshold + 5);
    sensor.update();
    CHECK(sensor.isLow());

    // Still below the release point.
    setWater(release - 5);
    sensor.update();
    CHECK(sensor.isLow());

    // Cross the release point: low clears.
    setWater(release + 5);
    sensor.update();
    CHECK(!sensor.isLow());

    // And back down: low again.
    setWater(threshold - 5);
    sensor.update();
    CHECK(sensor.isLow());
}

void testWaterSimulation() {
    std::printf("-- WaterLevelSensor: simulation and clear\n");
    resetPins();
    const uint16_t full = static_cast<uint16_t>(
        cfg::WATER_LOW_THRESHOLD + cfg::WATER_HYSTERESIS + 10);
    sim::analogPins[pins::WATER_LEVEL] = full;
    WaterLevelSensor sensor;
    sensor.begin();
    CHECK(!sensor.isLow());

    sensor.simulate(0);
    CHECK(sensor.isLow());
    CHECK_EQ(0, sensor.raw());

    sensor.clearSimulation();
    CHECK(!sensor.isLow());
    CHECK_EQ(full, sensor.raw());
}

}  // namespace

int main() {
    std::printf("fire rescue robot — sensor unit tests\n");

    testLineAllWhite();
    testLineAllBlack();
    testLineCentre();
    testLinePositionSign();
    testLinePositionAveraging();
    testLineSimulationOverride();

    testFlameNoFire();
    testFlameRejectsShortFlicker();
    testFlameConfirmDelay();
    testFlameClearDelay();
    testFlameSimulation();

    testWaterThreshold();
    testWaterHysteresis();
    testWaterSimulation();



    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
