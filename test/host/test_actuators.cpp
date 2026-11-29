// Motor and pump unit tests on the host.
//
// These are the two actuators that can damage the machine or the room, so the
// pulse mapping, clamping, inhibit/pause behaviour and relay polarity get their
// own focused tests.
//
// Covered:
//   MotorController  speed -> pulse mapping, clamping, invert flags,
//                    stop/emergencyStop/pause/resume, turn direction
//   PumpController   relay polarity, on duration, max-on timeout,
//                    off() always writes the safe level, force()

#include <cstdio>

#include <Arduino.h>

#include "../../../FireRescueRobot/src/config/PinConfig.h"
#include "../../../FireRescueRobot/src/config/RobotConfig.h"
#include "../../../FireRescueRobot/src/control/MotorController.h"
#include "../../../FireRescueRobot/src/control/PumpController.h"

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

void resetPins() {
    for (int i = 0; i < 24; ++i) {
        sim::digitalPins[i] = HIGH;
        sim::analogPins[i] = 0;
        sim::servoUs[i] = cfg::SERVO_STOP_US;
    }
    sim::nowMs = 1000;
}

// ===========================================================================
// MotorController
// ===========================================================================

void testMotorStopPulse() {
    std::printf("-- MotorController: stop writes the calibrated stop pulse\n");
    resetPins();
    MotorController motors;
    motors.begin();
    motors.stop();

    CHECK_EQ(cfg::SERVO_STOP_US, motors.leftPulseUs());
    CHECK_EQ(cfg::SERVO_STOP_US, motors.rightPulseUs());
    CHECK_EQ(cfg::SERVO_STOP_US, sim::servoUs[pins::SERVO_LEFT]);
    CHECK_EQ(cfg::SERVO_STOP_US, sim::servoUs[pins::SERVO_RIGHT]);
}

void testMotorFullForwardAndReverse() {
    std::printf("-- MotorController: full forward and reverse\n");
    resetPins();
    MotorController motors;
    motors.begin();

    motors.forward(100);
    const uint16_t expectedForward =
        cfg::SERVO_STOP_US + cfg::SERVO_SPAN_US;
    if (!cfg::SERVO_LEFT_INVERT) {
        CHECK_EQ(expectedForward, motors.leftPulseUs());
    } else {
        CHECK_EQ(cfg::SERVO_STOP_US - cfg::SERVO_SPAN_US,
                 motors.leftPulseUs());
    }
    // The right servo is mounted mirrored on this chassis.
    if (!cfg::SERVO_RIGHT_INVERT) {
        CHECK_EQ(expectedForward, motors.rightPulseUs());
    } else {
        CHECK_EQ(cfg::SERVO_STOP_US - cfg::SERVO_SPAN_US,
                 motors.rightPulseUs());
    }

    motors.backward(100);
    if (!cfg::SERVO_LEFT_INVERT) {
        CHECK_EQ(cfg::SERVO_STOP_US - cfg::SERVO_SPAN_US,
                 motors.leftPulseUs());
    } else {
        CHECK_EQ(expectedForward, motors.leftPulseUs());
    }
    if (!cfg::SERVO_RIGHT_INVERT) {
        CHECK_EQ(cfg::SERVO_STOP_US - cfg::SERVO_SPAN_US,
                 motors.rightPulseUs());
    } else {
        CHECK_EQ(expectedForward, motors.rightPulseUs());
    }

    // Symmetry: forward speeds of both wheels must have the same sign effect.
    motors.forward(50);
    CHECK_EQ(motors.leftSpeed(), motors.rightSpeed());
}

void testMotorClamping() {
    std::printf("-- MotorController: pulse stays inside the servo range\n");
    resetPins();
    MotorController motors;
    motors.begin();

    // Extreme speeds that would overflow the safe pulse window.
    motors.setSpeeds(1000, -1000);
    CHECK(motors.leftPulseUs() <= cfg::SERVO_MAX_US);
    CHECK(motors.leftPulseUs() >= cfg::SERVO_MIN_US);
    CHECK(motors.rightPulseUs() <= cfg::SERVO_MAX_US);
    CHECK(motors.rightPulseUs() >= cfg::SERVO_MIN_US);

    // Speeds themselves are clamped to -100..100.
    CHECK_EQ(100, motors.leftSpeed());
    CHECK_EQ(-100, motors.rightSpeed());
}

void testMotorTurnDirections() {
    std::printf("-- MotorController: in-place turns are opposite\n");
    resetPins();
    MotorController motors;
    motors.begin();

    motors.turnRight(60);
    CHECK_EQ(60, motors.leftSpeed());
    CHECK_EQ(-60, motors.rightSpeed());

    motors.turnLeft(60);
    CHECK_EQ(-60, motors.leftSpeed());
    CHECK_EQ(60, motors.rightSpeed());
}

void testMotorEmergencyStopLatches() {
    std::printf("-- MotorController: emergency stop latches\n");
    resetPins();
    MotorController motors;
    motors.begin();

    motors.emergencyStop();
    CHECK(motors.isInhibited());
    CHECK_EQ(0, motors.leftSpeed());

    // Commands are ignored while latched.
    motors.forward(80);
    CHECK_EQ(0, motors.leftSpeed());
    CHECK_EQ(cfg::SERVO_STOP_US, motors.leftPulseUs());

    // Clearing the latch allows normal control again.
    motors.clearInhibit();
    motors.forward(80);
    CHECK_EQ(80, motors.leftSpeed());
}

void testMotorPauseKeepsCommand() {
    std::printf("-- MotorController: pause stops, resume restores\n");
    resetPins();
    MotorController motors;
    motors.begin();

    motors.forward(70);
    motors.pause();
    CHECK(motors.isPaused());
    CHECK_EQ(cfg::SERVO_STOP_US, motors.leftPulseUs());

    // Commands issued while paused must not move the wheels.
    motors.forward(90);
    CHECK_EQ(cfg::SERVO_STOP_US, motors.leftPulseUs());

    motors.resume();
    CHECK(!motors.isPaused());
    CHECK_EQ(90, motors.leftSpeed());
    CHECK_EQ(90, motors.rightSpeed());
}

// ===========================================================================
// PumpController
// ===========================================================================

// The single most important actuator test: the pump must be OFF at boot.
void testPumpSafeAtBoot() {
    std::printf("-- PumpController: relay is OFF at boot\n");
    resetPins();
    PumpController pump;
    pump.begin();

    CHECK(!pump.isOn());
    const uint8_t offLevel = cfg::RELAY_ACTIVE_LOW ? HIGH : LOW;
    CHECK_EQ(offLevel, pump.relayPinLevel());
    CHECK_EQ(offLevel, sim::digitalPins[pins::RELAY]);
}

void testPumpPolarity() {
    std::printf("-- PumpController: relay polarity honoured\n");
    resetPins();
    PumpController pump;
    pump.begin();

    const uint8_t onLevel = cfg::RELAY_ACTIVE_LOW ? LOW : HIGH;
    const uint8_t offLevel = cfg::RELAY_ACTIVE_LOW ? HIGH : LOW;

    pump.on(sim::nowMs);
    CHECK(pump.isOn());
    CHECK_EQ(onLevel, pump.relayPinLevel());

    pump.off();
    CHECK(!pump.isOn());
    CHECK_EQ(offLevel, pump.relayPinLevel());
}

void testPumpDuration() {
    std::printf("-- PumpController: on duration and max-on timeout\n");
    resetPins();
    PumpController pump;
    pump.begin();

    pump.on(sim::nowMs);
    CHECK_EQ(0, pump.onDuration(sim::nowMs));

    sim::nowMs += 1000;
    CHECK_EQ(1000, pump.onDuration(sim::nowMs));
    CHECK(!pump.exceededMaxOn(sim::nowMs));

    sim::nowMs += cfg::PUMP_MAX_ON_MS;
    CHECK(pump.exceededMaxOn(sim::nowMs));

    pump.off();
    CHECK_EQ(0, pump.onDuration(sim::nowMs));
    CHECK(!pump.exceededMaxOn(sim::nowMs));
}

// off() must write the safe level even when already off: a gitch during reset
// must not be able to leave the relay energised.
void testPumpOffAlwaysWritesSafeLevel() {
    std::printf("-- PumpController: off() re-asserts the safe level\n");
    resetPins();
    PumpController pump;
    pump.begin();

    const uint8_t offLevel = cfg::RELAY_ACTIVE_LOW ? HIGH : LOW;

    // Force the pin to the dangerous level to simulate a glitch.
    sim::digitalPins[pins::RELAY] = cfg::RELAY_ACTIVE_LOW ? LOW : HIGH;
    pump.off();
    CHECK_EQ(offLevel, sim::digitalPins[pins::RELAY]);

    // Calling off() twice must be harmless.
    pump.off();
    pump.off();
    CHECK_EQ(offLevel, sim::digitalPins[pins::RELAY]);
}

void testPumpRepeatedOnIsIdempotent() {
    std::printf("-- PumpController: repeated on() keeps the original timer\n");
    resetPins();
    PumpController pump;
    pump.begin();

    pump.on(sim::nowMs);
    const uint32_t firstStart = pump.onSince();
    sim::nowMs += 500;
    pump.on(sim::nowMs);  // must not restart the timer
    CHECK_EQ(firstStart, pump.onSince());
    CHECK_EQ(500, pump.onDuration(sim::nowMs));
}

void testPumpForce() {
    std::printf("-- PumpController: force() for calibration sketches\n");
    resetPins();
    PumpController pump;
    pump.begin();

    const uint8_t onLevel = cfg::RELAY_ACTIVE_LOW ? LOW : HIGH;
    const uint8_t offLevel = cfg::RELAY_ACTIVE_LOW ? HIGH : LOW;

    pump.force(true);
    CHECK_EQ(onLevel, pump.relayPinLevel());
    CHECK(pump.isOn());

    pump.force(false);
    CHECK_EQ(offLevel, pump.relayPinLevel());
    CHECK(!pump.isOn());
}

}  // namespace

int main() {
    std::printf("fire rescue robot — actuator unit tests\n");

    testMotorStopPulse();
    testMotorFullForwardAndReverse();
    testMotorClamping();
    testMotorTurnDirections();
    testMotorEmergencyStopLatches();
    testMotorPauseKeepsCommand();

    testPumpSafeAtBoot();
    testPumpPolarity();
    testPumpDuration();
    testPumpOffAlwaysWritesSafeLevel();
    testPumpRepeatedOnIsIdempotent();
    testPumpForce();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
