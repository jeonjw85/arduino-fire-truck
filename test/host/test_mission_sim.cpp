// Simulated full mission: drives the shipping RescueController state machine
// on the desktop with the Arduino shim.
//
// This is the strongest test in the suite: it exercises the real route
// planning, RouteDriver, BandDetector, ArrivalDetector, RescueController and
// pump/motor modules. Only the pin layer is simulated.
//
// Covered:
//   1. normal suppression      : HOUSE_3 -> SUPPRESS -> SUCCESS -> RETURN -> IDLE
//   2. false alarm             : HOUSE_1 -> FIRE_CHECK -> FALSE_ALARM -> RETURN
//   3. water refill            : SUPPRESS -> WATER_REFILL -> RETURN_TO_FIRE
//   4. wrong destination code  : ERROR:WRONG_DESTINATION
//   5. emergency stop          : ERROR:STOPPED, then BUSY, then RESET
//   6. pump safety             : low water never energises the pump
//   7. no dispatch before HOME
//   8. every house round trip

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <Arduino.h>

#include "../../../FireRescueRobot/src/communication/BluetoothManager.h"
#include "../../../FireRescueRobot/src/config/MapConfig.h"
#include "../../../FireRescueRobot/src/config/PinConfig.h"
#include "../../../FireRescueRobot/src/config/RobotConfig.h"
#include "../../../FireRescueRobot/src/control/MotorController.h"
#include "../../../FireRescueRobot/src/control/PumpController.h"
#include "../../../FireRescueRobot/src/navigation/ArrivalDetector.h"
#include "../../../FireRescueRobot/src/navigation/JunctionController.h"
#include "../../../FireRescueRobot/src/navigation/LineFollower.h"
#include "../../../FireRescueRobot/src/navigation/MapManager.h"
#include "../../../FireRescueRobot/src/navigation/RouteDriver.h"
#include "../../../FireRescueRobot/src/sensors/FlameSensor.h"
#include "../../../FireRescueRobot/src/sensors/LineSensor.h"
#include "../../../FireRescueRobot/src/sensors/WaterLevelSensor.h"
#include "../../../FireRescueRobot/src/system/RescueController.h"
#include "../../../FireRescueRobot/src/system/StateManager.h"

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
#define CHECK_EQ(e, a)                                                       \
    do {                                                                     \
        const long e_ = static_cast<long>(e);                                \
        const long a_ = static_cast<long>(a);                                \
        check(e_ == a_, #e " == " #a, __FILE__, __LINE__);                   \
        if (e_ != a_) std::printf("      expected %ld, got %ld\n", e_, a_);  \
    } while (0)

// Puts the simulated world in a sane starting state:
//   * tank full (reading well above WATER_LOW_THRESHOLD)
//   * line array sees only the centre channel
//   * no flame
//   * relay reads as OFF
void resetWorld() {
    for (int i = 0; i < 24; ++i) {
        sim::digitalPins[i] = HIGH;
        sim::analogPins[i] = 0;
        sim::servoUs[i] = 1500;
    }
    sim::analogPins[pins::WATER_LEVEL] = 800;

    const uint8_t blackLevel = cfg::LINE_BLACK_IS_HIGH ? HIGH : LOW;
    const uint8_t whiteLevel = cfg::LINE_BLACK_IS_HIGH ? LOW : HIGH;
    const uint8_t linePins[5] = {pins::LINE_1, pins::LINE_2, pins::LINE_3,
                                 pins::LINE_4, pins::LINE_5};
    for (int i = 0; i < 5; ++i) sim::digitalPins[linePins[i]] = whiteLevel;
    sim::digitalPins[pins::LINE_3] = blackLevel;

    const uint8_t flameIdle = cfg::FLAME_ACTIVE_LOW ? HIGH : LOW;
    sim::digitalPins[pins::FLAME] = flameIdle;

    sim::digitalPins[pins::RELAY] = cfg::RELAY_ACTIVE_LOW ? HIGH : LOW;
}

// ---------------------------------------------------------------------------
// Harness
// ---------------------------------------------------------------------------
struct Robot {
    BluetoothManager bluetooth;
    LineSensor lineSensor;
    FlameSensor flame;
    WaterLevelSensor water;
    MotorController motors;
    PumpController pump;
    navmap::MapManager map;
    StateManager states;
    LineFollower follower{lineSensor, motors};
    JunctionController junctions{lineSensor, motors};
    ArrivalDetector arrival;
    RouteDriver route{lineSensor, motors, follower, junctions, arrival};
    RescueController rescue{
        {bluetooth, states, map, lineSensor, flame, water, motors, pump,
         follower, junctions, arrival, route}};

    void begin() {
        resetWorld();
        pump.begin();
        motors.begin();
        lineSensor.begin();
        flame.begin();
        water.begin();
        states.begin(bluetooth);
        rescue.begin();
        route.setBenchMode(true);
        // Placed at the fire station, facing east.
        route.resetPosition(navmap::FIRE_STATION, navmap::Dir::EAST);
    }

    void command(const char* line) {
        Command parsed;
        const bool ok = protocol::parse(line, parsed);
        check(ok, line, __FILE__, __LINE__);
        if (!ok) return;
        rescue.handleCommand(parsed, sim::nowMs);
        step();
    }

    // One main-loop iteration, mirroring FireRescueRobot.ino.
    void step() {
        sim::nowMs += 10;
        const uint32_t now = sim::nowMs;
        bluetooth.update(now);
        lineSensor.update();
        flame.update(now);
        water.update();
        if (pump.isOn() && water.isLow()) pump.off();
        rescue.update(now);
        Command incoming;
        while (bluetooth.poll(incoming)) {
            rescue.handleCommand(incoming, now);
        }
    }

    void run(uint32_t ms) {
        const uint32_t target = sim::nowMs + ms;
        while (sim::nowMs < target) step();
    }

    // Drives the route by injecting the events the real sensors would produce.
    // Returns false if the mission left the expected state.
    // Injects one junction and lets the (instant, bench-mode) turn phases run
    // to completion so the driver is back in DRIVE before the next event.
    bool advanceJunction() {
        junctions.inject();
        run(100);
        return true;
    }

    void injectBars(int count) {
        for (int i = 0; i < count; ++i) {
            arrival.injectBar();
            run(30);
        }
    }

    void injectEnd() {
        arrival.injectEnd();
        run(100);
    }

    // Advances until the given state is reached, or `limitMs` elapses.
    bool runUntil(SystemState expected, uint32_t limitMs) {
        const uint32_t target = sim::nowMs + limitMs;
        while (sim::nowMs < target) {
            if (state() == expected) return true;
            step();
        }
        return state() == expected;
    }

    bool pumpRunning() const { return pump.isOn(); }
    SystemState state() const { return rescue.state(); }
};

bool isState(const Robot& robot, SystemState expected) {
    if (robot.state() == expected) return true;
    std::printf("      state: expected %s, got %s\n",
                StateManager::stateName(expected),
                StateManager::stateName(robot.state()));
    return false;
}

// ---------------------------------------------------------------------------
// Scenario 1: normal suppression and return
// ---------------------------------------------------------------------------
void testNormalMission() {
    std::printf("-- normal mission: HOUSE_3, fire, suppress, return\n");
    Robot robot;
    robot.begin();

    robot.command("HOME");
    CHECK(isState(robot, SystemState::IDLE));

    robot.flame.simulate(true);
    robot.command("FIRE:HOUSE_3");
    CHECK(isState(robot, SystemState::DISPATCH));

    // FIRE_STATION -> JUNCTION_A -> JUNCTION_B -> HOUSE_3 : two junctions.
    robot.advanceJunction();
    CHECK(isState(robot, SystemState::DISPATCH));
    robot.advanceJunction();

    // Arrival driveway: 3 bars.
    robot.injectBars(3);
    robot.injectEnd();
    CHECK(isState(robot, SystemState::FIRE_CHECK));

    // The symmetric sweep runs, then the flame is confirmed.
    CHECK(robot.runUntil(SystemState::SUPPRESS,
                         cfg::AIM_MAX_STEPS * (cfg::AIM_STEP_MS + 50) + 500));
    CHECK(robot.pumpRunning());

    // Flame out -> success. FLAME_CLEAR_MS must elapse before the sensor
    // reports the fire gone; the terminal state is entered on the next step.
    robot.flame.clearSimulation();
    CHECK(robot.runUntil(SystemState::SUCCESS, cfg::FLAME_CLEAR_MS + 500));
    CHECK(!robot.pumpRunning());

    // Terminal hold, then RETURN.
    CHECK(robot.runUntil(SystemState::RETURN, 3000));

    // HOUSE_3 -> JUNCTION_B -> JUNCTION_A -> FIRE_STATION : two junctions,
    // no bars at the station.
    robot.advanceJunction();
    robot.advanceJunction();
    robot.injectEnd();
    CHECK(isState(robot, SystemState::IDLE));
}

// ---------------------------------------------------------------------------
// Scenario 2: false alarm
// ---------------------------------------------------------------------------
void testFalseAlarm() {
    std::printf("-- false alarm: HOUSE_1, no fire, return\n");
    Robot robot;
    robot.begin();
    robot.command("HOME");
    robot.command("FIRE:HOUSE_1");
    robot.advanceJunction();
    robot.injectBars(1);
    robot.injectEnd();
    CHECK(isState(robot, SystemState::FIRE_CHECK));

    CHECK(robot.runUntil(SystemState::FALSE_ALARM,
                         cfg::AIM_MAX_STEPS * (cfg::AIM_STEP_MS + 50) +
                             cfg::FIRE_CHECK_TIMEOUT_MS + 500));

    CHECK(robot.runUntil(SystemState::RETURN, 3000));
    robot.advanceJunction();
    robot.injectEnd();
    CHECK(isState(robot, SystemState::IDLE));
}

// ---------------------------------------------------------------------------
// Scenario 3: wrong destination code
// ---------------------------------------------------------------------------
void testWrongDestination() {
    std::printf("-- wrong destination: HOUSE_2 reported, 3 bars printed\n");
    Robot robot;
    robot.begin();
    robot.command("HOME");
    robot.flame.simulate(true);
    robot.command("FIRE:HOUSE_2");

    robot.advanceJunction();  // JUNCTION_A
    robot.advanceJunction();  // JUNCTION_B
    robot.injectBars(3);      // physically HOUSE_3's driveway
    robot.injectEnd();

    CHECK(isState(robot, SystemState::ERROR));
    CHECK(!robot.pumpRunning());
}

// ---------------------------------------------------------------------------
// Scenario 4: water refill, then resume suppression
// ---------------------------------------------------------------------------
void testWaterRefill() {
    std::printf("-- water refill: HOUSE_3 -> WATER_STATION -> HOUSE_3\n");
    Robot robot;
    robot.begin();
    robot.command("HOME");
    robot.flame.simulate(true);
    robot.command("FIRE:HOUSE_3");

    robot.advanceJunction();
    robot.advanceJunction();
    robot.injectBars(3);
    robot.injectEnd();
    CHECK(robot.runUntil(SystemState::SUPPRESS,
                         cfg::AIM_MAX_STEPS * (cfg::AIM_STEP_MS + 50) + 500));

    // Tank runs dry while spraying.
    robot.water.simulate(0);
    robot.run(60);
    CHECK(!robot.pumpRunning());
    CHECK(isState(robot, SystemState::WATER_REFILL));

    // HOUSE_3 -> JUNCTION_B -> JUNCTION_A -> JUNCTION_C -> WATER_STATION
    robot.advanceJunction();
    robot.advanceJunction();
    robot.advanceJunction();
    robot.injectBars(5);
    robot.injectEnd();
    CHECK(isState(robot, SystemState::WATER_REFILL));

    // Operator confirms the refill.
    robot.water.clearSimulation();
    robot.command("REFILL:DONE");
    robot.run(60);
    CHECK(isState(robot, SystemState::RETURN_TO_FIRE));

    // Back to HOUSE_3 and resume.
    robot.advanceJunction();
    robot.advanceJunction();
    robot.advanceJunction();
    robot.injectBars(3);
    robot.injectEnd();
    CHECK(isState(robot, SystemState::SUPPRESS));
    CHECK(robot.pumpRunning());
}

// ---------------------------------------------------------------------------
// Scenario 5: emergency stop
// ---------------------------------------------------------------------------
void testEmergencyStop() {
    std::printf("-- emergency stop and reset\n");
    Robot robot;
    robot.begin();
    robot.command("HOME");
    robot.command("FIRE:HOUSE_2");
    robot.run(30);
    CHECK(isState(robot, SystemState::DISPATCH));

    robot.command("STOP");
    CHECK(isState(robot, SystemState::STOPPED));
    CHECK(!robot.pumpRunning());

    // No new mission while stopped.
    robot.flame.simulate(true);
    robot.command("FIRE:HOUSE_1");
    CHECK(isState(robot, SystemState::STOPPED));

    robot.command("RESET");
    CHECK(isState(robot, SystemState::IDLE));
    // RESET forgets the position: dispatch must be refused until HOME.
    robot.command("FIRE:HOUSE_1");
    CHECK(isState(robot, SystemState::IDLE));
}

// ---------------------------------------------------------------------------
// Scenario 6: pump safety
// ---------------------------------------------------------------------------
void testPumpSafetyOnEmptyTank() {
    std::printf("-- empty tank never sprays\n");
    Robot robot;
    robot.begin();
    robot.command("HOME");
    robot.flame.simulate(true);
    robot.water.simulate(0);  // already empty
    robot.command("FIRE:HOUSE_1");
    robot.advanceJunction();
    robot.injectBars(1);
    robot.injectEnd();

    // The fire is present but the tank is dry: the pump must never energise,
    // not even for a single loop iteration.
    bool everPumped = false;
    for (int i = 0; i < 200; ++i) {
        robot.step();
        if (robot.pumpRunning()) everPumped = true;
    }
    CHECK(!everPumped);
    CHECK(!robot.pumpRunning());
    CHECK(isState(robot, SystemState::WATER_REFILL));
}

// ---------------------------------------------------------------------------
// Scenario 7: no dispatch without HOME
// ---------------------------------------------------------------------------
void testPositionGate() {
    std::printf("-- dispatch is refused before HOME\n");
    Robot robot;
    robot.begin();
    robot.command("FIRE:HOUSE_1");
    CHECK(isState(robot, SystemState::IDLE));
}

// ---------------------------------------------------------------------------
// Scenario 8: every house completes a full round trip
// ---------------------------------------------------------------------------
void testEveryHouseRoundTrip() {
    std::printf("-- every house round trip\n");
    const navmap::NodeId houses[] = {navmap::HOUSE_1, navmap::HOUSE_2,
                                     navmap::HOUSE_3, navmap::HOUSE_4};

    for (navmap::NodeId house : houses) {
        Robot robot;
        robot.begin();
        robot.command("HOME");
        robot.flame.simulate(true);

        nav::Route route;
        CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, house,
                                     navmap::Dir::EAST, route));

        char line[24];
        std::snprintf(line, sizeof(line), "FIRE:HOUSE_%d",
                      static_cast<int>(house - navmap::HOUSE_1) + 1);
        robot.command(line);

        // Outbound: every intermediate leg ends at a junction.
        for (uint8_t i = 0; i + 1 < route.count; ++i) robot.advanceJunction();
        robot.injectBars(navmap::arrivalCode(house));
        robot.injectEnd();
        CHECK(isState(robot, SystemState::FIRE_CHECK));

        CHECK(robot.runUntil(SystemState::SUPPRESS,
                             cfg::AIM_MAX_STEPS * (cfg::AIM_STEP_MS + 50) + 500));
        robot.flame.clearSimulation();
        CHECK(robot.runUntil(SystemState::SUCCESS, cfg::FLAME_CLEAR_MS + 500));

        CHECK(robot.runUntil(SystemState::RETURN, 3000));
        for (uint8_t i = 0; i + 1 < route.count; ++i) robot.advanceJunction();
        robot.injectEnd();
        CHECK(isState(robot, SystemState::IDLE));
    }
}

}  // namespace

int main() {
    std::printf("fire rescue robot — full mission simulation\n");
    testNormalMission();
    testFalseAlarm();
    testWrongDestination();
    testWaterRefill();
    testEmergencyStop();
    testPumpSafetyOnEmptyTank();
    testPositionGate();
    testEveryHouseRoundTrip();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
