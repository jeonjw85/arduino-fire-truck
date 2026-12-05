// 불찾는늑구 (Fire Rescue Robot)
// Target: NEOKA V2 / Arduino Uno (arduino:avr:uno)
//
// This file only wires the modules together and runs the non-blocking loop.
// All behaviour lives in src/.
//
// IMPORTANT: D0/D1 are the hardware serial port shared with USB. Disconnect
// the HC-06 TXD from D0 before uploading, then reconnect it.

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/config/MapConfig.h"

#include "src/communication/BluetoothManager.h"

#include "src/sensors/LineSensor.h"
#include "src/sensors/FlameSensor.h"
#include "src/sensors/WaterLevelSensor.h"

#include "src/control/MotorController.h"
#include "src/control/PumpController.h"

#include "src/navigation/MapManager.h"
#include "src/navigation/PathPlanner.h"
#include "src/navigation/LineFollower.h"
#include "src/navigation/JunctionController.h"
#include "src/navigation/ArrivalDetector.h"
#include "src/navigation/RouteDriver.h"

#include "src/system/StateManager.h"
#include "src/system/RescueController.h"

namespace {

// ---------------------------------------------------------------------------
// Module instances (no global state inside the modules themselves)
// ---------------------------------------------------------------------------
BluetoothManager g_bluetooth;
LineSensor g_lineSensor;
FlameSensor g_flame;
WaterLevelSensor g_water;

MotorController g_motors;
PumpController g_pump;

navmap::MapManager g_map;
StateManager g_states;
LineFollower g_follower(g_lineSensor, g_motors);
JunctionController g_junctions(g_lineSensor, g_motors);
ArrivalDetector g_arrival;
RouteDriver g_route(g_lineSensor, g_motors, g_follower, g_junctions,
                    g_arrival);

RescueController g_rescue({g_bluetooth, g_states, g_map, g_lineSensor,
                           g_flame, g_water, g_motors, g_pump, g_follower,
                           g_junctions, g_arrival, g_route});

uint32_t g_lastLoopAt = 0;

// ---------------------------------------------------------------------------
// Safe-mode fallback: if the map table is invalid the robot must never drive.
// ---------------------------------------------------------------------------
void enterSafeMapMode(navmap::MapStatus status) {
    g_motors.emergencyStop();
    g_pump.off();
    g_bluetooth.sendError("MAP_INVALID");
    g_bluetooth.debug(navmap::mapStatusName(status));
}

}  // namespace

void setup() {
    g_pump.begin();      // relay safe level first: never spray at boot
    g_motors.begin();

    g_lineSensor.begin();
    g_flame.begin();
    g_water.begin();

    g_bluetooth.begin();
    g_states.begin(g_bluetooth);
    g_rescue.begin();

    const navmap::MapStatus status = g_map.validate();
    if (status != navmap::MapStatus::OK) {
        enterSafeMapMode(status);
    } else {
        g_bluetooth.debug("MAP=OK");
    }

    // The starting position is not assumed: the operator places the robot at
    // the fire station facing west and sends HOME.
    g_bluetooth.debug("SEND HOME TO ARM");

    g_lastLoopAt = millis();
}

void loop() {
    const uint32_t now = millis();

    // 1. Incoming commands (characters are buffered, parsing is non-blocking).
    g_bluetooth.update(now);

    // 2. Sensors.
    g_lineSensor.update();
    g_flame.update(now);
    g_water.update();

    // 3. Highest priority safety rule: no water, no pumping. Only consulted
    //    while the water sensor is enabled; otherwise the tank counts as full.
    if (cfg::WATER_SENSOR_ENABLED && g_pump.isOn() && g_water.isLow()) {
        g_pump.off();
        g_bluetooth.debug("SAFETY=PUMP_OFF");
    }

    // 4. Mission state machine.
    g_rescue.update(now);

    // 5. Commands are applied after safety so STOP always wins.
    Command command;
    while (g_bluetooth.poll(command)) {
        g_rescue.handleCommand(command, now);
    }

    if ((now - g_lastLoopAt) > cfg::LOOP_WARN_MS) {
        g_bluetooth.debug("SLOW_LOOP");
    }
    g_lastLoopAt = now;
}
