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
uint32_t g_lastTelAt = 0;
const char* g_lastPhaseTag = nullptr;

// ---------------------------------------------------------------------------
// TEMPORARY diagnostic telemetry (remove once the early-turn bug is fixed).
// While a route is running, log every 100 ms (and immediately on every phase
// change, e.g. the DRV->ADV turn commit):
//   DBG:T <mask> <pos> <phase> <node> <bands> <heading> <state>
//     mask  : 5-channel line array, hex (1F = all black = "junction")
//     pos   : line position -200..+200, 0 = centred or no line
//     phase : ADV push before turn, SET settle, R90/R180 pivot, REC
//             reacquire, DRV drive, ARR arrival, DNE done
//     node  : current route node (index of navmap::NodeId, see MapConfig.h)
//     bands : confirmed 5-channel bands since the run began
//     heading: N/E/S/W driving direction
//     state : ID=IDLE DI=DISPATCH FC=FIRE_CHECK SU=SUPPRESS WR=WATER_REFILL
//             RF=RETURN_TO_FIRE OK=SUCCESS FL=FAILED FA=FALSE_ALARM
//             RT=RETURN ER=ERROR ST=STOPPED
// ---------------------------------------------------------------------------
namespace {
const char* const kHex = "0123456789ABCDEF";

uint8_t appendHex(char* buf, uint8_t off, uint8_t value) {
    buf[off] = kHex[value >> 4];
    buf[off + 1] = kHex[value & 0x0F];
    return static_cast<uint8_t>(off + 2);
}

uint8_t appendDec(char* buf, uint8_t off, int16_t value) {
    if (value < 0) {
        buf[off++] = '-';
        value = -value;
    }
    char tmp[3];
    uint8_t n = 0;
    do {
        tmp[n++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value > 0);
    while (n > 0) buf[off++] = tmp[--n];
    return off;
}

const char* stateTag() {
    switch (g_states.state()) {
        case SystemState::IDLE: return "ID";
        case SystemState::DISPATCH: return "DI";
        case SystemState::FIRE_CHECK: return "FC";
        case SystemState::SUPPRESS: return "SU";
        case SystemState::WATER_REFILL: return "WR";
        case SystemState::RETURN_TO_FIRE: return "RF";
        case SystemState::SUCCESS: return "OK";
        case SystemState::FAILED: return "FL";
        case SystemState::FALSE_ALARM: return "FA";
        case SystemState::RETURN: return "RT";
        case SystemState::ERROR: return "ER";
        case SystemState::STOPPED: return "ST";
        default: return "??";
    }
}

void logTelemetry(uint32_t now) {
    // Keep logging through FIRE_CHECK/SUPPRESS too: a stationary robot with a
    // black band under the sensor is exactly what these lines must explain.
    if (!g_route.running() && !g_states.isMissionActive()) return;
    if ((now - g_lastTelAt) < 100) return;
    g_lastTelAt = now;

    char buf[30];
    uint8_t off = 0;
    buf[off++] = 'T';
    buf[off++] = ' ';
    off = appendHex(buf, off, g_lineSensor.mask());
    buf[off++] = ' ';
    off = appendDec(buf, off, g_lineSensor.position());
    buf[off++] = ' ';
    for (const char* p = g_route.phaseTag(); *p != '\0' && off + 1 < 30; ++p) {
        buf[off++] = *p;
    }
    buf[off++] = ' ';
    off = appendDec(buf, off, static_cast<int16_t>(g_route.currentNode()));
    buf[off++] = ' ';
    off = appendDec(buf, off, static_cast<int16_t>(g_junctions.bandCount()));
    buf[off++] = ' ';
    buf[off++] = navmap::dirName(g_route.heading())[0];
    buf[off++] = ' ';
    for (const char* p = stateTag(); *p != '\0' && off + 1 < 30; ++p) {
        buf[off++] = *p;
    }
    buf[off] = '\0';
    g_bluetooth.debug(buf);
}
}  // namespace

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

    // 4b. TEMPORARY: telemetry for the early-turn bug (see logTelemetry).
    if (g_route.phaseTag() != g_lastPhaseTag) {
        g_lastPhaseTag = g_route.phaseTag();
        g_lastTelAt = 0;  // force an immediate line on the new phase
    }
    logTelemetry(now);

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
