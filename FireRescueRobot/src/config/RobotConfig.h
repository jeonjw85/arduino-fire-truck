#pragma once

#include <stdint.h>

// Tunable robot behaviour. Every value here is an initial guess that MUST be
// calibrated on the real robot (see docs/calibration.md). Nothing in this file
// is assumed to be correct out of the box.

namespace cfg {

// ---------------------------------------------------------------------------
// Communication
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 9600;
constexpr uint8_t BT_RX_BUFFER_SIZE = 32;
constexpr uint8_t BT_COMMAND_QUEUE_SIZE = 4;
constexpr bool DEBUG_ENABLED = true;   // send "DBG:" lines over Bluetooth
constexpr bool SIMULATION_ENABLED = true;  // allow SIM:* commands for bench tests

// Benchmark: flush when the main loop takes longer than this.
constexpr uint32_t LOOP_WARN_MS = 100;

// ---------------------------------------------------------------------------
// Line sensor / follower
// ---------------------------------------------------------------------------
// Measured on the robot (HW-871 5-channel array): the line reads LOW and the
// white floor reads HIGH, so black is the LOW level. Bench test 01_line_array
// must show count=0 on white and 2-3 channels on the line.
constexpr bool LINE_BLACK_IS_HIGH = false;

constexpr uint8_t BASE_SPEED = 90;      // servo speed units (0..90, 0 = stop)
constexpr int16_t LINE_KP = 35;         // proportional gain, /100
constexpr int16_t LINE_KD = 90;         // derivative gain, /100
constexpr int16_t MAX_STEER = 45;       // clamp on the steering term
constexpr uint32_t LINE_LOST_GRACE_MS = 120;  // tolerate a brief gap
constexpr uint32_t REACQUIRE_MS = 900;  // max time to find the line again
constexpr uint8_t REACQUIRE_SPEED = 55;

// ---------------------------------------------------------------------------
// Servo drive
// ---------------------------------------------------------------------------
constexpr uint16_t SERVO_STOP_US = 1500;
constexpr uint16_t SERVO_SPAN_US = 200;   // full speed delta from stop
constexpr bool SERVO_LEFT_INVERT = false;
// Measured on the robot: forward = D13 1700us / D12 1300us. The right servo is
// mounted mirrored, so its command is inverted.
constexpr bool SERVO_RIGHT_INVERT = true;
constexpr uint16_t SERVO_MIN_US = 1000;
constexpr uint16_t SERVO_MAX_US = 2000;

// ---------------------------------------------------------------------------
// Junction handling
// ---------------------------------------------------------------------------
constexpr bool JUNCTION_SIDE_DETECT = true;    // T branches count as junctions
constexpr uint32_t JUNCTION_CONFIRM_MS = 55;   // band must persist
constexpr uint32_t JUNCTION_COOLDOWN_MS = 450;  // ignore re-detection
constexpr uint32_t JUNCTION_SETTLE_MS = 300;    // stop and settle before turning
constexpr uint8_t TURN_SPEED = 100;             // in-place: CW 1700/1700, CCW 1300/1300
constexpr uint32_t TURN_TIMEOUT_MS = 1200;      // abort a turn if no line
constexpr uint32_t JUNCTION_TURN_CONFIRM_MS = 45;  // centre sees the new line
constexpr uint32_t TURN_90_MS = 1000;           // measured 90 degree pivot
constexpr uint32_t TURN_180_MS = 2000;          // measured 180 degree pivot
constexpr uint32_t LEG_TIMEOUT_MS = 20000;      // max time between junctions

// ---------------------------------------------------------------------------
// Arrival marker (bar code on the driveway)
// ---------------------------------------------------------------------------
constexpr bool ARRIVAL_CODE_ENABLED = true;
constexpr uint8_t ARRIVAL_SPEED = 60;
constexpr uint32_t BAR_MIN_MS = 70;        // all-black counts as one bar
constexpr uint32_t GAP_MIN_MS = 70;        // white gap between bars
constexpr uint32_t ARRIVAL_END_MS = 350;   // all-white = end of line
constexpr uint32_t ARRIVAL_TIMEOUT_MS = 12000;
constexpr uint8_t ARRIVAL_MAX_BARS = 8;    // sanity limit

// Suppression value meaning "until the end of the run". Must stay a positive
// int32 so the signed comparison in JunctionController behaves.
constexpr uint32_t SUPPRESS_FOREVER_MS = 0x7FFFFFFFul;

// Arrival code per destination node (0 = arrive at the end of the driveway).
constexpr uint8_t CODE_FIRE_STATION = 0;

// ---------------------------------------------------------------------------
// Flame sensing (KY-026)
// ---------------------------------------------------------------------------
// Measured on this robot's KY-026: idle (no flame) reads LOW and a flame
// pulls the output HIGH, i.e. active HIGH. Bench test 02_flame must show
// present=no at idle and present=YES only near a flame.
constexpr bool FLAME_ACTIVE_LOW = false;
constexpr uint32_t FLAME_CONFIRM_MS = 250;   // stable detection required
constexpr uint32_t FLAME_CLEAR_MS = 600;     // flame gone for this long
constexpr uint32_t FIRE_CHECK_TIMEOUT_MS = 6000;
// Sweep the sensors to locate a flame that is off-centre.
//
// IMPORTANT: on a chassis with continuous-rotation servos, "aiming" rotates the
// whole robot. The pattern must therefore be symmetric (right, left, left,
// right) so a fire-check that ends in a false alarm leaves the robot facing the
// same heading, keeping the reversed return route geometrically valid.
constexpr uint32_t AIM_STEP_MS = 260;   // one timed pivot pulse
constexpr uint8_t AIM_MAX_STEPS = 4;
constexpr bool AIM_ENABLED = true;

// ---------------------------------------------------------------------------
// Water level
// ---------------------------------------------------------------------------
// Set false to ignore the water sensor (the tank then always counts as full).
// Bench SIM:WATER commands still work either way.
constexpr bool WATER_SENSOR_ENABLED = true;

// Measured on this robot (analog pad on A5): the pad is not proportional.
// Dry it floats around ~900 and any water bridges the traces and saturates
// the ADC at 1023. The threshold therefore sits between the two: below it the
// tank counts as empty, above threshold+hysteresis as refilled.
constexpr uint16_t WATER_LOW_THRESHOLD = 1000;
constexpr uint16_t WATER_HYSTERESIS = 10;  // refill clears above 1010
constexpr uint32_t REFILL_TIMEOUT_MS = 30000;
// Wait this long after the tank reads full before leaving the water station.
constexpr uint32_t REFILL_SETTLE_MS = 3000;

// ---------------------------------------------------------------------------
// Pump
// ---------------------------------------------------------------------------
constexpr bool RELAY_ACTIVE_LOW = true;  // many relay boards are active LOW
constexpr uint32_t PUMP_MIN_ON_MS = 800;   // minimum burst before flame-out check
constexpr uint32_t PUMP_MAX_ON_MS = 8000;
constexpr uint32_t PUMP_RETRY_DELAY_MS = 800;
constexpr uint8_t PUMP_MAX_ATTEMPTS = 3;

// ---------------------------------------------------------------------------
// Mission limits
// ---------------------------------------------------------------------------
constexpr uint32_t MISSION_TIMEOUT_MS = 180000;

// Maximum legs in a planned route. Each leg costs 4 bytes of SRAM per stored
// route, so keep this close to the real course size (current map diameter = 5).
constexpr uint8_t MAX_ROUTE_NODES = 8;

}  // namespace cfg
