#!/usr/bin/env bash
# Host unit tests for the Arduino-independent modules.
#
#   test/host/run_tests.sh
#
# Requires only a C++11 compiler. No Arduino toolchain needed.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_DIR="${TMPDIR:-/tmp}/fire-rescue-host-tests"
mkdir -p "$OUT_DIR"

CXX="${CXX:-c++}"
CXXFLAGS="${CXXFLAGS:--std=c++11 -O1 -g -Wall -Wextra -Wno-unused-parameter}"

SRC="$ROOT/FireRescueRobot/src"

COMMON_SOURCES=(
    "$SRC/config/MapConfig.cpp"
    "$SRC/navigation/MapManager.cpp"
    "$SRC/navigation/PathPlanner.cpp"
)

run_test() {
    local name="$1"
    shift
    echo "[host] $name"
    # shellcheck disable=SC2086
    "$CXX" $CXXFLAGS -I"$SRC" "$@" -o "$OUT_DIR/$name"
    "$OUT_DIR/$name"
}

run_test test_map_and_path \
    "$ROOT/test/host/test_map_and_path.cpp" \
    "${COMMON_SOURCES[@]}"

run_test test_band_detector \
    "$ROOT/test/host/test_band_detector.cpp" \
    "$SRC/navigation/BandDetector.cpp"

# Full mission simulation: compiles the real firmware modules against a small
# Arduino shim, so the state machine is verified end-to-end on the host.
run_test test_mission_sim \
    "$ROOT/test/host/test_mission_sim.cpp" \
    -I"$ROOT/test/host/shim" \
    "$SRC/config/MapConfig.cpp" \
    "$SRC/sensors/LineSensor.cpp" \
    "$SRC/sensors/FlameSensor.cpp" \
    "$SRC/sensors/WaterLevelSensor.cpp" \
    "$SRC/control/MotorController.cpp" \
    "$SRC/control/PumpController.cpp" \
    "$SRC/navigation/MapManager.cpp" \
    "$SRC/navigation/PathPlanner.cpp" \
    "$SRC/navigation/LineFollower.cpp" \
    "$SRC/navigation/JunctionController.cpp" \
    "$SRC/navigation/BandDetector.cpp" \
    "$SRC/navigation/ArrivalDetector.cpp" \
    "$SRC/navigation/RouteDriver.cpp" \
    "$SRC/communication/CommandParser.cpp" \
    "$SRC/communication/BluetoothManager.cpp" \
    "$SRC/system/StateManager.cpp" \
    "$SRC/system/RescueController.cpp"

run_test test_sensors \
    "$ROOT/test/host/test_sensors.cpp" \
    -I"$ROOT/test/host/shim" \
    "$SRC/sensors/LineSensor.cpp" \
    "$SRC/sensors/FlameSensor.cpp" \
    "$SRC/sensors/WaterLevelSensor.cpp"

run_test test_actuators \
    "$ROOT/test/host/test_actuators.cpp" \
    -I"$ROOT/test/host/shim" \
    "$SRC/control/MotorController.cpp" \
    "$SRC/control/PumpController.cpp"

run_test test_arrival_and_protocol \
    "$ROOT/test/host/test_arrival_and_protocol.cpp" \
    "$SRC/navigation/ArrivalDetector.cpp" \
    "$SRC/communication/CommandParser.cpp" \
    "${COMMON_SOURCES[@]}"
