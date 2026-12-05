#pragma once

#include <Arduino.h>

#include "../config/MapConfig.h"
#include "../config/RobotConfig.h"
#include "../control/MotorController.h"
#include "../sensors/LineSensor.h"
#include "BandDetector.h"

// Detects wide black bands (junctions and driveway codes) by sampling the line
// array. All counting logic lives in BandDetector, which is host tested.
//
// A junction and an arrival bar look identical to a 5-channel digital sensor:
// every channel sees black. The difference is context:
//   * junctions are handled while the robot still has route legs left
//   * arrival bars are counted on the final driveway
// For that reason detection lives here, and interpretation is the caller's.
class JunctionController {
   public:
    JunctionController(LineSensor& sensor, MotorController& motors);

    void begin();
    void update(uint32_t now);

    // True for exactly one update after a confirmed wide black band.
    bool takeDetected();

    // True whenever the sensor currently sees a junction pattern (all-black or
    // a T-branch when JUNCTION_SIDE_DETECT is enabled).
    bool onJunction() const;

    // Suppress detection while driving over an expected marker.
    // Use cfg::SUPPRESS_FOREVER_MS for "until the run ends".
    void suppressUntil(uint32_t time);
    void suppressFor(uint32_t durationMs);

    // Number of confirmed bands since begin(); debug metric only.
    uint16_t bandCount() const { return detector_.count(); }

    // Bench injection.
    void inject();

   private:
    LineSensor& sensor_;
    MotorController& motors_;
    BandDetector detector_;
    bool pending_ = false;
};
