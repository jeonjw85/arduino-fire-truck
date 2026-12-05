#pragma once

#include <Arduino.h>

#include "../config/RobotConfig.h"
#include "../control/MotorController.h"
#include "../sensors/LineSensor.h"

// Proportional-derivative line following.
//
// This class only knows how to keep the robot on a line. It does not decide
// where to go: junctions and arrivals are handled by JunctionController and
// ArrivalDetector, which drive the robot through this class too.
class LineFollower {
   public:
    LineFollower(LineSensor& sensor, MotorController& motors);

    void begin();

    // Drive one control step. Call every loop while following a line.
    void update();

    // Target speed for the next update() calls.
    void setBaseSpeed(uint8_t speed);
    uint8_t baseSpeed() const { return baseSpeed_; }

    // Stop the motors and forget the derivative history.
    void stop();

    // Forget the derivative history and the last-seen side. Called whenever
    // the robot leaves one tracking context (leg, turn, arrival) for the next.
    void clearLineLost() {
        lastError_ = 0;
        lastSide_ = 0;
    }

   private:
    LineSensor& sensor_;
    MotorController& motors_;

    uint8_t baseSpeed_ = cfg::BASE_SPEED;
    int16_t lastError_ = 0;
    int8_t lastSide_ = 0;  // -1 = line last seen left, +1 = last seen right
};
