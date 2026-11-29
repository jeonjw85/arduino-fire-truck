#pragma once

#include <Arduino.h>

#include "../config/RobotConfig.h"

// Continuous rotation servo pair on the NEOKA V2 chassis.
// Right servo = D12, left servo = D13 (confirmed in the vendor material).
//
// Speeds are expressed as -100..100 where positive drives forward and
// 0 stops. The mapping to microseconds is calibration data
// (cfg::SERVO_STOP_US / cfg::SERVO_SPAN_US).

class MotorController {
   public:
    void begin();

    // speed: -100 (full reverse) .. +100 (full forward)
    void setSpeeds(int16_t left, int16_t right);

    void forward(uint8_t speed);
    void backward(uint8_t speed);
    void stop();

    // In-place rotation. Positive = clockwise (turn right) seen from above.
    void turnRight(uint8_t speed);
    void turnLeft(uint8_t speed);

    int16_t leftSpeed() const { return leftSpeed_; }
    int16_t rightSpeed() const { return rightSpeed_; }

    // Pulse widths as last written to each servo. Diagnostics and tests only:
    // the Servo library cannot be read back on the AVR.
    uint16_t leftPulseUs() const { return leftPulseUs_; }
    uint16_t rightPulseUs() const { return rightPulseUs_; }

    // Emergency stop latches an inhibit flag which the caller can inspect.
    void emergencyStop();
    bool isInhibited() const { return inhibited_; }
    void clearInhibit() { inhibited_ = false; }

    // Calibration only: write raw pulse widths, bypassing the speed model.
    // Used by tests/05_motors to find the true mechanical stop point.
    // The pulse is clamped to SERVO_MIN_US..SERVO_MAX_US.
    void writeRawPulses(uint16_t leftUs, uint16_t rightUs);

    // Temporary hold: keeps the requested speeds but writes a stop pulse.
    // Temporary stop for a caller-held pause. Unlike emergencyStop it does not
    // latch, so the mission resumes as soon as the path clears.
    void pause();
    void resume();
    bool isPaused() const { return paused_; }

   private:
    void writeServos(int16_t left, int16_t right);

    int16_t leftSpeed_ = 0;
    int16_t rightSpeed_ = 0;
    uint16_t leftPulseUs_ = cfg::SERVO_STOP_US;
    uint16_t rightPulseUs_ = cfg::SERVO_STOP_US;
    bool inhibited_ = false;
    bool paused_ = false;
};
