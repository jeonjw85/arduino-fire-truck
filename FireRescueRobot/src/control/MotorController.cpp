#include "MotorController.h"

#include <Servo.h>

#include "../config/PinConfig.h"
#include "../config/RobotConfig.h"

namespace {

Servo g_left;
Servo g_right;
bool g_attached = false;

int16_t clampSpeed(int16_t speed) {
    if (speed > 100) return 100;
    if (speed < -100) return -100;
    return speed;
}

int16_t clampMicros(int32_t us) {
    if (us < static_cast<int32_t>(cfg::SERVO_MIN_US)) return cfg::SERVO_MIN_US;
    if (us > static_cast<int32_t>(cfg::SERVO_MAX_US)) return cfg::SERVO_MAX_US;
    return static_cast<int16_t>(us);
}

}  // namespace

void MotorController::begin() {
    // Attach once. Servo::attach on every call would reset the pulse train.
    if (!g_attached) {
        g_left.attach(pins::SERVO_LEFT);
        g_right.attach(pins::SERVO_RIGHT);
        g_attached = true;
    }
    stop();
}

void MotorController::setSpeeds(int16_t left, int16_t right) {
    if (inhibited_) {
        left = 0;
        right = 0;
    }
    leftSpeed_ = clampSpeed(left);
    rightSpeed_ = clampSpeed(right);
    if (paused_) {
        writeServos(0, 0);
        return;
    }
    writeServos(leftSpeed_, rightSpeed_);
}

void MotorController::writeServos(int16_t left, int16_t right) {
    // A positive speed means "drive the wheel forward" for each side. The
    // right servo is mounted mirrored on this chassis, so its command is
    // inverted by SERVO_RIGHT_INVERT.
    int16_t l = cfg::SERVO_LEFT_INVERT ? -left : left;
    int16_t r = cfg::SERVO_RIGHT_INVERT ? -right : right;

    int32_t leftUs = cfg::SERVO_STOP_US +
                     (static_cast<int32_t>(l) * cfg::SERVO_SPAN_US) / 100;
    int32_t rightUs = cfg::SERVO_STOP_US +
                      (static_cast<int32_t>(r) * cfg::SERVO_SPAN_US) / 100;

    leftPulseUs_ = clampMicros(leftUs);
    rightPulseUs_ = clampMicros(rightUs);
    g_left.writeMicroseconds(leftPulseUs_);
    g_right.writeMicroseconds(rightPulseUs_);
}

void MotorController::forward(uint8_t speed) {
    const int16_t s = static_cast<int16_t>(speed);
    setSpeeds(s, s);
}

void MotorController::backward(uint8_t speed) {
    const int16_t s = -static_cast<int16_t>(speed);
    setSpeeds(s, s);
}

void MotorController::stop() {
    leftSpeed_ = 0;
    rightSpeed_ = 0;
    writeServos(0, 0);
}

void MotorController::turnRight(uint8_t speed) {
    const int16_t s = static_cast<int16_t>(speed);
    setSpeeds(s, -s);
}

void MotorController::turnLeft(uint8_t speed) {
    const int16_t s = static_cast<int16_t>(speed);
    setSpeeds(-s, s);
}

void MotorController::emergencyStop() {
    inhibited_ = true;
    stop();
}

void MotorController::writeRawPulses(uint16_t leftUs, uint16_t rightUs) {
    leftPulseUs_ = clampMicros(static_cast<int32_t>(leftUs));
    rightPulseUs_ = clampMicros(static_cast<int32_t>(rightUs));
    // Speeds are unknown in raw mode: report the neutral value so a caller
    // cannot mistake this for a commanded drive.
    leftSpeed_ = 0;
    rightSpeed_ = 0;
    g_left.writeMicroseconds(leftPulseUs_);
    g_right.writeMicroseconds(rightPulseUs_);
}

void MotorController::pause() {
    paused_ = true;
    writeServos(0, 0);
}

void MotorController::resume() {
    if (!paused_) return;
    paused_ = false;
    writeServos(leftSpeed_, rightSpeed_);
}
