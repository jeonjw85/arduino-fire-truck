#include "LineFollower.h"

LineFollower::LineFollower(LineSensor& sensor, MotorController& motors)
    : sensor_(sensor), motors_(motors) {}

void LineFollower::begin() {
    baseSpeed_ = cfg::BASE_SPEED;
    lastError_ = 0;
    lastSide_ = 0;
}

void LineFollower::setBaseSpeed(uint8_t speed) {
    baseSpeed_ = speed > 100 ? 100 : speed;
}

void LineFollower::update() {
    if (!sensor_.lineVisible()) {
        // Line lost: creep slowly, easing toward the side where the line was
        // last seen, so the robot keeps trying to re-centre instead of driving
        // blindly straight. Both wheels keep turning forward (no hard pivot).
        const int16_t steer =
            static_cast<int16_t>(lastSide_) * cfg::REACQUIRE_STEER;
        const int16_t speed = static_cast<int16_t>(cfg::REACQUIRE_SPEED);
        motors_.setSpeeds(static_cast<int16_t>(speed + steer),
                          static_cast<int16_t>(speed - steer));
        lastError_ = 0;
        return;
    }

    const int16_t error = sensor_.position();
    const int16_t derivative = error - lastError_;
    lastError_ = error;
    if (error > 0) {
        lastSide_ = 1;
    } else if (error < 0) {
        lastSide_ = -1;
    } else {
        lastSide_ = 0;
    }

    int32_t steer = (static_cast<int32_t>(error) * cfg::LINE_KP +
                     static_cast<int32_t>(derivative) * cfg::LINE_KD) /
                    100;
    if (steer > cfg::MAX_STEER) steer = cfg::MAX_STEER;
    if (steer < -cfg::MAX_STEER) steer = -cfg::MAX_STEER;

    // error > 0 means the line is to the right: steer right, which means the
    // left wheel must run faster than the right wheel.
    const int16_t left = static_cast<int16_t>(baseSpeed_ + steer);
    const int16_t right = static_cast<int16_t>(baseSpeed_ - steer);
    motors_.setSpeeds(left, right);
}

void LineFollower::stop() {
    motors_.stop();
    lastError_ = 0;
    lastSide_ = 0;
}
