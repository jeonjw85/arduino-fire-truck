#include "LineFollower.h"

LineFollower::LineFollower(LineSensor& sensor, MotorController& motors)
    : sensor_(sensor), motors_(motors) {}

void LineFollower::begin() {
    baseSpeed_ = cfg::BASE_SPEED;
    lastError_ = 0;
    lostTimerActive_ = false;
    lineLost_ = false;
}

void LineFollower::setBaseSpeed(uint8_t speed) {
    baseSpeed_ = speed > 100 ? 100 : speed;
}

void LineFollower::update() {
    if (!sensor_.lineVisible()) {
        // Keep the previous command briefly: a single missed sample is normal
        // at a seam or a printed gap. After the grace period, stop and report
        // the loss so the caller can reacquire deliberately.
        if (!lostTimerActive_) {
            lostTimerActive_ = true;
            lostSince_ = millis();
        }
        if ((millis() - lostSince_) >= cfg::LINE_LOST_GRACE_MS) {
            motors_.stop();
            lineLost_ = true;
        }
        return;
    }

    lostTimerActive_ = false;
    lineLost_ = false;

    const int16_t error = sensor_.position();
    const int16_t derivative = error - lastError_;
    lastError_ = error;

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
    lostTimerActive_ = false;
}
