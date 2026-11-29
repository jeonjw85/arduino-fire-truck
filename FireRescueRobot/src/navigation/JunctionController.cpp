#include "JunctionController.h"

JunctionController::JunctionController(LineSensor& sensor,
                                       MotorController& motors)
    : sensor_(sensor), motors_(motors) {
    (void)motors_;
}

void JunctionController::begin() {
    pending_ = false;
    // If the robot starts on a wide band (for example placed on a junction),
    // that band must clear before anything can be counted.
    detector_.reset(millis(), sensor_.allBlack());
}

void JunctionController::suppressUntil(uint32_t time) {
    detector_.suppressUntil(time, sensor_.allBlack());
}

void JunctionController::suppressFor(uint32_t durationMs) {
    suppressUntil(millis() + durationMs);
}

void JunctionController::update(uint32_t now) {
    if (detector_.update(now, sensor_.allBlack())) {
        pending_ = true;
    }
}

bool JunctionController::takeDetected() {
    if (!pending_) return false;
    pending_ = false;
    return true;
}

void JunctionController::inject() {
    detector_.inject(millis());
    pending_ = true;
}
