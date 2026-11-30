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
    bool junction = sensor_.allBlack();

    // A T branch does not blacken every channel. Treat centre plus one outer
    // channel as a junction so branch nodes in the map are not driven past.
    if (!junction && cfg::JUNCTION_SIDE_DETECT) {
        const uint8_t mask = sensor_.mask();
        const bool center = (mask & pins::LINE_MASK_CENTER) != 0;
        const bool left = (mask & pins::LINE_MASK_LEFT) != 0;
        const bool right = (mask & pins::LINE_MASK_RIGHT) != 0;
        junction = center && (left || right);
    }

    if (detector_.update(now, junction)) {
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
