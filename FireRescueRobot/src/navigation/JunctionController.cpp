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
    detector_.reset(millis(), onJunction());
}

void JunctionController::suppressUntil(uint32_t time) {
    detector_.suppressUntil(time, onJunction());
}

void JunctionController::suppressFor(uint32_t durationMs) {
    suppressUntil(millis() + durationMs);
}

bool JunctionController::onJunction() const {
    if (sensor_.allBlack()) return true;

    // On a 2-strip (~36mm) line, a normal straight line already covers 2-3
    // channels (including 0x07 or 0x1C when slightly off-centre). Require at
    // least 4 channels black so normal line tracking never false-triggers a
    // junction while T-branches (0x1E / 0x0F) and 4-way crossings (0x1F) still
    // detect reliably.
    if (cfg::JUNCTION_SIDE_DETECT) {
        return sensor_.blackCount() >= 4;
    }

    return false;
}

void JunctionController::update(uint32_t now) {
    if (detector_.update(now, onJunction())) {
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
