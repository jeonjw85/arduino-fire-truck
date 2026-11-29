#include "FlameSensor.h"

void FlameSensor::begin() {
    pinMode(pins::FLAME, INPUT);
    update(millis());
}

bool FlameSensor::readPin() const {
    const bool high = digitalRead(pins::FLAME) == HIGH;
    return cfg::FLAME_ACTIVE_LOW ? !high : high;
}

void FlameSensor::update(uint32_t now) {
    if (simActive_) {
        present_ = simPresent_;
        return;
    }

    const bool detected = readPin();

    if (detected) {
        clearSinceActive_ = false;
        if (!candidate_) {
            candidate_ = true;
            candidateSince_ = now;
        }
        if (!present_ && (now - candidateSince_) >= cfg::FLAME_CONFIRM_MS) {
            present_ = true;
        }
    } else {
        candidate_ = false;
        if (!clearSinceActive_) {
            clearSinceActive_ = true;
            clearSince_ = now;
        }
        if (present_ && (now - clearSince_) >= cfg::FLAME_CLEAR_MS) {
            present_ = false;
        }
    }
}

void FlameSensor::simulate(bool present) {
    simActive_ = true;
    simPresent_ = present;

    // The injected value is authoritative: no confirmation delay.
    present_ = present;

    // Reset the debounce bookkeeping so returning to real sensors starts fresh.
    candidate_ = false;
    candidateSince_ = 0;
    clearSinceActive_ = false;
    clearSince_ = 0;
}

void FlameSensor::clearSimulation() {
    simActive_ = false;
    simPresent_ = false;
    present_ = false;
    candidate_ = false;
    candidateSince_ = 0;
    clearSinceActive_ = false;
    clearSince_ = 0;
}
