#include "PumpController.h"

void PumpController::begin() {
    pinMode(pins::RELAY, OUTPUT);
    writeRelay(false);
    on_ = false;
    onSince_ = 0;
}

void PumpController::writeRelay(bool on) {
    // Active LOW relay boards energise on a LOW pin.
    const bool level = cfg::RELAY_ACTIVE_LOW ? !on : on;
    relayPinLevel_ = level ? HIGH : LOW;
    digitalWrite(pins::RELAY, relayPinLevel_);
}

void PumpController::on(uint32_t now) {
    if (on_) return;
    writeRelay(true);
    on_ = true;
    onSince_ = now;
}

void PumpController::off() {
    // Always write the safe level, even when already off, so a glitch during
    // reset cannot leave the pump running.
    writeRelay(false);
    on_ = false;
    onSince_ = 0;
}

uint32_t PumpController::onDuration(uint32_t now) const {
    if (!on_) return 0;
    return now - onSince_;
}

bool PumpController::exceededMaxOn(uint32_t now) const {
    return on_ && onDuration(now) >= cfg::PUMP_MAX_ON_MS;
}

void PumpController::force(bool on) {
    if (on) {
        on_ = true;
        onSince_ = millis();
    } else {
        on_ = false;
        onSince_ = 0;
    }
    writeRelay(on);
}
