#pragma once

#include <Arduino.h>

#include "../config/PinConfig.h"
#include "../config/RobotConfig.h"

// Water pump relay. The pump is powered from its own battery pack and the
// relay only switches the load, so this class never touches motor power.
//
// Safety responsibilities:
//   * never exceed cfg::PUMP_MAX_ON_MS of continuous operation
//   * stop immediately when the water level is low (enforced by the caller
//     every loop, and defensively here as well)
class PumpController {
   public:
    void begin();

    void on(uint32_t now);
    void off();

    bool isOn() const { return on_; }
    uint32_t onSince() const { return onSince_; }

    // Milliseconds of continuous operation, 0 when off.
    uint32_t onDuration(uint32_t now) const;

    // True when the pump has been on longer than cfg::PUMP_MAX_ON_MS.
    bool exceededMaxOn(uint32_t now) const;

    // Direct control for calibration sketches. Bypasses timers but not the
    // relay polarity configuration.
    void force(bool on);

    // Relay pin level as last written (HIGH/LOW). Diagnostics and tests only.
    uint8_t relayPinLevel() const { return relayPinLevel_; }

   private:
    void writeRelay(bool on);

    bool on_ = false;
    uint32_t onSince_ = 0;
    uint8_t relayPinLevel_ = LOW;
};
