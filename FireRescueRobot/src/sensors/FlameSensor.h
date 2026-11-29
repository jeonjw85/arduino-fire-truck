#pragma once

#include <Arduino.h>

#include "../config/PinConfig.h"
#include "../config/RobotConfig.h"

// Single KY-026 flame sensor. Reports a debounced "fire present" flag.
class FlameSensor {
   public:
    void begin();
    void update(uint32_t now);

    bool present() const { return present_; }

    // Bench testing. An injected value is authoritative and takes effect on
    // the next update(), bypassing the debounce timers.
    void simulate(bool present);
    void clearSimulation();

   private:
    bool readPin() const;

    bool present_ = false;

    bool simActive_ = false;
    bool simPresent_ = false;

    // Debounce bookkeeping.
    bool candidate_ = false;
    uint32_t candidateSince_ = 0;
    bool clearSinceActive_ = false;
    uint32_t clearSince_ = 0;
};
