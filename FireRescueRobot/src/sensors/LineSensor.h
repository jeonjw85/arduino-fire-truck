#pragma once

#include <Arduino.h>

#include "../config/PinConfig.h"
#include "../config/RobotConfig.h"

// Reads the 5-channel TCRT5000 bar.
// bit0 = leftmost sensor (A0) ... bit4 = rightmost (A4).
//
// Polarity is NOT assumed: cfg::LINE_BLACK_IS_HIGH must be measured on the
// real course (see docs/calibration.md).
class LineSensor {
   public:
    void begin();

    // Samples the pins. Call once per loop before any getter.
    void update();

    uint8_t mask() const { return mask_; }

    bool allBlack() const { return mask_ == pins::LINE_MASK_ALL_BLACK; }
    bool noneBlack() const { return mask_ == 0; }
    bool lineVisible() const { return mask_ != 0; }
    bool centerBlack() const { return (mask_ & pins::LINE_MASK_CENTER) != 0; }

    uint8_t blackCount() const;

    // Weighted line position: -200 (far left) .. +200 (far right).
    // Returns 0 when nothing is visible.
    int16_t position() const { return position_; }

    // Bench testing: force a mask. Pass SIM_NONE to go back to the pins.
    static constexpr uint8_t SIM_NONE = 0xFF;
    void setSimulatedMask(uint8_t mask);
    bool simulated() const { return simMask_ != SIM_NONE; }

   private:
    uint8_t readRaw() const;

    uint8_t mask_ = 0;
    int16_t position_ = 0;
    uint8_t simMask_ = SIM_NONE;
};
