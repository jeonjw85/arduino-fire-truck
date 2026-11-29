#pragma once

#include <Arduino.h>

#include "../config/PinConfig.h"
#include "../config/RobotConfig.h"

// Analog water level sensor on A5.
// Higher ADC value = more water in the tank (calibrate the polarity by
// measuring a full and an empty tank).
class WaterLevelSensor {
   public:
    void begin();
    void update();

    uint16_t raw() const { return raw_; }
    bool isLow() const { return low_; }

    // Bench testing: force the low-water state.
    void simulate(uint16_t rawValue);
    void clearSimulation();

   private:
    uint16_t raw_ = 0;
    bool low_ = false;
    bool simActive_ = false;
};
