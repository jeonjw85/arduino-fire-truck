#include "WaterLevelSensor.h"

void WaterLevelSensor::begin() {
    pinMode(pins::WATER_LEVEL, INPUT);
    update();
}

void WaterLevelSensor::update() {
    if (!simActive_) {
        raw_ = static_cast<uint16_t>(analogRead(pins::WATER_LEVEL));
    }

    // Hysteresis: a low reading must rise above threshold + hysteresis before
    // the tank counts as refilled.
    if (low_) {
        if (raw_ > cfg::WATER_LOW_THRESHOLD + cfg::WATER_HYSTERESIS) {
            low_ = false;
        }
    } else {
        if (raw_ < cfg::WATER_LOW_THRESHOLD) {
            low_ = true;
        }
    }
}

void WaterLevelSensor::simulate(uint16_t rawValue) {
    simActive_ = true;
    raw_ = rawValue;
    low_ = rawValue < cfg::WATER_LOW_THRESHOLD;
}

void WaterLevelSensor::clearSimulation() {
    simActive_ = false;
    update();
}
