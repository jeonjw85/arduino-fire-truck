#include "LineSensor.h"

namespace {

const uint8_t kLinePins[pins::LINE_COUNT] = {pins::LINE_1, pins::LINE_2,
                                             pins::LINE_3, pins::LINE_4,
                                             pins::LINE_5};

}  // namespace

void LineSensor::begin() {
    for (uint8_t i = 0; i < pins::LINE_COUNT; ++i) {
        pinMode(kLinePins[i], INPUT);
    }
    update();
}

uint8_t LineSensor::readRaw() const {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < pins::LINE_COUNT; ++i) {
        const bool high = digitalRead(kLinePins[i]) == HIGH;
        // "black" means the sensor sees the black line.
        const bool black = cfg::LINE_BLACK_IS_HIGH ? high : !high;
        if (black) mask |= static_cast<uint8_t>(1u << i);
    }
    return mask;
}

void LineSensor::update() {
    if (simMask_ != SIM_NONE) {
        mask_ = simMask_;
    } else {
        mask_ = readRaw();
    }

    // Centre index is 2, so each step away from centre is 100 units.
    // Avoids a RAM-resident lookup table on the ATmega328P.
    int32_t sum = 0;
    uint8_t count = 0;
    for (uint8_t i = 0; i < pins::LINE_COUNT; ++i) {
        if (mask_ & (1u << i)) {
            sum += (static_cast<int16_t>(i) - 2) * 100;
            ++count;
        }
    }
    position_ = count ? static_cast<int16_t>(sum / count) : 0;
}

uint8_t LineSensor::blackCount() const {
    uint8_t count = 0;
    uint8_t mask = mask_;
    while (mask) {
        count += static_cast<uint8_t>(mask & 1u);
        mask >>= 1;
    }
    return count;
}

void LineSensor::setSimulatedMask(uint8_t mask) {
    simMask_ = mask;
    update();
}
