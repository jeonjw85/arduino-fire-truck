#pragma once
#include <stdint.h>

// All pin assignments live here. Never hardcode a pin number elsewhere.
// Hardware caveats are documented in docs/pinout.md.
//
// NOTE: D0/D1 belong to the hardware serial port that is shared with USB.
//       The HC-06 must be disconnected from D0 while uploading.

namespace pins {

// --- Bluetooth (HC-06), hardware serial ---
constexpr uint8_t BT_RX = 0;  // HC-06 TXD (3.3V) -> D0 (direct)
constexpr uint8_t BT_TX = 1;  // D1 (5V) -> 1k/2k voltage divider -> HC-06 RXD (3.3V)

// --- Water pump relay ---
constexpr uint8_t RELAY = 6;

// --- Flame sensor (KY-026 digital output) ---
constexpr uint8_t FLAME = 8;

// --- Continuous rotation drive servos ---
constexpr uint8_t SERVO_RIGHT = 12;
constexpr uint8_t SERVO_LEFT = 13;

// --- TCRT5000 5-channel line array, left to right ---
// Analog pin numbers as raw Uno pin ids (A0..A5 = 14..19) so this header
// stays Arduino-free and the parser can be unit tested on the host.
constexpr uint8_t LINE_1 = 14;  // A0
constexpr uint8_t LINE_2 = 15;  // A1
constexpr uint8_t LINE_3 = 16;  // A2
constexpr uint8_t LINE_4 = 17;  // A3
constexpr uint8_t LINE_5 = 18;  // A4

// --- Water level sensor ---
constexpr uint8_t WATER_LEVEL = 19;  // A5

// Number of channels in the line array.
constexpr uint8_t LINE_COUNT = 5;

// Mask with every channel seeing black.
constexpr uint8_t LINE_MASK_ALL_BLACK = 0x1F;
constexpr uint8_t LINE_MASK_NONE = 0x00;
constexpr uint8_t LINE_MASK_LEFT = 0x01;
constexpr uint8_t LINE_MASK_CENTER = 0x04;
constexpr uint8_t LINE_MASK_RIGHT = 0x10;

}  // namespace pins
