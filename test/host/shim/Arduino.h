#pragma once

// Minimal Arduino API shim for host-side simulation of the shipping firmware.
//
// This is NOT a product artifact. It exists so test/host can compile the real
// RescueController / RouteDriver / sensor modules and drive a whole mission on
// a desktop. It lives under test/host/shim and is only used by the test build.

#include <cstdint>
#include <cstdio>
#include <cstring>

// ---- pin / timing --------------------------------------------------------
using uint8_t = std::uint8_t;
using uint16_t = std::uint16_t;
using uint32_t = std::uint32_t;
using int16_t = std::int16_t;
using int32_t = std::int32_t;
using int64_t = std::int64_t;
using size_t = std::size_t;

enum : uint8_t { LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2 };

constexpr uint8_t A0 = 14;
constexpr uint8_t A1 = 15;
constexpr uint8_t A2 = 16;
constexpr uint8_t A3 = 17;
constexpr uint8_t A4 = 18;
constexpr uint8_t A5 = 19;

namespace sim {
// Simulated time, advanced by the test harness.
extern uint32_t nowMs;
// Digital pin levels. Default HIGH so pull-up-style sensors read idle.
extern uint8_t digitalPins[24];
extern uint16_t analogPins[24];
// Servo pulse widths written by MotorController.
extern uint16_t servoUs[24];
// Relay pin level as last written.
extern uint8_t relayPin;
}  // namespace sim

inline uint32_t millis() { return sim::nowMs; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t value) {
    if (pin < 24) sim::digitalPins[pin] = value;
}
inline int digitalRead(uint8_t pin) { return pin < 24 ? sim::digitalPins[pin] : HIGH; }
inline int analogRead(uint8_t pin) { return pin < 24 ? sim::analogPins[pin] : 0; }

inline void tone(uint8_t pin, uint16_t, uint32_t) {
    if (pin < 24) sim::digitalPins[pin] = HIGH;
}
inline void noTone(uint8_t pin) {
    if (pin < 24) sim::digitalPins[pin] = LOW;
}

template <typename T>
inline T constrain(T value, T low, T high) {
    return value < low ? low : (value > high ? high : value);
}

// Arduino's map() is linear interpolation. Only used by nothing in shipping
// code, but declared so a stray include cannot break the shim.
inline long map(long x, long inMin, long inMax, long outMin, long outMax) {
    if (inMax == inMin) return outMin;
    return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

// ---- Serial --------------------------------------------------------------
class SimSerial {
   public:
    void begin(uint32_t) {}
    int available() { return 0; }
    int read() { return -1; }
    void print(const char* text) { std::fputs(text, stdout); }
    void print(char c) { std::fputc(c, stdout); }
    void print(long value) { std::printf("%ld", value); }
    void print(int value) { std::printf("%d", value); }
    void print(unsigned value) { std::printf("%u", value); }
    void println(const char* text) { std::printf("%s\n", text); }
    void println() { std::printf("\n"); }
};

extern SimSerial Serial;

// ---- Servo ---------------------------------------------------------------
class Servo {
   public:
    void attach(uint8_t pin) { pin_ = pin; }
    void detach() {}
    void writeMicroseconds(uint16_t us) {
        if (pin_ < 24) sim::servoUs[pin_] = us;
    }

   private:
    uint8_t pin_ = 255;
};

#define F(text) text
