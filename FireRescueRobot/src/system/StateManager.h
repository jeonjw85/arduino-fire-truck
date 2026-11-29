#pragma once

#include <Arduino.h>

#include "../communication/BluetoothManager.h"

// Mission states. The whole rescue is a single non-blocking state machine.
enum class SystemState : uint8_t {
    IDLE = 0,
    DISPATCH,
    FIRE_CHECK,
    SUPPRESS,
    WATER_REFILL,
    RETURN_TO_FIRE,
    SUCCESS,
    FAILED,
    FALSE_ALARM,
    RETURN,
    ERROR,
    STOPPED,
};

// Owns the current state, its entry timestamp and the outgoing status text.
// Transitions are requested by RescueController; this class only records them
// and emits the matching STATUS message.
class StateManager {
   public:
    void begin(BluetoothManager& bluetooth);

    void enter(SystemState state, uint32_t now);

    SystemState state() const { return state_; }
    uint32_t enteredAt() const { return enteredAt_; }
    uint32_t elapsed(uint32_t now) const { return now - enteredAt_; }
    bool is(SystemState state) const { return state_ == state; }
    bool isMissionActive() const;

    // True only on the loop where the state was entered.
    bool justEntered() const { return justEntered_; }
    void clearJustEntered() { justEntered_ = false; }

    const char* stateName() const;
    static const char* stateName(SystemState state);

    // Emits STATUS:<name> for states that map onto a protocol status.
    void announce();

   private:
    BluetoothManager* bluetooth_ = nullptr;
    SystemState state_ = SystemState::IDLE;
    uint32_t enteredAt_ = 0;
    bool justEntered_ = true;
};
