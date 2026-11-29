#include "StateManager.h"

void StateManager::begin(BluetoothManager& bluetooth) {
    bluetooth_ = &bluetooth;
    state_ = SystemState::IDLE;
    enteredAt_ = millis();
    justEntered_ = true;
}

void StateManager::enter(SystemState state, uint32_t now) {
    if (state_ == state) return;
    state_ = state;
    enteredAt_ = now;
    justEntered_ = true;
    announce();
}

bool StateManager::isMissionActive() const {
    switch (state_) {
        case SystemState::DISPATCH:
        case SystemState::FIRE_CHECK:
        case SystemState::SUPPRESS:
        case SystemState::WATER_REFILL:
        case SystemState::RETURN_TO_FIRE:
        case SystemState::RETURN:
            return true;
        default:
            return false;
    }
}

const char* StateManager::stateName() const { return stateName(state_); }

const char* StateManager::stateName(SystemState state) {
    switch (state) {
        case SystemState::IDLE: return "IDLE";
        case SystemState::DISPATCH: return "DISPATCH";
        case SystemState::FIRE_CHECK: return "FIRE_CHECK";
        case SystemState::SUPPRESS: return "SUPPRESS";
        case SystemState::WATER_REFILL: return "WATER_REFILL";
        case SystemState::RETURN_TO_FIRE: return "RETURN_TO_FIRE";
        case SystemState::SUCCESS: return "SUCCESS";
        case SystemState::FAILED: return "FAILED";
        case SystemState::FALSE_ALARM: return "FALSE_ALARM";
        case SystemState::RETURN: return "RETURN";
        case SystemState::ERROR: return "ERROR";
        case SystemState::STOPPED: return "STOPPED";
        default: return "UNKNOWN";
    }
}

void StateManager::announce() {
    if (!bluetooth_) return;
    switch (state_) {
        case SystemState::IDLE:
            bluetooth_->sendStatus("IDLE");
            break;
        case SystemState::DISPATCH:
            bluetooth_->sendStatus("DISPATCH");
            break;
        case SystemState::FIRE_CHECK:
            bluetooth_->sendStatus("FIRE_CHECK");
            break;
        case SystemState::SUPPRESS:
            bluetooth_->sendStatus("SUPPRESS");
            break;
        case SystemState::WATER_REFILL:
            bluetooth_->sendStatus("WATER_REFILL");
            break;
        case SystemState::RETURN_TO_FIRE:
            bluetooth_->sendStatus("RETURN_TO_FIRE");
            break;
        case SystemState::RETURN:
            bluetooth_->sendStatus("RETURN");
            break;
        default:
            // Terminal states send RESULT:, STOPPED/ERROR send ERROR:.
            break;
    }
}
