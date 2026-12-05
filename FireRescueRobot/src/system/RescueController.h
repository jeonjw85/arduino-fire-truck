#pragma once

#include <Arduino.h>

#include "../communication/BluetoothManager.h"
#include "../config/MapConfig.h"
#include "../config/RobotConfig.h"
#include "../control/MotorController.h"
#include "../control/PumpController.h"
#include "../navigation/ArrivalDetector.h"
#include "../navigation/JunctionController.h"
#include "../navigation/LineFollower.h"
#include "../navigation/MapManager.h"
#include "../navigation/PathPlanner.h"
#include "../navigation/RouteDriver.h"
#include "../sensors/FlameSensor.h"
#include "../sensors/LineSensor.h"
#include "../sensors/WaterLevelSensor.h"
#include "StateManager.h"

// Mission orchestration: turns a FIRE report into a complete non-blocking
// rescue sequence and reports the outcome over Bluetooth.
class RescueController {
   public:
    struct Deps {
        BluetoothManager& bluetooth;
        StateManager& states;
        navmap::MapManager& map;
        LineSensor& lineSensor;
        FlameSensor& flame;
        WaterLevelSensor& water;
        MotorController& motors;
        PumpController& pump;
        LineFollower& follower;
        JunctionController& junctions;
        ArrivalDetector& arrival;
        RouteDriver& route;
    };

    RescueController(Deps deps);

    void begin();

    // Main state machine step. Call once per loop, after sensors and after the
    // pump safety check.
    void update(uint32_t now);

    // Handles a parsed Bluetooth command.
    void handleCommand(const Command& command, uint32_t now);

    SystemState state() const { return deps_.states.state(); }
    bool awaitingReset() const { return awaitReset_; }

   private:
    enum class RefillPhase : uint8_t { TRAVELLING, WAITING, DONE };
    enum class HomeParkPhase : uint8_t { NONE, SETTLING, TURNING };

    // State handlers.
    void updateDispatch(uint32_t now);
    void updateFireCheck(uint32_t now);
    void updateSuppress(uint32_t now);
    void updateWaterRefill(uint32_t now);
    void updateReturnToFire(uint32_t now);
    void updateReturn(uint32_t now);
    void updateTerminal(uint32_t now);
    void updateStoppedOrError();

    // Helpers.
    void startMission(navmap::NodeId target, uint32_t now);
    void onRouteEvent(RouteDriver::Event event, uint32_t now);
    void enterError(const char* code, uint32_t now);
    void enterStopped(uint32_t now);
    void finishMission(const char* result, SystemState terminal, uint32_t now);
    void beginSuppression(uint32_t now);
    void beginRefill(uint32_t now);
    void clearSimulations();

    // True when the mission must treat the tank as empty. With the sensor
    // disabled (cfg::WATER_SENSOR_ENABLED = false) the tank always counts as
    // full, except for an explicit bench simulation.
    bool waterLow() const;

    // Drives one step of the sweep/aim pattern used in FIRE_CHECK.
    void runAimSweep(uint32_t now);

    Deps deps_;

    // Mission context.
    navmap::NodeId missionTarget_ = navmap::FIRE_STATION;
    nav::Route outbound_;
    nav::Route scratch_;
    navmap::Dir heading_ = navmap::START_HEADING;
    uint32_t missionStartedAt_ = 0;
    bool positionKnown_ = false;
    bool awaitReset_ = false;

    // Fire check sweep.
    uint8_t aimSteps_ = 0;
    uint32_t aimStopAt_ = 0;
    bool aiming_ = false;
    bool flameSeen_ = false;  // latched during the sweep

    // Suppression.
    uint8_t pumpAttempts_ = 0;
    uint32_t pumpRetryAt_ = 0;
    bool pumpRetryPending_ = false;

    // Refill.
    RefillPhase refillPhase_ = RefillPhase::DONE;
    uint32_t refillWaitSince_ = 0;
    bool refillFull_ = false;
    uint32_t refillFullAt_ = 0;

    // Return-to-home final 180° turnaround so the robot parks facing forward
    // (START_HEADING) and ready for the next dispatch.
    HomeParkPhase homeParkPhase_ = HomeParkPhase::NONE;
    uint32_t homeParkSince_ = 0;

    // Terminal states hold briefly so RESULT is transmitted before RETURN.
    static constexpr uint32_t TERMINAL_HOLD_MS = 500;
};
