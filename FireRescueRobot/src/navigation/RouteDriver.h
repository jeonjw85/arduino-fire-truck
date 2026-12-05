#pragma once

#include <Arduino.h>

#include "../config/MapConfig.h"
#include "../control/MotorController.h"
#include "../sensors/LineSensor.h"
#include "ArrivalDetector.h"
#include "JunctionController.h"
#include "LineFollower.h"
#include "PathPlanner.h"

// Executes a planned route: follows the line, stops and turns at each junction
// listed in the route, and finishes with arrival-code counting on the final
// driveway.
//
// The driver never chooses a direction on its own. Every turn comes from the
// route produced by PathPlanner, which in turn comes from the map table.
class RouteDriver {
   public:
    enum class Event : uint8_t {
        RUNNING = 0,
        ARRIVED,
        WRONG_DESTINATION,
        LINE_LOST,
        TIMEOUT,
    };

    RouteDriver(LineSensor& sensor, MotorController& motors,
                LineFollower& follower, JunctionController& junctions,
                ArrivalDetector& arrival);

    void begin(const nav::Route& route, navmap::Dir startHeading, uint32_t now);

    // Bench mode: no line following and no line-lost failures. Junction and
    // arrival events must be injected through the SIM:* commands instead.
    void setBenchMode(bool enabled) { benchMode_ = enabled; }
    bool benchMode() const { return benchMode_; }

    Event update(uint32_t now);

    // Stops the motors and freezes the driver.
    void abort();

    // Declares where the robot is without driving. Used by HOME: the operator
    // physically placed the robot at the station, so the driver state must be
    // synchronised or a later refill could think it is already at the water
    // station.
    void resetPosition(navmap::NodeId node, navmap::Dir heading);

    bool running() const { return phase_ != Phase::DONE; }
    navmap::NodeId currentNode() const { return currentNode_; }
    navmap::Dir heading() const { return heading_; }
    uint8_t legIndex() const { return legIndex_; }
    Event event() const { return event_; }

    // Short phase tag for debug telemetry: ADV SET R90 R180 REC DRV ARR DNE.
    const char* phaseTag() const;

   private:
    enum class Phase : uint8_t {
        TURN_ADVANCE = 0,
        TURN_SETTLE,
        TURN_ROTATE,
        TURN_180,
        TURN_REACQUIRE,
        DRIVE,
        ARRIVING,
        DONE,
    };

    Event finish(Event event);
    void beginLeg(uint32_t now);
    void beginArrival(uint32_t now);
    void updateArrival(uint32_t now);
    // True when the centre channel sees black but the array is NOT sitting on
    // a wide band (i.e. a normal thin line, not a junction).
    bool thinLineVisible() const;

    LineSensor& sensor_;
    MotorController& motors_;
    LineFollower& follower_;
    JunctionController& junctions_;
    ArrivalDetector& arrival_;

    const nav::Route* route_ = nullptr;
    uint8_t legIndex_ = 0;
    navmap::NodeId currentNode_ = navmap::FIRE_STATION;
    navmap::Dir heading_ = navmap::Dir::NONE;

    Phase phase_ = Phase::DONE;
    uint32_t phaseSince_ = 0;
    uint32_t legSince_ = 0;
    bool centerSeen_ = false;
    uint32_t centerSeenAt_ = 0;
    Event event_ = Event::RUNNING;
    bool benchMode_ = false;
};
