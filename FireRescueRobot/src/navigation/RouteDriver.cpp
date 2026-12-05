#include "RouteDriver.h"

RouteDriver::RouteDriver(LineSensor& sensor, MotorController& motors,
                         LineFollower& follower, JunctionController& junctions,
                         ArrivalDetector& arrival)
    : sensor_(sensor),
      motors_(motors),
      follower_(follower),
      junctions_(junctions),
      arrival_(arrival) {}

void RouteDriver::begin(const nav::Route& route, navmap::Dir startHeading,
                        uint32_t now) {
    // The route object is owned by the caller and must outlive the driver run.
    route_ = &route;
    legIndex_ = 0;
    currentNode_ = route.start;
    heading_ = startHeading;
    event_ = Event::RUNNING;
    centerSeen_ = false;

    follower_.begin();
    junctions_.begin();

    if (route.count == 0) {
        phase_ = Phase::DONE;
        event_ = Event::ARRIVED;
        return;
    }

    beginLeg(now);
}

RouteDriver::Event RouteDriver::finish(Event event) {
    motors_.stop();
    follower_.stop();
    phase_ = Phase::DONE;
    event_ = event;
    return event;
}

void RouteDriver::beginLeg(uint32_t now) {
    legSince_ = now;
    phaseSince_ = now;
    centerSeen_ = false;

    const nav::RouteLeg& leg = route_->legs[legIndex_];

    // Sitting still over a junction (or at the start node). A rotation must
    // happen before the line can be picked up in the new direction.
    if (leg.turn == navmap::Turn::STRAIGHT) {
        motors_.stop();
        phase_ = Phase::DRIVE;
        follower_.clearLineLost();
        follower_.setBaseSpeed(cfg::BASE_SPEED);
        // Do not blind the detector on the first leg: a junction close to the
        // start would otherwise be driven past during the cooldown.
        if (legIndex_ > 0) {
            junctions_.suppressFor(cfg::JUNCTION_COOLDOWN_MS);
        }
        return;
    }

    // For 90 degree turns at a crossing, pull forward briefly so the wheel
    // pivot axle aligns over the intersection before rotating. Skip for 180
    // degree turns at dead ends where the robot is already past the line end.
    if (!benchMode_ && leg.turn != navmap::Turn::BACK &&
        cfg::JUNCTION_ADVANCE_MS > 0) {
        phase_ = Phase::TURN_ADVANCE;
        motors_.forward(cfg::JUNCTION_ADVANCE_SPEED);
        return;
    }

    motors_.stop();
    phase_ = Phase::TURN_SETTLE;
}

void RouteDriver::beginArrival(uint32_t now) {
    phase_ = Phase::ARRIVING;
    phaseSince_ = now;
    arrival_.begin(navmap::arrivalCode(route_->goal), cfg::ARRIVAL_CODE_ENABLED, now);
    follower_.setBaseSpeed(cfg::ARRIVAL_SPEED);
    follower_.clearLineLost();
    // Junction detection stays off for the whole driveway: every wide band
    // here is an arrival bar, not a junction.
    junctions_.suppressFor(cfg::SUPPRESS_FOREVER_MS);
}

// Reacquiring after a turn means getting off the junction and onto a *thin*
// line. While the array is still over the black crossing every channel reads
// black, which is not a line to follow. Anything narrower than all-black is a
// usable line (a printed line can cover 2-3 of the five channels).
bool RouteDriver::thinLineVisible() const {
    return sensor_.lineVisible() && !junctions_.onJunction();
}

void RouteDriver::updateArrival(uint32_t now) {
    // On the bench the driveway bars arrive as SIM:BAR / SIM:END commands, so
    // the sensor must not be sampled (there is no printed driveway).
    if (!benchMode_) {
        // Require all 5 channels black (0x1F) when JUNCTION_SIDE_DETECT is
        // false, or 4+ channels when side-detect is enabled.
        const bool stopBarPattern =
            (cfg::ARRIVAL_STOP_ON_BAR && arrival_.expected() == 0)
                ? (cfg::JUNCTION_SIDE_DETECT ? (sensor_.blackCount() >= 4)
                                             : sensor_.allBlack())
                : sensor_.allBlack();
        if (stopBarPattern) {
            // Hold straight across the stop bar while confirming.
            motors_.forward(cfg::JUNCTION_CREEP_SPEED);
        } else if (sensor_.lineVisible()) {
            // Track the 2-strip driveway line normally until the stop bar.
            follower_.update();
        } else {
            // At the physical end of a driveway (all-white), hold straight
            // instead of swerving sideways while ArrivalDetector finishes.
            motors_.forward(cfg::ARRIVAL_SPEED);
        }
        arrival_.update(now, stopBarPattern, sensor_.lineVisible());
    }

    if (arrival_.finished()) {
        switch (arrival_.result()) {
            case ArrivalDetector::Result::ARRIVED:
            case ArrivalDetector::Result::DISABLED:
                currentNode_ = route_->goal;
                finish(Event::ARRIVED);
                break;
            case ArrivalDetector::Result::WRONG_DESTINATION:
                finish(Event::WRONG_DESTINATION);
                break;
            default:
                finish(Event::TIMEOUT);
                break;
        }
        return;
    }
}

RouteDriver::Event RouteDriver::update(uint32_t now) {
    if (phase_ == Phase::DONE) return event_;

    const nav::RouteLeg& leg = route_->legs[legIndex_];

    switch (phase_) {
        case Phase::TURN_ADVANCE:
            if ((now - phaseSince_) >= cfg::JUNCTION_ADVANCE_MS) {
                motors_.stop();
                phase_ = Phase::TURN_SETTLE;
                phaseSince_ = now;
            }
            break;

        case Phase::TURN_SETTLE:
            if (!benchMode_ && (now - phaseSince_) < cfg::JUNCTION_SETTLE_MS) break;
            phaseSince_ = now;
            centerSeen_ = false;
            if (leg.turn == navmap::Turn::BACK) {
                phase_ = Phase::TURN_180;
                motors_.turnRight(cfg::TURN_SPEED);
            } else if (leg.turn == navmap::Turn::LEFT) {
                phase_ = Phase::TURN_ROTATE;
                motors_.turnLeft(cfg::TURN_SPEED);
            } else {
                phase_ = Phase::TURN_ROTATE;
                motors_.turnRight(cfg::TURN_SPEED);
            }
            break;

        case Phase::TURN_ROTATE:
            if ((now - phaseSince_) >= (benchMode_ ? 0 : cfg::TURN_90_MS)) {
                heading_ = leg.dir;
                phase_ = Phase::DRIVE;
                legSince_ = now;
                centerSeen_ = false;
                follower_.clearLineLost();
                follower_.setBaseSpeed(cfg::BASE_SPEED);
                // Short post-turn guard (Guard 3 also requires exiting any band
                // still under the sensor) so close next junctions are not missed.
                junctions_.suppressFor(120);
            }
            break;

        case Phase::TURN_180:
            if ((now - phaseSince_) >= (benchMode_ ? 0 : cfg::TURN_180_MS)) {
                heading_ = leg.dir;
                phase_ = Phase::DRIVE;
                legSince_ = now;
                centerSeen_ = false;
                follower_.clearLineLost();
                follower_.setBaseSpeed(cfg::BASE_SPEED);
                // Leaving a dead-end driveway: the junction is immediately
                // ahead of the front sensor, so do NOT blind the detector with
                // a cooldown timer (0 ms suppression still arms Guard 3 if
                // already on a band, without clearing bench-injected events).
                junctions_.suppressFor(0);
            }
            break;

        case Phase::TURN_REACQUIRE:
            if (benchMode_) {
                heading_ = leg.dir;
                phase_ = Phase::DRIVE;
                legSince_ = now;
                follower_.clearLineLost();
                follower_.setBaseSpeed(cfg::BASE_SPEED);
                break;
            }

            // Creep forward off the junction until a normal thin line shows up.
            if (thinLineVisible()) {
                if (!centerSeen_) {
                    centerSeen_ = true;
                    centerSeenAt_ = now;
                }
                motors_.stop();
                if ((now - centerSeenAt_) >= cfg::JUNCTION_TURN_CONFIRM_MS) {
                    heading_ = leg.dir;
                    phase_ = Phase::DRIVE;
                    legSince_ = now;
                    follower_.clearLineLost();
                    follower_.setBaseSpeed(cfg::BASE_SPEED);
                    junctions_.suppressFor(cfg::JUNCTION_COOLDOWN_MS);
                }
            } else {
                centerSeen_ = false;
                motors_.forward(cfg::REACQUIRE_SPEED);
            }
            if ((now - phaseSince_) >= cfg::REACQUIRE_MS) {
                return finish(Event::LINE_LOST);
            }
            break;

        case Phase::DRIVE: {
            if ((now - legSince_) >= cfg::LEG_TIMEOUT_MS) {
                return finish(Event::TIMEOUT);
            }

            if (legIndex_ + 1 >= route_->count) {
                beginArrival(now);
                break;
            }

            if (!benchMode_) {
                if (junctions_.onJunction()) {
                    // Slow down straight as soon as the sensor hits a junction
                    // pattern so the robot does not overshoot at full speed or
                    // steer into a T-branch while waiting for JUNCTION_CONFIRM_MS.
                    follower_.clearLineLost();
                    motors_.forward(cfg::JUNCTION_CREEP_SPEED);
                } else {
                    follower_.update();
                }
            }

            junctions_.update(now);
            if (junctions_.takeDetected()) {
                motors_.stop();
                currentNode_ = leg.to;
                heading_ = leg.dir;
                ++legIndex_;
                beginLeg(now);
            }
            break;
        }

        case Phase::ARRIVING:
            updateArrival(now);
            break;

        default:
            break;
    }

    return event_;
}

void RouteDriver::abort() {
    motors_.stop();
    follower_.stop();
    phase_ = Phase::DONE;
}

void RouteDriver::resetPosition(navmap::NodeId node, navmap::Dir heading) {
    abort();
    route_ = nullptr;
    legIndex_ = 0;
    currentNode_ = node;
    heading_ = heading;
    event_ = Event::RUNNING;
    centerSeen_ = false;
    junctions_.begin();
}

const char* RouteDriver::phaseTag() const {
    switch (phase_) {
        case Phase::TURN_ADVANCE: return "ADV";
        case Phase::TURN_SETTLE: return "SET";
        case Phase::TURN_ROTATE: return "R90";
        case Phase::TURN_180: return "R180";
        case Phase::TURN_REACQUIRE: return "REC";
        case Phase::DRIVE: return "DRV";
        case Phase::ARRIVING: return "ARR";
        case Phase::DONE:
        default:
            return "DNE";
    }
}
