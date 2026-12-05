#include "RescueController.h"

RescueController::RescueController(Deps deps) : deps_(deps) {}

void RescueController::begin() {
    deps_.states.begin(deps_.bluetooth);
    positionKnown_ = false;
    awaitReset_ = false;
    homeParkPhase_ = HomeParkPhase::NONE;
    missionTarget_ = navmap::FIRE_STATION;
    deps_.pump.off();
    deps_.motors.stop();
}

void RescueController::clearSimulations() {
    deps_.lineSensor.setSimulatedMask(LineSensor::SIM_NONE);
    deps_.flame.clearSimulation();
    flameSeen_ = false;
    deps_.water.clearSimulation();
}

// ---------------------------------------------------------------------------
// Command handling
// ---------------------------------------------------------------------------

void RescueController::handleCommand(const Command& command, uint32_t now) {
    switch (command.type) {
        case Command::Type::FIRE:
            if (!positionKnown_) {
                deps_.bluetooth.sendError("POSITION_UNKNOWN");
                return;
            }
            // Only IDLE may dispatch. Terminal states (SUCCESS/FAILED/
            // FALSE_ALARM) still have a pending trip home, and STOPPED/ERROR
            // require an explicit RESET.
            if (!deps_.states.is(SystemState::IDLE)) {
                deps_.bluetooth.sendError("BUSY");
                return;
            }
            startMission(command.target, now);
            break;

        case Command::Type::STOP:
            enterStopped(now);
            break;

        case Command::Type::STATUS:
            deps_.bluetooth.sendStatus(deps_.states.stateName());
            break;

        case Command::Type::HOME: {
            const bool alreadyIdle = deps_.states.is(SystemState::IDLE);
            deps_.pump.off();
            deps_.route.abort();
            deps_.motors.clearInhibit();
            clearSimulations();
            positionKnown_ = true;
            awaitReset_ = false;
            homeParkPhase_ = HomeParkPhase::NONE;
            // Documented placement: fire station, driveway pointing west.
            heading_ = navmap::START_HEADING;
            deps_.route.resetPosition(navmap::FIRE_STATION, heading_);
            deps_.states.enter(SystemState::IDLE, now);
            if (alreadyIdle) deps_.states.announce();
            deps_.bluetooth.debug("POSITION=HOME");
            break;
        }

        case Command::Type::RESET: {
            const bool alreadyIdle = deps_.states.is(SystemState::IDLE);
            deps_.pump.off();
            deps_.motors.clearInhibit();
            clearSimulations();
            awaitReset_ = false;
            homeParkPhase_ = HomeParkPhase::NONE;
            // RESET does not know where the robot is; require HOME again and
            // clear the stale navigation state.
            positionKnown_ = false;
            deps_.route.resetPosition(navmap::FIRE_STATION, heading_);
            deps_.states.enter(SystemState::IDLE, now);
            if (alreadyIdle) deps_.states.announce();
            break;
        }

        case Command::Type::REFILL_DONE:
            if (deps_.states.is(SystemState::WATER_REFILL) &&
                refillPhase_ == RefillPhase::WAITING) {
                refillPhase_ = RefillPhase::DONE;
                deps_.bluetooth.debug("REFILL=DONE");
            } else {
                deps_.bluetooth.sendError("BAD_COMMAND");
            }
            break;

        case Command::Type::DEBUG_ON:
            deps_.bluetooth.setDebugEnabled(true);
            break;

        case Command::Type::DEBUG_OFF:
            deps_.bluetooth.setDebugEnabled(false);
            break;

        // ---- bench simulation ---------------------------------------------
        case Command::Type::SIM_JUNCTION:
            deps_.junctions.inject();
            break;

        case Command::Type::SIM_LINE:
            deps_.lineSensor.setSimulatedMask(command.value);
            break;

        case Command::Type::SIM_FLAME:
            // 1/2/3 are accepted as "present" for compatibility with the
            // former two-sensor bench scripts.
            if (command.value == 0) {
                deps_.flame.clearSimulation();
            } else {
                deps_.flame.simulate(true);
            }
            break;

        case Command::Type::SIM_WATER:
            if (command.value == 1) {
                deps_.water.simulate(0);
            } else {
                deps_.water.clearSimulation();
            }
            break;

        case Command::Type::SIM_CLEAR:
            clearSimulations();
            break;

        case Command::Type::SIM_BAR:
            deps_.arrival.injectBar();
            break;

        case Command::Type::SIM_END:
            deps_.arrival.injectEnd();
            break;

        case Command::Type::BENCH:
            // Bench mode disables line chasing and line-lost failures; the
            // route is advanced with SIM:JUNCTION / SIM:BAR / SIM:END.
            deps_.route.setBenchMode(command.value == 1);
            deps_.bluetooth.debug(command.value == 1 ? "BENCH=1" : "BENCH=0");
            break;

        default:
            deps_.bluetooth.sendError("BAD_COMMAND");
            break;
    }
}

// ---------------------------------------------------------------------------
// Mission setup
// ---------------------------------------------------------------------------

void RescueController::startMission(navmap::NodeId target, uint32_t now) {
    if (deps_.map.validate() != navmap::MapStatus::OK) {
        enterError("MAP_INVALID", now);
        return;
    }

    missionTarget_ = target;
    missionStartedAt_ = now;
    pumpAttempts_ = 0;
    pumpRetryPending_ = false;
    refillPhase_ = RefillPhase::DONE;
    refillFull_ = false;
    homeParkPhase_ = HomeParkPhase::NONE;
    aimSteps_ = 0;
    aiming_ = false;
    flameSeen_ = false;
    deps_.pump.off();

    if (!nav::PathPlanner::plan(navmap::FIRE_STATION, target, heading_,
                                outbound_)) {
        enterError("NO_ROUTE", now);
        return;
    }

    deps_.bluetooth.sendAck(target);
    deps_.states.enter(SystemState::DISPATCH, now);
    deps_.route.begin(outbound_, heading_, now);
}

void RescueController::onRouteEvent(RouteDriver::Event event, uint32_t now) {
    switch (event) {
        case RouteDriver::Event::ARRIVED:
            heading_ = deps_.route.heading();

            if (deps_.states.is(SystemState::DISPATCH)) {
                deps_.states.enter(SystemState::FIRE_CHECK, now);
                aimSteps_ = 0;
                aiming_ = false;
                flameSeen_ = false;

            } else if (deps_.states.is(SystemState::WATER_REFILL)) {
                refillPhase_ = RefillPhase::WAITING;
                refillWaitSince_ = now;
                refillFull_ = false;
                deps_.bluetooth.debug("REFILL=WAIT");

            } else if (deps_.states.is(SystemState::RETURN_TO_FIRE)) {
                deps_.states.enter(SystemState::SUPPRESS, now);
                // A refill grants a fresh suppression budget; otherwise the
                // second round would fail on the first timeout check.
                beginSuppression(now);

            } else if (deps_.states.is(SystemState::RETURN)) {
                // Robot arrived at FIRE_STATION facing inward (opposite of
                // START_HEADING). Turn 180° in place so it parks facing
                // forward (START_HEADING) ready for the next dispatch.
                if (deps_.route.benchMode() ||
                    heading_ == navmap::START_HEADING) {
                    heading_ = navmap::START_HEADING;
                    deps_.route.resetPosition(navmap::FIRE_STATION, heading_);
                    homeParkPhase_ = HomeParkPhase::NONE;
                    positionKnown_ = true;
                    deps_.states.enter(SystemState::IDLE, now);
                } else {
                    deps_.motors.stop();
                    homeParkPhase_ = HomeParkPhase::SETTLING;
                    homeParkSince_ = now;
                }
            }
            break;

        case RouteDriver::Event::WRONG_DESTINATION:
            enterError("WRONG_DESTINATION", now);
            break;

        case RouteDriver::Event::LINE_LOST:
            enterError("LINE_LOST", now);
            break;

        case RouteDriver::Event::TIMEOUT:
            enterError("MISSION_TIMEOUT", now);
            break;

        default:
            break;
    }
}

void RescueController::enterError(const char* code, uint32_t now) {
    deps_.pump.off();
    deps_.route.abort();
    deps_.motors.emergencyStop();
    homeParkPhase_ = HomeParkPhase::NONE;
    // The robot is now stranded somewhere on the course. Require an explicit
    // HOME before any further dispatch, otherwise the next route would be
    // planned from the wrong node.
    positionKnown_ = false;
    deps_.bluetooth.sendError(code);
    deps_.states.enter(SystemState::ERROR, now);
    awaitReset_ = true;
}

void RescueController::enterStopped(uint32_t now) {
    deps_.pump.off();
    deps_.route.abort();
    deps_.motors.emergencyStop();
    homeParkPhase_ = HomeParkPhase::NONE;
    positionKnown_ = false;
    deps_.bluetooth.sendError("STOPPED");
    deps_.states.enter(SystemState::STOPPED, now);
    awaitReset_ = true;
}

void RescueController::finishMission(const char* result, SystemState terminal,
                                     uint32_t now) {
    deps_.pump.off();
    deps_.route.abort();
    deps_.bluetooth.sendResult(result);
    deps_.states.enter(terminal, now);
}

bool RescueController::waterLow() const {
    // The water sensor is out of scope when disabled: always treat the tank as
    // full so the mission never diverts to the water station. An explicit
    // SIM:WATER series still wins so the refill path stays testable.
    if (!cfg::WATER_SENSOR_ENABLED && !deps_.water.simulated()) return false;
    return deps_.water.isLow();
}

void RescueController::beginSuppression(uint32_t now) {
    pumpAttempts_ = 0;
    pumpRetryPending_ = false;
    // Never energise the relay on an empty tank, even for one loop iteration.
    if (waterLow()) return;
    deps_.pump.on(now);
    ++pumpAttempts_;  // the first burst counts as attempt 1
}

// ---------------------------------------------------------------------------
// Fire check sweep
// ---------------------------------------------------------------------------

void RescueController::runAimSweep(uint32_t now) {
    if (aiming_) {
        if (static_cast<int32_t>(now - aimStopAt_) >= 0) {
            deps_.motors.stop();
            aiming_ = false;
        }
        return;
    }

    if (aimSteps_ >= cfg::AIM_MAX_STEPS) return;

    // Symmetric pattern R, L, L, R -> the four pulses cancel exactly.
    // The sweep is always completed before the state machine moves on, so the
    // robot finishes FIRE_CHECK facing the heading it arrived with. Without
    // that guarantee the reversed return route would be geometrically wrong.
    switch (aimSteps_) {
        case 0:
        case 3:
            deps_.motors.turnRight(cfg::TURN_SPEED);
            break;
        default:
            deps_.motors.turnLeft(cfg::TURN_SPEED);
            break;
    }
    aimStopAt_ = now + cfg::AIM_STEP_MS;
    aiming_ = true;
    ++aimSteps_;
}

// ---------------------------------------------------------------------------
// State handlers
// ---------------------------------------------------------------------------

void RescueController::updateDispatch(uint32_t now) {
    onRouteEvent(deps_.route.update(now), now);
}

void RescueController::updateFireCheck(uint32_t now) {
    // Latch a detection made at any point in the sweep. Waiting until the
    // sweep ends would drop a flame seen on the first (right) excursion once
    // FLAME_CLEAR_MS expires.
    if (deps_.flame.present()) flameSeen_ = true;

    // Hold stationary briefly on arrival so the chassis settles before firing
    // the pump (or sweeping when AIM_ENABLED is true).
    if ((now - deps_.states.enteredAt()) < 300) {
        deps_.motors.stop();
        return;
    }

    // Phase 1: optional symmetric sensor sweep (disabled when AIM_ENABLED=false).
    if (cfg::AIM_ENABLED) {
        // runAimSweep() must run until the final pulse has physically ended,
        // otherwise the robot can start spraying while still rotating.
        if (aiming_ || aimSteps_ < cfg::AIM_MAX_STEPS) {
            runAimSweep(now);
            return;
        }
    }

    // Phase 2: decide using the latch collected during the sweep.
    if (flameSeen_) {
        deps_.motors.stop();
        deps_.states.enter(SystemState::SUPPRESS, now);
        beginSuppression(now);
        return;
    }

    if ((now - deps_.states.enteredAt()) >= cfg::FIRE_CHECK_TIMEOUT_MS) {
        deps_.motors.stop();
        finishMission("FALSE_ALARM", SystemState::FALSE_ALARM, now);
    }
}

void RescueController::updateSuppress(uint32_t now) {
    // Suppression is a stationary activity: never drive while spraying.
    deps_.motors.stop();

    // Water first: the main loop already killed the pump, and it must never be
    // restarted on an empty tank.
    if (waterLow()) {
        beginRefill(now);
        return;
    }

    if (pumpRetryPending_) {
        if (!deps_.flame.present()) {
            pumpRetryPending_ = false;
            finishMission("SUCCESS", SystemState::SUCCESS, now);
            return;
        }
        if (static_cast<int32_t>(now - pumpRetryAt_) < 0) return;
        pumpRetryPending_ = false;
        ++pumpAttempts_;
        deps_.pump.on(now);
        return;
    }

    if (!deps_.pump.isOn()) {
        if (!deps_.flame.present()) {
            finishMission("SUCCESS", SystemState::SUCCESS, now);
            return;
        }
        // Every (re)start consumes one attempt, so a relay that keeps dropping
        // out cannot loop forever.
        if (pumpAttempts_ >= cfg::PUMP_MAX_ATTEMPTS) {
            finishMission("FAILED", SystemState::FAILED, now);
            return;
        }
        ++pumpAttempts_;
        deps_.pump.on(now);
        return;
    }

    // Hold at least PUMP_MIN_ON_MS per burst so an off-centre flame latched
    // during the FIRE_CHECK sweep is still sprayed instead of declaring
    // SUCCESS on the first loop after returning to centre.
    if (!deps_.flame.present() &&
        deps_.pump.onDuration(now) >= cfg::PUMP_MIN_ON_MS) {
        finishMission("SUCCESS", SystemState::SUCCESS, now);
        return;
    }

    if (deps_.pump.exceededMaxOn(now)) {
        deps_.pump.off();
        if (pumpAttempts_ >= cfg::PUMP_MAX_ATTEMPTS) {
            finishMission("FAILED", SystemState::FAILED, now);
            return;
        }
        pumpRetryPending_ = true;
        pumpRetryAt_ = now + cfg::PUMP_RETRY_DELAY_MS;
        deps_.bluetooth.debug("PUMP=RETRY");
    }
}

void RescueController::beginRefill(uint32_t now) {
    deps_.pump.off();
    const navmap::NodeId from = deps_.route.currentNode();
    deps_.route.abort();
    refillWaitSince_ = now;
    refillFull_ = false;

    // Already at the water station (second refill of the same mission):
    // no travel is needed, go straight to waiting.
    if (from == navmap::WATER_STATION) {
        refillPhase_ = RefillPhase::WAITING;
        deps_.states.enter(SystemState::WATER_REFILL, now);
        return;
    }

    if (!nav::PathPlanner::plan(from, navmap::WATER_STATION, heading_,
                                scratch_)) {
        finishMission("FAILED", SystemState::FAILED, now);
        return;
    }

    refillPhase_ = RefillPhase::TRAVELLING;
    deps_.states.enter(SystemState::WATER_REFILL, now);
    deps_.route.begin(scratch_, heading_, now);
}

void RescueController::updateWaterRefill(uint32_t now) {
    switch (refillPhase_) {
        case RefillPhase::TRAVELLING:
            onRouteEvent(deps_.route.update(now), now);
            break;

        case RefillPhase::WAITING: {
            // Refill is complete only when the sensor recovers or the
            // operator confirms. Elapsed time alone is never success.
            if (waterLow()) {
                refillFull_ = false;
                if ((now - refillWaitSince_) >= cfg::REFILL_TIMEOUT_MS) {
                    deps_.bluetooth.sendError("REFILL_TIMEOUT");
                    finishMission("FAILED", SystemState::FAILED, now);
                }
                break;
            }

            // Let the water settle before leaving.
            if (!refillFull_) {
                refillFull_ = true;
                refillFullAt_ = now;
                deps_.bluetooth.debug("REFILL=FULL");
            }
            if ((now - refillFullAt_) >= cfg::REFILL_SETTLE_MS) {
                refillPhase_ = RefillPhase::DONE;
            }
            break;
        }

        case RefillPhase::DONE: {
            // Head back to the reported house and resume suppression.
            if (!nav::PathPlanner::plan(navmap::WATER_STATION, missionTarget_,
                                        heading_, scratch_)) {
                finishMission("FAILED", SystemState::FAILED, now);
                return;
            }
            deps_.states.enter(SystemState::RETURN_TO_FIRE, now);
            deps_.route.begin(scratch_, heading_, now);
            break;
        }
    }
}

void RescueController::updateReturnToFire(uint32_t now) {
    onRouteEvent(deps_.route.update(now), now);
}

void RescueController::updateReturn(uint32_t now) {
    if (homeParkPhase_ == HomeParkPhase::SETTLING) {
        deps_.motors.stop();
        if ((now - homeParkSince_) >= cfg::JUNCTION_SETTLE_MS) {
            homeParkPhase_ = HomeParkPhase::TURNING;
            homeParkSince_ = now;
            deps_.motors.turnRight(cfg::TURN_SPEED);
        }
        return;
    }

    if (homeParkPhase_ == HomeParkPhase::TURNING) {
        if ((now - homeParkSince_) >= cfg::TURN_180_MS) {
            deps_.motors.stop();
            homeParkPhase_ = HomeParkPhase::NONE;
            heading_ = navmap::START_HEADING;
            deps_.route.resetPosition(navmap::FIRE_STATION, heading_);
            positionKnown_ = true;
            deps_.states.enter(SystemState::IDLE, now);
        }
        return;
    }

    onRouteEvent(deps_.route.update(now), now);
}

void RescueController::updateTerminal(uint32_t now) {
    if ((now - deps_.states.enteredAt()) < TERMINAL_HOLD_MS) return;

    // Prefer the recorded outbound route reversed (spec §8.2). If the mission
    // ended somewhere else (e.g. a failed refill trip), plan a fresh path home
    // instead of assuming the robot is at the house.
    const navmap::NodeId current = deps_.route.currentNode();
    bool haveRoute = false;

    if (current == outbound_.goal && outbound_.count > 0) {
        haveRoute = nav::PathPlanner::reverse(outbound_, scratch_);
    } else if (current != navmap::FIRE_STATION) {
        haveRoute = nav::PathPlanner::plan(current, navmap::FIRE_STATION,
                                           heading_, scratch_);
    }

    if (!haveRoute) {
        enterError("NO_ROUTE", now);
        return;
    }

    deps_.states.enter(SystemState::RETURN, now);
    deps_.route.begin(scratch_, heading_, now);
}

void RescueController::updateStoppedOrError() {
    // Nothing runs until HOME/RESET. Keep every output safe each loop.
    deps_.pump.off();
    deps_.motors.stop();
}

// ---------------------------------------------------------------------------
// Main step
// ---------------------------------------------------------------------------

void RescueController::update(uint32_t now) {
    // Safety outranks mission logic.
    if (deps_.pump.isOn() && waterLow()) {
        deps_.pump.off();
    }

    if (deps_.states.is(SystemState::STOPPED) ||
        deps_.states.is(SystemState::ERROR)) {
        updateStoppedOrError();
        return;
    }

    if (deps_.states.isMissionActive() &&
        (now - missionStartedAt_) >= cfg::MISSION_TIMEOUT_MS) {
        enterError("MISSION_TIMEOUT", now);
        return;
    }

    switch (deps_.states.state()) {
        case SystemState::IDLE:
            deps_.motors.stop();
            break;
        case SystemState::DISPATCH:
            updateDispatch(now);
            break;
        case SystemState::FIRE_CHECK:
            updateFireCheck(now);
            break;
        case SystemState::SUPPRESS:
            updateSuppress(now);
            break;
        case SystemState::WATER_REFILL:
            updateWaterRefill(now);
            break;
        case SystemState::RETURN_TO_FIRE:
            updateReturnToFire(now);
            break;
        case SystemState::SUCCESS:
        case SystemState::FAILED:
        case SystemState::FALSE_ALARM:
            updateTerminal(now);
            break;
        case SystemState::RETURN:
            updateReturn(now);
            break;
        default:
            break;
    }

    deps_.states.clearJustEntered();
}
