#pragma once

#include <stdint.h>

#include "../config/RobotConfig.h"

// Pure band detector: reports one event per wide black band.
//
// No Arduino calls, so the exact shipping logic runs under test/host.
//
// Four independent guards prevent one junction from being counted twice:
//   1. a band must persist for cfg::JUNCTION_CONFIRM_MS   (rejects line seams)
//   2. bands closer than cfg::JUNCTION_COOLDOWN_MS merge  (rejects chatter)
//   3. the band the robot is standing on must clear before the next count
//   4. while suppressed, all bands are ignored
class BandDetector {
   public:
    void reset(uint32_t now, bool currentlyOnBand);

    // One sample per loop. Returns true exactly once per new confirmed band.
    bool update(uint32_t now, bool allBlack);

    // Ignore bands until `time`. Arms guard 3 when the robot is on a band.
    void suppressUntil(uint32_t time, bool currentlyOnBand);

    uint16_t count() const { return count_; }

    // Bench injection: counts as one band without any physical edge.
    void inject(uint32_t now);

   private:
    uint16_t count_ = 0;
    bool inBand_ = false;
    bool awaitingExit_ = false;
    uint32_t bandSince_ = 0;
    uint32_t lastBandAt_ = 0;
    uint32_t suppressUntil_ = 0;
    bool hasSeenBand_ = false;
};
