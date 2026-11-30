#include "BandDetector.h"

void BandDetector::reset(uint32_t now, bool currentlyOnBand) {
    count_ = 0;
    inBand_ = currentlyOnBand;
    bandSince_ = now;
    lastBandAt_ = 0;
    suppressUntil_ = 0;
    hasSeenBand_ = false;
    // A band already under the sensor when the run starts is not a new band.
    awaitingExit_ = currentlyOnBand;
}

void BandDetector::suppressUntil(uint32_t time, bool currentlyOnBand) {
    suppressUntil_ = time;
    inBand_ = currentlyOnBand;
    awaitingExit_ = currentlyOnBand;
}

bool BandDetector::update(uint32_t now, bool allBlack) {
    const bool suppressed = static_cast<int32_t>(now - suppressUntil_) < 0;

    // Guard 3: the band the robot is already standing on must clear first.
    // A fresh band starts only on the white->black edge *after* that exit;
    // the remainder of the original band must not restart the timer.
    if (awaitingExit_) {
        if (allBlack) {
            inBand_ = true;
            return false;
        }
        awaitingExit_ = false;
        inBand_ = false;
        bandSince_ = 0;
    }

    if (suppressed) {
        if (allBlack) {
            // A band entered while suppressed must clear before a new band can
            // be counted, preventing a stale bandSince_ from triggering Guard 1
            // the instant suppression ends.
            inBand_ = true;
            awaitingExit_ = true;
        } else {
            inBand_ = false;
            bandSince_ = 0;
        }
        return false;
    }

    if (!allBlack) {
        inBand_ = false;
        bandSince_ = 0;
        return false;
    }

    if (!inBand_) {
        inBand_ = true;
        bandSince_ = now;
        return false;
    }

    // Guard 1: the band must be wide (persist for a minimum time).
    if ((now - bandSince_) < cfg::JUNCTION_CONFIRM_MS) return false;

    // Guard 2: two bands closer than the cooldown are one band.
    if (hasSeenBand_ && (now - lastBandAt_) < cfg::JUNCTION_COOLDOWN_MS) {
        return false;
    }

    lastBandAt_ = now;
    hasSeenBand_ = true;
    // Stay on the band: require an exit before the next count.
    awaitingExit_ = true;
    ++count_;
    return true;
}

void BandDetector::inject(uint32_t now) {
    lastBandAt_ = now;
    hasSeenBand_ = true;
    // Injected events have no physical band to exit, so do not arm guard 3.
    awaitingExit_ = false;
    ++count_;
}
