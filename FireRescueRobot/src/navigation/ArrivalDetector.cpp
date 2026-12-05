#include "ArrivalDetector.h"

void ArrivalDetector::begin(uint8_t expectedBars, bool enabled, uint32_t now) {
    expected_ = expectedBars;
    bars_ = 0;
    enabled_ = enabled;
    // Mark the run as started immediately: bench mode never calls update(),
    // and an armed detector is required before any bar can be counted.
    started_ = true;
    startedAt_ = now;
    armed_ = false;
    armTiming_ = false;
    armSince_ = 0;

    inBar_ = false;
    barSince_ = 0;
    barCounted_ = false;

    gapActive_ = false;
    gapSince_ = 0;
    gapConfirmed_ = true;  // the first bar needs no gap before it

    whiteActive_ = false;
    whiteSince_ = 0;

    result_ = enabled ? Result::RUNNING : Result::DISABLED;
}

void ArrivalDetector::update(uint32_t now, bool allBlack, bool anyBlack) {
    if (!enabled_ || result_ != Result::RUNNING) return;

    if ((now - startedAt_) >= cfg::ARRIVAL_TIMEOUT_MS) {
        result_ = Result::TIMEOUT;
        return;
    }

    // Arming: a sustained thin line proves the robot has left the junction and
    // settled onto the driveway before any stop bar can trigger arrival.
    if (!armed_) {
        if (!allBlack && anyBlack) {
            if (!armTiming_) {
                armTiming_ = true;
                armSince_ = now;
            }
            if ((now - armSince_) >= cfg::ARRIVAL_ARM_MS) {
                armed_ = true;
            }
        } else if (allBlack) {
            armTiming_ = false;
        }
    }

    if (allBlack) {
        // Inside a wide band. The end-of-driveway timer must not run here.
        whiteActive_ = false;
        gapActive_ = false;

        if (!armed_) {
            inBar_ = true;
            barSince_ = now;
            barCounted_ = true;  // ignore the band we are sitting on
            return;
        }

        if (!inBar_) {
            inBar_ = true;
            barSince_ = now;
            barCounted_ = false;
        }

        // Stop-bar mode: when no bar code is expected (code 0), a horizontal
        // stop bar across the end of the driveway triggers immediate arrival.
        if (cfg::ARRIVAL_STOP_ON_BAR && expected_ == 0) {
            if ((now - barSince_) >= cfg::ARRIVAL_STOP_BAR_MS) {
                result_ = Result::ARRIVED;
            }
            return;
        }

        // Count a bar once it has been under the sensor long enough and a
        // proper white gap separated it from the previous bar.
        if (!barCounted_ && gapConfirmed_ &&
            (now - barSince_) >= cfg::BAR_MIN_MS) {
            barCounted_ = true;
            gapConfirmed_ = false;
            if (bars_ < 255) ++bars_;
        }
        return;
    }

    if (inBar_) {
        // Leaving a bar starts the mandatory white gap.
        inBar_ = false;
        barCounted_ = false;
        gapActive_ = true;
        gapSince_ = now;
        gapConfirmed_ = false;
    }

    if (gapActive_ && (now - gapSince_) >= cfg::GAP_MIN_MS) {
        gapActive_ = false;
        gapConfirmed_ = true;
    }

    if (!anyBlack) {
        if (!whiteActive_) {
            whiteActive_ = true;
            whiteSince_ = now;
        }
        if ((now - whiteSince_) >= cfg::ARRIVAL_END_MS) {
            endDriveway();
        }
        // Keep the gap timer running even while fully white: the gap and the
        // driveway end are independent conditions.
        if (gapActive_ && (now - gapSince_) >= cfg::GAP_MIN_MS) {
            gapActive_ = false;
            gapConfirmed_ = true;
        }
    } else {
        whiteActive_ = false;
    }
}

void ArrivalDetector::injectBar() {
    if (!enabled_ || result_ != Result::RUNNING) return;
    if (bars_ < 255) ++bars_;
}

void ArrivalDetector::injectEnd() {
    if (!enabled_ || result_ != Result::RUNNING) return;
    endDriveway();
}

void ArrivalDetector::endDriveway() {
    result_ = (bars_ == expected_) ? Result::ARRIVED
                                   : Result::WRONG_DESTINATION;
}
