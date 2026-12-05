#pragma once

#include <stdint.h>

#include "../config/RobotConfig.h"

// Counts wide black bars on a dead-end driveway and detects the end of the
// line. Pure logic (no Arduino calls) so it can be unit tested on the host.
//
// The detector is fed one sample per control loop:
//   allBlack : every channel sees black  -> a wide bar
//   anyBlack : at least one channel sees black -> the line still exists
//
// Two bars separated by less than cfg::GAP_MIN_MS of white are treated as one
// bar: the sensor physically cannot tell them apart.
//
// The driveway ends when no channel sees black for cfg::ARRIVAL_END_MS.
// Consequently the gap between bars must be short enough that the robot
// crosses it well within that window (see docs/map.md).
class ArrivalDetector {
   public:
    enum class Result : uint8_t {
        RUNNING = 0,
        ARRIVED,
        WRONG_DESTINATION,
        TIMEOUT,
        DISABLED,
    };

    void begin(uint8_t expectedBars, bool enabled, uint32_t now);

    void update(uint32_t now, bool allBlack, bool anyBlack);

    Result result() const { return result_; }
    uint8_t bars() const { return bars_; }
    uint8_t expected() const { return expected_; }
    bool finished() const { return result_ != Result::RUNNING; }

    // Bench mode: feed one bar / the end of the driveway directly instead of
    // relying on hand-timed line patterns. Ignored once finished.
    void injectBar();
    void injectEnd();

   private:
    void endDriveway();

    uint8_t expected_ = 0;
    uint8_t bars_ = 0;
    bool enabled_ = true;
    bool started_ = true;
    uint32_t startedAt_ = 0;

    // Bars only count after the array has seen a normal thin line for
    // ARRIVAL_ARM_MS. This stops the junction band or a brief post-turn wobble
    // from immediately triggering arrival.
    bool armed_ = false;
    bool armTiming_ = false;
    uint32_t armSince_ = 0;

    bool inBar_ = false;
    uint32_t barSince_ = 0;
    bool barCounted_ = false;

    // White seen since the last bar. A new bar is only accepted once the gap
    // has lasted cfg::GAP_MIN_MS.
    bool gapActive_ = false;
    uint32_t gapSince_ = 0;
    bool gapConfirmed_ = false;

    bool whiteActive_ = false;
    uint32_t whiteSince_ = 0;

    Result result_ = Result::RUNNING;
};
