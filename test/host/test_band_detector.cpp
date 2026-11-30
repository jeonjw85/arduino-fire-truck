// Host tests for BandDetector — the anti-double-count logic for junctions.
//
// This is the most safety-relevant pure logic in the robot: counting one
// junction twice desynchronises the route and sends the robot to the wrong
// driveway, which is exactly the failure the design is meant to prevent.

#include <cstdio>

#include "../../FireRescueRobot/src/navigation/BandDetector.h"

namespace {

int g_failures = 0;
int g_checks = 0;

void check(bool condition, const char* expression, const char* file, int line) {
    ++g_checks;
    if (condition) return;
    ++g_failures;
    std::printf("FAIL %s:%d  %s\n", file, line, expression);
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)
#define CHECK_EQ(expected, actual)                                          \
    do {                                                                    \
        const long e_ = static_cast<long>(expected);                        \
        const long a_ = static_cast<long>(actual);                          \
        check(e_ == a_, #expected " == " #actual, __FILE__, __LINE__);      \
        if (e_ != a_) std::printf("      expected %ld, got %ld\n", e_, a_); \
    } while (0)

// Simulates driving across a band of `widthMs` of all-black, preceded and
// followed by `thinMs` of normal line. Drives the detector at 10 ms steps.
// Returns the number of bands counted during this pass.
int driveAcross(BandDetector& detector, uint32_t& now, uint32_t thinMs,
                uint32_t widthMs) {
    int counted = 0;

    const uint32_t thinStart = now;
    while (now - thinStart < thinMs) {
        if (detector.update(now, false)) ++counted;
        now += 10;
    }

    const uint32_t bandStart = now;
    while (now - bandStart < widthMs) {
        if (detector.update(now, true)) ++counted;
        now += 10;
    }

    const uint32_t afterStart = now;
    while (now - afterStart < thinMs) {
        if (detector.update(now, false)) ++counted;
        now += 10;
    }

    return counted;
}

void testSingleBandCountsOnce() {
    std::printf("-- one junction, one count\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    CHECK_EQ(1, driveAcross(detector, now, 400, 120));
    CHECK_EQ(1, detector.count());
}

void testThreeJunctionsCountThree() {
    std::printf("-- three junctions, three counts\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    int events = 0;
    for (int i = 0; i < 3; ++i) {
        events += driveAcross(detector, now, 600, 120);
    }
    CHECK_EQ(3, events);
    CHECK_EQ(3, detector.count());
}

// Guard 1: a narrow seam must not count.
void testNarrowSeamIgnored() {
    std::printf("-- 20 ms seam is not a junction (guard 1)\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    CHECK_EQ(0, driveAcross(detector, now, 400, 20));
    CHECK_EQ(0, detector.count());
}

// Guard 3: starting while standing on the band must not count that band.
// The band is already under the sensor at t=0, so feed the band FIRST.
void testStartingOnBandIgnored() {
    std::printf("-- band under the sensor at start is not counted (guard 3)\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, true);

    // Finish driving off the band the robot was parked on.
    const uint32_t bandStart = now;
    while (now - bandStart < 200) {
        CHECK(!detector.update(now, true));
        now += 10;
    }
    const uint32_t thinStart = now;
    while (now - thinStart < 500) {
        CHECK(!detector.update(now, false));
        now += 10;
    }
    CHECK_EQ(0, detector.count());

    // A genuinely new junction after that must count once.
    CHECK_EQ(1, driveAcross(detector, now, 300, 120));
    CHECK_EQ(1, detector.count());
}

// Guard 3 again: after a suppression window the robot is usually still on the
// band it just crossed. Leaving and coming back must count exactly once more.
void testResumeOnBandThenNextJunction() {
    std::printf("-- resume while on the band: only the next junction counts\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);

    // Cross the first junction.
    CHECK_EQ(1, driveAcross(detector, now, 400, 120));

    // Simulate a turn: suppression ends while still on the same band.
    detector.suppressUntil(now + 200, true);
    now += 50;
    while (now < 1400) {
        detector.update(now, true);  // still over the crossing
        now += 10;
    }

    // Drive off the junction onto thin line.
    CHECK_EQ(0, driveAcross(detector, now, 500, 0));

    // The next junction must count exactly once.
    CHECK_EQ(1, driveAcross(detector, now, 600, 120));
    CHECK_EQ(2, detector.count());
}

// Guard 4: everything is ignored while suppressed.
void testSuppressedBandsIgnored() {
    std::printf("-- bands during suppression are ignored (guard 4)\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    detector.suppressUntil(now + 5000, false);

    // Several bands while suppressed.
    for (int i = 0; i < 3; ++i) {
        CHECK_EQ(0, driveAcross(detector, now, 200, 300));
    }
    CHECK_EQ(0, detector.count());

    // After the window, a genuine junction counts.
    now = 7000;
    CHECK_EQ(1, driveAcross(detector, now, 400, 120));
    CHECK_EQ(1, detector.count());
}

// Guard 2: chatter (band, 50 ms white, band) is one junction, not two.
void testChatterMergedByCooldown() {
    std::printf("-- band / 50ms white / band is one junction (guard 2)\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);

    int events = 0;
    const uint32_t firstStart = now;
    while (now - firstStart < 120) {
        if (detector.update(now, true)) ++events;
        now += 10;
    }
    const uint32_t gapStart = now;
    while (now - gapStart < 50) {  // shorter than the cooldown
        if (detector.update(now, false)) ++events;
        now += 10;
    }
    const uint32_t secondStart = now;
    while (now - secondStart < 120) {
        if (detector.update(now, true)) ++events;
        now += 10;
    }

    CHECK_EQ(1, events);
    CHECK_EQ(1, detector.count());
}

// A long junction (wider than the confirmation time) counts exactly once.
void testVeryWideJunction() {
    std::printf("-- 2 s wide junction counts once\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    CHECK_EQ(1, driveAcross(detector, now, 400, 2000));
    CHECK_EQ(1, detector.count());
}

// Regression: a brief black sample right before suppression ends must not
// bypass Guard 1 (JUNCTION_CONFIRM_MS) on the first tick after suppression.
void testGlitchAtSuppressionEndIgnored() {
    std::printf("-- glitch right before suppression ends is ignored\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    detector.suppressUntil(2000, false);

    // 1 ms glitch inside the suppressed window, carrying over by 10 ms.
    CHECK(!detector.update(1999, true));
    CHECK(!detector.update(2000, true));
    CHECK(!detector.update(2010, true));
    CHECK(!detector.update(2020, false));
    CHECK_EQ(0, detector.count());

    // A genuine junction after clearing still counts once.
    now = 2100;
    CHECK_EQ(1, driveAcross(detector, now, 100, 120));
    CHECK_EQ(1, detector.count());
}

// Injected bench events count immediately, repeatedly.
void testInjection() {
    std::printf("-- injected bands count immediately\n");
    BandDetector detector;
    uint32_t now = 1000;
    detector.reset(now, false);
    detector.inject(now);
    detector.inject(now + 10);
    CHECK_EQ(2, detector.count());
}

}  // namespace

int main() {
    std::printf("fire rescue robot — band detector tests\n");
    testSingleBandCountsOnce();
    testThreeJunctionsCountThree();
    testNarrowSeamIgnored();
    testStartingOnBandIgnored();
    testResumeOnBandThenNextJunction();
    testSuppressedBandsIgnored();
    testChatterMergedByCooldown();
    testVeryWideJunction();
    testGlitchAtSuppressionEndIgnored();
    testInjection();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
