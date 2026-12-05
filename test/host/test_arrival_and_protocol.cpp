// Host tests for pure logic that does not touch Arduino APIs:
//   * ArrivalDetector  (bar counting / driveway end)
//   * CommandParser    (line protocol, including rejection cases)
//
// JunctionController, LineSensor and the state machine need Arduino calls, so
// they are covered by the bench scenarios in docs/test-scenarios.md.

#include <cstdio>
#include <cstring>

#include "../../FireRescueRobot/src/navigation/ArrivalDetector.h"
#include "../../FireRescueRobot/src/communication/CommandParser.h"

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
#define CHECK_EQ(expected, actual)                                     \
    do {                                                               \
        const long e_ = static_cast<long>(expected);                   \
        const long a_ = static_cast<long>(actual);                     \
        check(e_ == a_, #expected " == " #actual, __FILE__, __LINE__); \
        if (e_ != a_) std::printf("      expected %ld, got %ld\n", e_, a_); \
    } while (0)

using Result = ArrivalDetector::Result;

// Feeds a synthetic driveway in the order the robot really sees it:
// thin line (leaving the last junction), then `bars` wide bands of `barMs`
// separated by `gapMs` of thin line, then `whiteMs` of nothing.
void feedDriveway(ArrivalDetector& detector, uint32_t& now, int bars, uint32_t barMs,
                  uint32_t gapMs, uint32_t whiteMs) {
    // Arming segment: the robot must leave the junction band first. Without
    // this the junction it stands on would be counted as the first bar.
    const uint32_t approachStart = now;
    while (now - approachStart < 400) {
        detector.update(now, false, true);
        now += 10;
    }

    for (int b = 0; b < bars; ++b) {
        const uint32_t start = now;
        while (now - start < barMs) {
            detector.update(now, true, true);
            now += 10;
        }
        if (b + 1 < bars) {
            const uint32_t gapStart = now;
            while (now - gapStart < gapMs) {
                detector.update(now, false, true);  // thin line still visible
                now += 10;
            }
        }
    }
    const uint32_t whiteStart = now;
    while (now - whiteStart < whiteMs) {
        detector.update(now, false, false);
        now += 10;
    }
}

void testArrivalCorrectCode() {
    std::printf("-- arrival: 3 bars expected, 3 printed\n");
    ArrivalDetector detector;
    detector.begin(3, true, 1000);
    uint32_t now = 1000;
    feedDriveway(detector, now, 3, 120, 150, cfg::ARRIVAL_END_MS + 100);
    CHECK_EQ(3, detector.bars());
    CHECK(detector.result() == Result::ARRIVED);
}

void testArrivalWrongCode() {
    std::printf("-- arrival: 4 bars expected, 2 printed\n");
    ArrivalDetector detector;
    detector.begin(4, true, 1000);
    uint32_t now = 1000;
    feedDriveway(detector, now, 2, 120, 150, cfg::ARRIVAL_END_MS + 100);
    CHECK_EQ(2, detector.bars());
    CHECK(detector.result() == Result::WRONG_DESTINATION);
}

void testArrivalMissingCode() {
    std::printf("-- arrival: 1 bar expected, none printed\n");
    ArrivalDetector detector;
    detector.begin(1, true, 1000);
    uint32_t now = 1000;
    feedDriveway(detector, now, 0, 120, 150, cfg::ARRIVAL_END_MS + 100);
    CHECK_EQ(0, detector.bars());
    CHECK(detector.result() == Result::WRONG_DESTINATION);
}

void testArrivalStopsOnStopBar() {
    std::printf("-- arrival: code 0 stops immediately on horizontal stop bar\n");
    ArrivalDetector detector;
    detector.begin(0, true, 1000);
    uint32_t now = 1000;

    // Sitting on the last junction first: must NOT trigger arrival.
    for (int i = 0; i < 10; ++i) {
        detector.update(now, true, true);
        now += 10;
    }
    CHECK(detector.result() == Result::RUNNING);

    // Thin driveway line arms the detector (sustained >= ARRIVAL_ARM_MS).
    const uint32_t armStart = now;
    while (now - armStart < cfg::ARRIVAL_ARM_MS + 50) {
        detector.update(now, false, true);
        now += 10;
    }
    CHECK(detector.result() == Result::RUNNING);

    // Horizontal stop bar at the end of the driveway triggers ARRIVED without
    // needing white space after it.
    const uint32_t barStart = now;
    while (now - barStart <= cfg::ARRIVAL_STOP_BAR_MS + 20) {
        detector.update(now, true, true);
        now += 10;
    }
    CHECK(detector.result() == Result::ARRIVED);
}

void testArrivalNoCodeExpected() {
    std::printf("-- arrival: fire station (no code) reached\n");
    ArrivalDetector detector;
    detector.begin(cfg::CODE_FIRE_STATION, true, 1000);
    uint32_t now = 1000;
    feedDriveway(detector, now, 0, 120, 150, cfg::ARRIVAL_END_MS + 100);
    CHECK(detector.result() == Result::ARRIVED);
}

// A bar shorter than BAR_MIN_MS must not be counted: it is a line seam, not a
// printed arrival marker.
void testArrivalIgnoresShortBand() {
    std::printf("-- arrival: 20 ms blink is not a bar\n");
    ArrivalDetector detector;
    detector.begin(0, true, 1000);
    uint32_t now = 1000;
    const uint32_t approachStart = now;
    while (now - approachStart < 400) {
        detector.update(now, false, true);
        now += 10;
    }
    detector.update(now, true, true);
    now += 20;
    detector.update(now, false, true);
    now += 200;
    const uint32_t whiteStart = now;
    while (now - whiteStart < cfg::ARRIVAL_END_MS + 100) {
        detector.update(now, false, false);
        now += 10;
    }
    CHECK_EQ(0, detector.bars());
    CHECK(detector.result() == Result::ARRIVED);
}

// Two bars closer together than GAP_MIN_MS are physically one wide band.
void testArrivalMergesTightBars() {
    std::printf("-- arrival: bars 30 ms apart count as one\n");
    ArrivalDetector detector;
    detector.begin(2, true, 1000);
    uint32_t now = 1000;
    feedDriveway(detector, now, 2, 120, 30, cfg::ARRIVAL_END_MS + 100);
    CHECK_EQ(1, detector.bars());
    CHECK(detector.result() == Result::WRONG_DESTINATION);
}

// Regression: the robot finishes the previous leg standing on a wide junction
// band. ArrivalDetector starts while the array is still all-black. That band
// must NOT be counted as the first driveway bar.
void testArrivalIgnoresStartingJunctionBand() {
    std::printf("-- arrival: junction band under the sensor is not a bar\n");
    ArrivalDetector detector;
    detector.begin(1, true, 1000);
    uint32_t now = 1000;

    // Sitting on the junction band as detection begins.
    const uint32_t junctionStart = now;
    while (now - junctionStart < 300) {
        detector.update(now, true, true);
        now += 10;
    }

    // Drive off it, then hit the single printed bar.
    const uint32_t thinStart = now;
    while (now - thinStart < 300) {
        detector.update(now, false, true);
        now += 10;
    }
    const uint32_t barStart = now;
    while (now - barStart < 120) {
        detector.update(now, true, true);
        now += 10;
    }

    const uint32_t whiteStart = now;
    while (now - whiteStart < cfg::ARRIVAL_END_MS + 100) {
        detector.update(now, false, false);
        now += 10;
    }

    CHECK_EQ(1, detector.bars());
    CHECK(detector.result() == Result::ARRIVED);
}

void testArrivalTimeout() {
    std::printf("-- arrival: never-ending line times out\n");
    ArrivalDetector detector;
    detector.begin(1, true, 1000);
    uint32_t now = 1000;
    const uint32_t start = now;
    while (now - start < cfg::ARRIVAL_TIMEOUT_MS + 200) {
        detector.update(now, false, true);  // thin line forever
        now += 10;
    }
    CHECK(detector.result() == Result::TIMEOUT);
}

void testArrivalDisabled() {
    std::printf("-- arrival: disabled mode reports DISABLED\n");
    ArrivalDetector detector;
    detector.begin(2, false, 1000);
    CHECK(detector.result() == Result::DISABLED);
    uint32_t now = 1000;
    detector.update(now, true, true);
    CHECK(detector.result() == Result::DISABLED);
}

void testProtocolFireCommands() {
    std::printf("-- protocol: FIRE commands\n");
    Command command;
    CHECK(protocol::parse("FIRE:HOUSE_1", command));
    CHECK(command.type == Command::Type::FIRE);
    CHECK(command.target == navmap::HOUSE_1);

    CHECK(protocol::parse("FIRE:HOUSE_4", command));
    CHECK(command.target == navmap::HOUSE_4);
    CHECK(protocol::parse("FIRE:HOUSE_5", command));
    CHECK(command.target == navmap::HOUSE_5);
    CHECK(protocol::parse("FIRE:HOUSE_9", command));
    CHECK(command.target == navmap::HOUSE_9);

    // Junctions are not valid targets.
    CHECK(!protocol::parse("FIRE:JUNCTION_A_LEFT", command));
    CHECK(!protocol::parse("FIRE:HOUSE_0", command));
    CHECK(!protocol::parse("FIRE:HOUSE_", command));
    CHECK(!protocol::parse("FIRE:house_1", command));
    CHECK(!protocol::parse("FIRE:HOUSE_10", command));
}

void testProtocolSimpleCommands() {
    std::printf("-- protocol: control commands\n");
    Command command;

    CHECK(protocol::parse("STOP", command));
    CHECK(command.type == Command::Type::STOP);
    CHECK(protocol::parse("STATUS", command));
    CHECK(command.type == Command::Type::STATUS);
    CHECK(protocol::parse("RESET", command));
    CHECK(command.type == Command::Type::RESET);
    CHECK(protocol::parse("HOME", command));
    CHECK(command.type == Command::Type::HOME);
    CHECK(protocol::parse("REFILL:DONE", command));
    CHECK(command.type == Command::Type::REFILL_DONE);
    CHECK(protocol::parse("DBG:1", command));
    CHECK(command.type == Command::Type::DEBUG_ON);
    CHECK(protocol::parse("DBG:0", command));
    CHECK(command.type == Command::Type::DEBUG_OFF);

    CHECK(!protocol::parse("stop", command));
    CHECK(!protocol::parse("STOP ", command));
    CHECK(!protocol::parse("", command));
    CHECK(!protocol::parse("STOPX", command));
}

void testProtocolSimulation() {
    std::printf("-- protocol: bench simulation commands\n");
    Command command;

    CHECK(protocol::parse("SIM:JUNCTION", command));
    CHECK(command.type == Command::Type::SIM_JUNCTION);
    CHECK(protocol::parse("SIM:CLEAR", command));
    CHECK(command.type == Command::Type::SIM_CLEAR);

    CHECK(protocol::parse("SIM:LINE:0", command));
    CHECK(command.type == Command::Type::SIM_LINE);
    CHECK_EQ(0, command.value);
    CHECK(protocol::parse("SIM:LINE:31", command));
    CHECK_EQ(31, command.value);
    CHECK(protocol::parse("SIM:LINE:255", command));  // back to real sensors
    CHECK_EQ(255, command.value);
    CHECK(!protocol::parse("SIM:LINE:32", command));
    CHECK(!protocol::parse("SIM:LINE:-1", command));

    CHECK(protocol::parse("SIM:FLAME:3", command));
    CHECK_EQ(3, command.value);
    CHECK(!protocol::parse("SIM:FLAME:4", command));

    CHECK(protocol::parse("SIM:WATER:1", command));
    CHECK_EQ(1, command.value);
    CHECK(!protocol::parse("SIM:WATER:2", command));

    CHECK(protocol::parse("SIM:BAR", command));
    CHECK(command.type == Command::Type::SIM_BAR);
    CHECK(protocol::parse("SIM:END", command));
    CHECK(command.type == Command::Type::SIM_END);

    CHECK(protocol::parse("BENCH:1", command));
    CHECK(command.type == Command::Type::BENCH);
    CHECK_EQ(1, command.value);
    CHECK(protocol::parse("BENCH:0", command));
    CHECK_EQ(0, command.value);
    CHECK(!protocol::parse("BENCH:2", command));
}

// Bench mode injects bars directly, which is what makes a deterministic
// full-mission rehearsal possible without a printed driveway.
void testArrivalInjection() {
    std::printf("-- arrival: injected bars and end\n");
    ArrivalDetector detector;
    detector.begin(3, true, 1000);
    detector.injectBar();
    detector.injectBar();
    detector.injectBar();
    CHECK_EQ(3, detector.bars());
    CHECK(!detector.finished());
    detector.injectEnd();
    CHECK(detector.result() == Result::ARRIVED);

    ArrivalDetector wrong;
    wrong.begin(2, true, 1000);
    wrong.injectBar();
    wrong.injectEnd();
    CHECK(wrong.result() == Result::WRONG_DESTINATION);
}

void testProtocolHouseName() {
    std::printf("-- protocol: house token rendering\n");
    char buffer[16];
    CHECK(protocol::houseName(navmap::HOUSE_1, buffer, sizeof(buffer)));
    CHECK(std::strcmp(buffer, "HOUSE_1") == 0);
    CHECK(protocol::houseName(navmap::HOUSE_4, buffer, sizeof(buffer)));
    CHECK(std::strcmp(buffer, "HOUSE_4") == 0);
    CHECK(protocol::houseName(navmap::HOUSE_9, buffer, sizeof(buffer)));
    CHECK(std::strcmp(buffer, "HOUSE_9") == 0);
    CHECK(!protocol::houseName(navmap::JUNCTION_A_LEFT, buffer, sizeof(buffer)));
    CHECK(!protocol::houseName(navmap::WATER_STATION, buffer, sizeof(buffer)));
    CHECK(!protocol::houseName(navmap::HOUSE_1, buffer, 4));
}

}  // namespace

int main() {
    std::printf("fire rescue robot — arrival & protocol tests\n");
    testArrivalCorrectCode();
    testArrivalWrongCode();
    testArrivalMissingCode();
    testArrivalNoCodeExpected();
    testArrivalStopsOnStopBar();
    testArrivalIgnoresShortBand();
    testArrivalMergesTightBars();
    testArrivalIgnoresStartingJunctionBand();
    testArrivalTimeout();
    testArrivalDisabled();
    testProtocolFireCommands();
    testProtocolSimpleCommands();
    testProtocolSimulation();
    testProtocolHouseName();
    testArrivalInjection();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
