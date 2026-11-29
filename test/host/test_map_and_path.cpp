// Minimal host test runner for the map / path planning core.
// No Arduino headers are involved: MapConfig/MapManager/PathPlanner are pure C++.
//
// Build & run: test/host/run_tests.sh

#include <cstdio>
#include <cstring>

#include "../../FireRescueRobot/src/config/MapConfig.h"
#include "../../FireRescueRobot/src/navigation/MapManager.h"
#include "../../FireRescueRobot/src/navigation/PathPlanner.h"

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

using navmap::Dir;
using navmap::NodeId;
using navmap::Turn;

const char* turnOf(const nav::Route& route, uint8_t index) {
    return navmap::turnName(route.legs[index].turn);
}

void testMapValidation() {
    std::printf("-- map validation\n");
    navmap::MapManager manager;
    CHECK(manager.validate() == navmap::MapStatus::OK);

    CHECK(navmap::isDestination(navmap::FIRE_STATION));
    CHECK(navmap::isDestination(navmap::HOUSE_1));
    CHECK(navmap::isDestination(navmap::WATER_STATION));
    CHECK(!navmap::isDestination(navmap::JUNCTION_A));
    CHECK(!navmap::isDestination(navmap::JUNCTION_B));

    CHECK_EQ(0, navmap::arrivalCode(navmap::FIRE_STATION));
    CHECK_EQ(1, navmap::arrivalCode(navmap::HOUSE_1));
    CHECK_EQ(5, navmap::arrivalCode(navmap::WATER_STATION));
    CHECK_EQ(0xFF, navmap::arrivalCode(navmap::JUNCTION_A));

    Dir dir = Dir::NONE;
    CHECK(manager.findDirection(navmap::FIRE_STATION, navmap::JUNCTION_A, dir));
    CHECK(dir == Dir::EAST);
    CHECK(manager.findDirection(navmap::JUNCTION_A, navmap::FIRE_STATION, dir));
    CHECK(dir == Dir::WEST);
}

void testTurnMath() {
    std::printf("-- turn arithmetic\n");
    CHECK_EQ(0, static_cast<int>(navmap::turnBetween(Dir::NORTH, Dir::NORTH)));
    CHECK_EQ(1, static_cast<int>(navmap::turnBetween(Dir::NORTH, Dir::EAST)));
    CHECK_EQ(2, static_cast<int>(navmap::turnBetween(Dir::NORTH, Dir::SOUTH)));
    CHECK_EQ(3, static_cast<int>(navmap::turnBetween(Dir::NORTH, Dir::WEST)));

    CHECK(navmap::applyTurn(Dir::EAST, Turn::RIGHT) == Dir::SOUTH);
    CHECK(navmap::applyTurn(Dir::EAST, Turn::LEFT) == Dir::NORTH);
    CHECK(navmap::applyTurn(Dir::EAST, Turn::BACK) == Dir::WEST);
    CHECK(navmap::applyTurn(Dir::NORTH, Turn::LEFT) == Dir::WEST);
    CHECK(navmap::opposite(Dir::NORTH) == Dir::SOUTH);
}

void testRouteToHouse3() {
    std::printf("-- route FIRE_STATION -> HOUSE_3\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_3, Dir::EAST,
                                 route));
    // FIRE_STATION -> JUNCTION_A -> JUNCTION_B -> HOUSE_3
    CHECK_EQ(3, route.count);
    if (route.count == 3) {
        CHECK(route.legs[0].from == navmap::FIRE_STATION);
        CHECK(route.legs[0].to == navmap::JUNCTION_A);
        CHECK(route.legs[0].turn == Turn::STRAIGHT);
        CHECK(route.legs[1].to == navmap::JUNCTION_B);
        CHECK(route.legs[1].turn == Turn::STRAIGHT);
        CHECK(route.legs[2].to == navmap::HOUSE_3);
        CHECK(route.legs[2].turn == Turn::RIGHT);  // east -> south to HOUSE_3
        std::printf("   legs: %s/%s -> %s/%s -> %s/%s\n",
                    navmap::nodeName(route.legs[0].from), turnOf(route, 0),
                    navmap::nodeName(route.legs[1].from), turnOf(route, 1),
                    navmap::nodeName(route.legs[2].from), turnOf(route, 2));
    }
    CHECK_EQ(3, nav::PathPlanner::expectedArrivalCode(route));
}

void testRouteToHouse2() {
    std::printf("-- route FIRE_STATION -> HOUSE_2\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_2, Dir::EAST,
                                 route));
    CHECK_EQ(3, route.count);
    if (route.count == 3) {
        CHECK(route.legs[2].turn == Turn::LEFT);   // east -> north to HOUSE_2
    }
    CHECK_EQ(2, nav::PathPlanner::expectedArrivalCode(route));
}

void testRouteToWaterStation() {
    std::printf("-- route FIRE_STATION -> WATER_STATION\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::WATER_STATION,
                                 Dir::EAST, route));
    // FIRE_STATION -> JUNCTION_A -> JUNCTION_C -> WATER_STATION
    CHECK_EQ(3, route.count);
    if (route.count == 3) {
        CHECK(route.legs[1].to == navmap::JUNCTION_C);
        CHECK(route.legs[1].turn == Turn::RIGHT);   // east -> south
        CHECK(route.legs[2].turn == Turn::STRAIGHT);
    }
    CHECK_EQ(5, nav::PathPlanner::expectedArrivalCode(route));
}

void testReturnRoute() {
    std::printf("-- reverse route HOUSE_3 -> FIRE_STATION\n");
    nav::Route outbound;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_3, Dir::EAST,
                                 outbound));

    nav::Route home;
    CHECK(nav::PathPlanner::reverse(outbound, home));
    CHECK_EQ(3, home.count);
    if (home.count == 3) {
        CHECK(home.legs[0].from == navmap::HOUSE_3);
        CHECK(home.legs[0].to == navmap::JUNCTION_B);
        CHECK(home.legs[0].turn == Turn::BACK);   // dead end: turn around
        CHECK(home.legs[1].turn == Turn::LEFT);   // north -> west
        CHECK(home.legs[2].turn == Turn::STRAIGHT);
        CHECK(home.legs[2].to == navmap::FIRE_STATION);
        std::printf("   legs: %s/%s -> %s/%s -> %s/%s\n",
                    navmap::nodeName(home.legs[0].from), turnOf(home, 0),
                    navmap::nodeName(home.legs[1].from), turnOf(home, 1),
                    navmap::nodeName(home.legs[2].from), turnOf(home, 2));
    }
    CHECK_EQ(0, nav::PathPlanner::expectedArrivalCode(home));
}

void testReverseDoubleCheck() {
    std::printf("-- reverse route returns to the same edges\n");
    const NodeId targets[] = {navmap::HOUSE_1, navmap::HOUSE_2, navmap::HOUSE_3,
                              navmap::HOUSE_4, navmap::WATER_STATION};
    for (NodeId target : targets) {
        nav::Route outbound;
        nav::Route home;
        CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, target, Dir::EAST,
                                     outbound));
        CHECK(nav::PathPlanner::reverse(outbound, home));
        CHECK_EQ(outbound.count, home.count);
        CHECK(home.start == target);
        CHECK(home.goal == navmap::FIRE_STATION);
        CHECK_EQ(navmap::arrivalCode(target),
                 nav::PathPlanner::expectedArrivalCode(outbound));
        for (uint8_t i = 0; i < home.count && i < outbound.count; ++i) {
            CHECK(home.legs[i].to == outbound.legs[outbound.count - 1 - i].from);
        }
    }
}

void testNoRouteToSelf() {
    std::printf("-- degenerate requests\n");
    nav::Route route;
    CHECK(!nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::FIRE_STATION,
                                  Dir::EAST, route));
    CHECK(!nav::PathPlanner::plan(navmap::HOUSE_1, navmap::HOUSE_1, Dir::EAST,
                                  route));
}

void testStartHeadingMatters() {
    std::printf("-- initial heading changes the first turn\n");
    nav::Route fromEast;
    nav::Route fromWest;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_1, Dir::EAST,
                                 fromEast));
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_1, Dir::WEST,
                                 fromWest));
    CHECK(fromEast.legs[0].turn == Turn::STRAIGHT);
    CHECK(fromWest.legs[0].turn == Turn::BACK);
}

void testEveryDestinationReachable() {
    std::printf("-- every destination reachable from the station\n");
    for (uint8_t n = 0; n < navmap::NODE_COUNT; ++n) {
        const NodeId node = static_cast<NodeId>(n);
        if (node == navmap::FIRE_STATION) continue;
        nav::Route route;
        CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, node, Dir::EAST, route));
        CHECK(route.count > 0);
        CHECK(route.count <= cfg::MAX_ROUTE_NODES);
        CHECK(route.legs[route.count - 1].to == node);
    }
}

void testMiddleLegTurnsAreConsistent() {
    std::printf("-- every leg starts where the previous one ended\n");
    for (uint8_t n = 0; n < navmap::NODE_COUNT; ++n) {
        const NodeId node = static_cast<NodeId>(n);
        if (node == navmap::FIRE_STATION) continue;
        nav::Route route;
        if (!nav::PathPlanner::plan(navmap::FIRE_STATION, node, Dir::EAST, route)) {
            continue;
        }
        for (uint8_t i = 0; i < route.count; ++i) {
            navmap::Dir actual;
            CHECK(navmap::MapManager().findDirection(route.legs[i].from,
                                                  route.legs[i].to, actual));
            CHECK(actual == route.legs[i].dir);
            if (i > 0) CHECK(route.legs[i].from == route.legs[i - 1].to);
        }
    }
}

}  // namespace

int main() {
    std::printf("fire rescue robot — host tests\n");
    testMapValidation();
    testTurnMath();
    testRouteToHouse3();
    testRouteToHouse2();
    testRouteToWaterStation();
    testReturnRoute();
    testReverseDoubleCheck();
    testNoRouteToSelf();
    testStartHeadingMatters();
    testEveryDestinationReachable();
    testMiddleLegTurnsAreConsistent();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
