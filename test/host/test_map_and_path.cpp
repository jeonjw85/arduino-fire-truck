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

void testMapValidation() {
    std::printf("-- map validation\n");
    navmap::MapManager manager;
    CHECK(manager.validate() == navmap::MapStatus::OK);

    CHECK(navmap::isDestination(navmap::FIRE_STATION));
    CHECK(navmap::isDestination(navmap::HOUSE_1));
    CHECK(navmap::isDestination(navmap::HOUSE_9));
    CHECK(navmap::isDestination(navmap::WATER_STATION));
    CHECK(!navmap::isDestination(navmap::JUNCTION_A_LEFT));
    CHECK(!navmap::isDestination(navmap::JUNCTION_B_CENTER));
    CHECK(!navmap::isDestination(navmap::JUNCTION_C_CENTER));

    CHECK_EQ(0, navmap::arrivalCode(navmap::HOUSE_1));
    CHECK_EQ(0, navmap::arrivalCode(navmap::WATER_STATION));
    CHECK_EQ(0xFF, navmap::arrivalCode(navmap::JUNCTION_A_LEFT));

    Dir dir = Dir::NONE;
    CHECK(manager.findDirection(navmap::FIRE_STATION, navmap::JUNCTION_C_CENTER, dir));
    CHECK(dir == Dir::WEST);
    CHECK(manager.findDirection(navmap::JUNCTION_C_CENTER, navmap::FIRE_STATION, dir));
    CHECK(dir == Dir::EAST);
    CHECK(manager.findDirection(navmap::JUNCTION_A_LEFT, navmap::HOUSE_1, dir));
    CHECK(dir == Dir::NORTH);
    CHECK(manager.findDirection(navmap::JUNCTION_A_LEFT, navmap::HOUSE_4, dir));
    CHECK(dir == Dir::SOUTH);
    CHECK(manager.findDirection(navmap::JUNCTION_A_RIGHT, navmap::HOUSE_5, dir));
    CHECK(dir == Dir::SOUTH);
    CHECK(manager.findDirection(navmap::JUNCTION_B_LEFT, navmap::HOUSE_6, dir));
    CHECK(dir == Dir::NORTH);
    CHECK(manager.findDirection(navmap::JUNCTION_B_RIGHT, navmap::HOUSE_7, dir));
    CHECK(dir == Dir::NORTH);
    // H4/H6 and H5/H7 are NOT directly connected.
    CHECK(!manager.findDirection(navmap::HOUSE_4, navmap::HOUSE_6, dir));
    CHECK(!manager.findDirection(navmap::HOUSE_5, navmap::HOUSE_7, dir));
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

void testRouteToHouse9() {
    std::printf("-- route FIRE_STATION -> HOUSE_9\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_9,
                                 navmap::START_HEADING, route));
    // FIRE_STATION -> J_C_CENTER -> J_B_CENTER -> J_B_RIGHT -> HOUSE_9
    CHECK_EQ(4, route.count);
    if (route.count == 4) {
        CHECK(route.legs[0].to == navmap::JUNCTION_C_CENTER);
        CHECK(route.legs[0].turn == Turn::STRAIGHT);
        CHECK(route.legs[1].to == navmap::JUNCTION_B_CENTER);
        CHECK(route.legs[1].turn == Turn::RIGHT);
        CHECK(route.legs[2].to == navmap::JUNCTION_B_RIGHT);
        CHECK(route.legs[2].turn == Turn::RIGHT);
        CHECK(route.legs[3].to == navmap::HOUSE_9);
        CHECK(route.legs[3].turn == Turn::RIGHT);
    }
    CHECK_EQ(0, nav::PathPlanner::expectedArrivalCode(route));
}

void testRouteToHouse2() {
    std::printf("-- route FIRE_STATION -> HOUSE_2\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_2,
                                 navmap::START_HEADING, route));
    // FIRE_STATION -> J_C_CENTER -> J_B_CENTER -> J_A_CENTER -> HOUSE_2
    CHECK_EQ(4, route.count);
    if (route.count == 4) {
        CHECK(route.legs[0].turn == Turn::STRAIGHT);
        CHECK(route.legs[1].turn == Turn::RIGHT);
        CHECK(route.legs[2].turn == Turn::STRAIGHT);
        CHECK(route.legs[3].to == navmap::HOUSE_2);
        CHECK(route.legs[3].turn == Turn::STRAIGHT);
    }
    CHECK_EQ(0, nav::PathPlanner::expectedArrivalCode(route));
}

void testRouteToWaterStation() {
    std::printf("-- route FIRE_STATION -> WATER_STATION\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::WATER_STATION,
                                 navmap::START_HEADING, route));
    // FIRE_STATION -> J_C_CENTER -> WATER_STATION
    CHECK_EQ(2, route.count);
    if (route.count == 2) {
        CHECK(route.legs[0].to == navmap::JUNCTION_C_CENTER);
        CHECK(route.legs[0].turn == Turn::STRAIGHT);
        CHECK(route.legs[1].to == navmap::WATER_STATION);
        CHECK(route.legs[1].turn == Turn::STRAIGHT);
    }
    CHECK_EQ(0, nav::PathPlanner::expectedArrivalCode(route));
}

void testDisconnectedMiddleHouses() {
    std::printf("-- H5 and H7 are not connected directly (route via center spine)\n");
    nav::Route route;
    CHECK(nav::PathPlanner::plan(navmap::HOUSE_5, navmap::HOUSE_7,
                                 Dir::SOUTH, route));
    // HOUSE_5 -> A_RIGHT -> A_CENTER -> B_CENTER -> B_RIGHT -> HOUSE_7
    CHECK_EQ(5, route.count);
    if (route.count == 5) {
        CHECK(route.legs[0].to == navmap::JUNCTION_A_RIGHT);
        CHECK(route.legs[0].turn == Turn::BACK);
        CHECK(route.legs[1].to == navmap::JUNCTION_A_CENTER);
        CHECK(route.legs[1].turn == Turn::LEFT);
        CHECK(route.legs[2].to == navmap::JUNCTION_B_CENTER);
        CHECK(route.legs[2].turn == Turn::LEFT);
        CHECK(route.legs[3].to == navmap::JUNCTION_B_RIGHT);
        CHECK(route.legs[3].turn == Turn::LEFT);
        CHECK(route.legs[4].to == navmap::HOUSE_7);
        CHECK(route.legs[4].turn == Turn::LEFT);
    }

    // Same for H4 and H6 on the left side.
    CHECK(nav::PathPlanner::plan(navmap::HOUSE_4, navmap::HOUSE_6,
                                 Dir::SOUTH, route));
    // HOUSE_4 -> A_LEFT -> A_CENTER -> B_CENTER -> B_LEFT -> HOUSE_6
    CHECK_EQ(5, route.count);
    if (route.count == 5) {
        CHECK(route.legs[0].to == navmap::JUNCTION_A_LEFT);
        CHECK(route.legs[1].to == navmap::JUNCTION_A_CENTER);
        CHECK(route.legs[2].to == navmap::JUNCTION_B_CENTER);
        CHECK(route.legs[3].to == navmap::JUNCTION_B_LEFT);
        CHECK(route.legs[4].to == navmap::HOUSE_6);
    }
}

void testReturnRoute() {
    std::printf("-- reverse route HOUSE_9 -> FIRE_STATION\n");
    nav::Route outbound;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_9,
                                 navmap::START_HEADING, outbound));

    nav::Route home;
    CHECK(nav::PathPlanner::reverse(outbound, home));
    CHECK_EQ(4, home.count);
    if (home.count == 4) {
        CHECK(home.legs[0].from == navmap::HOUSE_9);
        CHECK(home.legs[0].to == navmap::JUNCTION_B_RIGHT);
        CHECK(home.legs[0].turn == Turn::BACK);
        CHECK(home.legs[1].turn == Turn::LEFT);
        CHECK(home.legs[2].turn == Turn::LEFT);
        CHECK(home.legs[3].to == navmap::FIRE_STATION);
        CHECK(home.legs[3].turn == Turn::LEFT);
    }
    CHECK_EQ(0, nav::PathPlanner::expectedArrivalCode(home));
}

void testReverseDoubleCheck() {
    std::printf("-- reverse route returns to the same edges\n");
    for (uint8_t n = 0; n < navmap::NODE_COUNT; ++n) {
        const NodeId target = static_cast<NodeId>(n);
        if (!navmap::isDestination(target) || target == navmap::FIRE_STATION) {
            continue;
        }
        nav::Route outbound;
        nav::Route home;
        CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, target,
                                     navmap::START_HEADING, outbound));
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
                                  navmap::START_HEADING, route));
    CHECK(!nav::PathPlanner::plan(navmap::HOUSE_1, navmap::HOUSE_1,
                                  navmap::START_HEADING, route));
}

void testStartHeadingMatters() {
    std::printf("-- initial heading changes the first turn\n");
    nav::Route fromEast;
    nav::Route fromWest;
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_1, Dir::EAST,
                                 fromEast));
    CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, navmap::HOUSE_1, Dir::WEST,
                                 fromWest));
    CHECK(fromEast.legs[0].turn == Turn::BACK);
    CHECK(fromWest.legs[0].turn == Turn::STRAIGHT);
}

void testEveryDestinationReachable() {
    std::printf("-- every destination reachable from the station\n");
    for (uint8_t n = 0; n < navmap::NODE_COUNT; ++n) {
        const NodeId node = static_cast<NodeId>(n);
        if (node == navmap::FIRE_STATION) continue;
        nav::Route route;
        CHECK(nav::PathPlanner::plan(navmap::FIRE_STATION, node,
                                     navmap::START_HEADING, route));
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
        if (!nav::PathPlanner::plan(navmap::FIRE_STATION, node,
                                    navmap::START_HEADING, route)) {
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
    testRouteToHouse9();
    testRouteToHouse2();
    testRouteToWaterStation();
    testDisconnectedMiddleHouses();
    testReturnRoute();
    testReverseDoubleCheck();
    testNoRouteToSelf();
    testStartHeadingMatters();
    testEveryDestinationReachable();
    testMiddleLegTurnsAreConsistent();

    std::printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
