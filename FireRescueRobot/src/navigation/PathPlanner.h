#pragma once

#include <stdint.h>

#include "../config/MapConfig.h"
#include "../config/RobotConfig.h"

namespace nav {

// One planned leg of a mission: drive from `from` to `to` facing `dir`.
// `turn` is the relative rotation performed at `from` before starting the leg.
struct RouteLeg {
    navmap::NodeId from;
    navmap::NodeId to;
    navmap::Dir dir;
    navmap::Turn turn;
};

struct Route {
    RouteLeg legs[cfg::MAX_ROUTE_NODES];
    uint8_t count;      // number of legs; nodes travelled = count + 1
    navmap::NodeId start;
    navmap::NodeId goal;
};

// Graph search over the map. Pure logic, no Arduino calls, so the same code
// runs on the host under test/host.
class PathPlanner {
   public:
    // Shortest path from `start` toward `goal`, starting while facing
    // `heading`. legs[0].turn is the rotation needed to leave `start`.
    // Returns false when no route exists or it exceeds MAX_ROUTE_NODES.
    static bool plan(navmap::NodeId start, navmap::NodeId goal, navmap::Dir heading,
                     Route& out);

    // Reverse of a completed outbound route (the trip home). Turns are
    // recomputed from the heading the robot actually arrives with, so the
    // first leg out of a dead end is always BACK.
    static bool reverse(const Route& outbound, Route& out);

    // Arrival code expected on the driveways of the final node.
    static uint8_t expectedArrivalCode(const Route& route);
};

}  // namespace nav
