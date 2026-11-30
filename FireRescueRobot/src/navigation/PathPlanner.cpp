#include "PathPlanner.h"

#include "MapManager.h"

namespace nav {
namespace {

constexpr uint8_t UNVISITED = 0xFF;

}  // namespace

bool PathPlanner::plan(navmap::NodeId start, navmap::NodeId goal, navmap::Dir heading,
                       Route& out) {
    out.count = 0;
    out.start = start;
    out.goal = goal;

    if (start >= navmap::NODE_COUNT || goal >= navmap::NODE_COUNT) return false;
    if (start == goal) return false;

    // BFS over node ids. The graph is tiny (<= 255 nodes) so arrays are fine.
    uint8_t previous[navmap::NODE_COUNT];
    bool visited[navmap::NODE_COUNT];

    for (uint8_t i = 0; i < navmap::NODE_COUNT; ++i) {
        previous[i] = UNVISITED;
        visited[i] = false;
    }

    navmap::NodeId queue[navmap::NODE_COUNT];
    uint8_t head = 0;
    uint8_t tail = 0;
    queue[tail++] = start;
    visited[start] = true;

    bool found = false;
    while (head < tail && !found) {
        const navmap::NodeId current = queue[head++];
        // Each node has at most 4 outgoing edges (N/E/S/W).
        navmap::Neighbor list[4];
        const uint8_t count =
            navmap::MapManager().neighbors(current, list, 4);
        for (uint8_t i = 0; i < count; ++i) {
            const navmap::NodeId next = list[i].node;
            if (visited[next]) continue;
            visited[next] = true;
            previous[next] = current;
            if (next == goal) {
                found = true;
                break;
            }
            queue[tail++] = next;
        }
    }

    if (!found) return false;

    // Walk the predecessor chain backwards into a temporary node list.
    navmap::NodeId path[navmap::NODE_COUNT];
    uint8_t length = 0;
    navmap::NodeId cursor = goal;
    while (cursor != start) {
        if (length >= navmap::NODE_COUNT) return false;
        path[length++] = cursor;
        cursor = static_cast<navmap::NodeId>(previous[cursor]);
    }
    path[length++] = start;

    // Reverse into start..goal order and build the legs.
    if (length < 2) return false;
    const uint8_t legCount = static_cast<uint8_t>(length - 1);
    if (legCount > cfg::MAX_ROUTE_NODES) return false;

    navmap::Dir currentHeading = heading;
    for (uint8_t i = 0; i < legCount; ++i) {
        const navmap::NodeId from = path[length - 1 - i];
        const navmap::NodeId to = path[length - 2 - i];

        navmap::Dir dir;
        if (!navmap::MapManager().findDirection(from, to, dir)) return false;

        RouteLeg& leg = out.legs[i];
        leg.from = from;
        leg.to = to;
        leg.dir = dir;
        leg.turn = navmap::turnBetween(currentHeading, dir);
        currentHeading = dir;
    }

    out.count = legCount;
    return true;
}

bool PathPlanner::reverse(const Route& outbound, Route& out) {
    if (outbound.count == 0) return false;

    out.count = 0;
    out.start = outbound.goal;
    out.goal = outbound.start;

    // The robot finishes the outbound route facing the last leg's direction
    // and must leave the dead end the way it came in.
    navmap::Dir heading = outbound.legs[outbound.count - 1].dir;

    for (uint8_t i = 0; i < outbound.count; ++i) {
        const RouteLeg& forward = outbound.legs[outbound.count - 1 - i];
        RouteLeg& leg = out.legs[i];
        leg.from = forward.to;
        leg.to = forward.from;

        navmap::Dir dir;
        if (!navmap::MapManager().findDirection(leg.from, leg.to, dir)) return false;
        leg.dir = dir;
        leg.turn = navmap::turnBetween(heading, dir);
        heading = dir;
    }

    out.count = outbound.count;
    return true;
}

uint8_t PathPlanner::expectedArrivalCode(const Route& route) {
    if (route.count == 0) return 0;
    return navmap::arrivalCode(route.goal);
}

}  // namespace nav
