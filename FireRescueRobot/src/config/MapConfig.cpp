#include "MapConfig.h"

namespace navmap {
namespace {

// ---------------------------------------------------------------------------
// REFERENCE MAP — replace this table with the team's real foam course.
//
// Layout (compass on the floor plan):
//
//            HOUSE_1        HOUSE_2
//               |              |
//   FIRE_STATION-- JUNCTION_A -- JUNCTION_B
//               |              |
//          JUNCTION_C       HOUSE_3
//            |     |
//       HOUSE_4  WATER_STATION
//
// Rules enforced by MapManager::validate():
//   1. every destination has exactly one edge (dead-end driveway)
//   2. the graph is fully connected
//   3. no node has two edges leaving in the same compass direction
//   4. non-zero arrival codes are unique; 0 means no marker
//
// Register each edge once; MapManager treats every edge as bidirectional.
// ---------------------------------------------------------------------------
const MapEdge EDGES[] = {
    {FIRE_STATION, JUNCTION_A, Dir::EAST},
    {JUNCTION_A, HOUSE_1, Dir::NORTH},
    {JUNCTION_A, JUNCTION_B, Dir::EAST},
    {JUNCTION_B, HOUSE_2, Dir::NORTH},
    {JUNCTION_B, HOUSE_3, Dir::SOUTH},
    {JUNCTION_A, JUNCTION_C, Dir::SOUTH},
    {JUNCTION_C, HOUSE_4, Dir::EAST},
    {JUNCTION_C, WATER_STATION, Dir::SOUTH},
};

constexpr uint8_t EDGE_COUNT = sizeof(EDGES) / sizeof(EDGES[0]);

struct NodeInfo {
    const char* name;
    // Number of arrival bars. 0 = no marker, 0xFF = not a destination.
    uint8_t bars;
};

const NodeInfo NODES[NODE_COUNT] = {
    {"FIRE_STATION", 0},
    {"JUNCTION_A", 0xFF},
    {"JUNCTION_B", 0xFF},
    {"JUNCTION_C", 0xFF},
    {"HOUSE_1", 0},
    {"HOUSE_2", 0},
    {"HOUSE_3", 0},
    {"HOUSE_4", 0},
    {"WATER_STATION", 0},
};

}  // namespace

uint8_t edgeCount() { return EDGE_COUNT; }

const MapEdge& edgeAt(uint8_t index) { return EDGES[index]; }

uint8_t degree(NodeId node) {
    uint8_t count = 0;
    for (uint8_t i = 0; i < EDGE_COUNT; ++i) {
        if (EDGES[i].a == node || EDGES[i].b == node) ++count;
    }
    return count;
}

bool isDestination(NodeId node) { return degree(node) == 1; }

uint8_t arrivalCode(NodeId node) {
    if (node >= NODE_COUNT) return 0xFF;
    return NODES[node].bars;
}

Dir opposite(Dir dir) {
    if (dir == Dir::NONE) return Dir::NONE;
    return static_cast<Dir>((static_cast<uint8_t>(dir) + 2) % 4);
}

Dir applyTurn(Dir heading, Turn turn) {
    if (heading == Dir::NONE || turn == Turn::NONE) return Dir::NONE;
    return static_cast<Dir>((static_cast<uint8_t>(heading) +
                             static_cast<uint8_t>(turn)) %
                            4);
}

Turn turnBetween(Dir heading, Dir target) {
    if (heading == Dir::NONE || target == Dir::NONE) return Turn::NONE;
    return static_cast<Turn>((static_cast<uint8_t>(target) -
                              static_cast<uint8_t>(heading) + 8) %
                             4);
}

const char* nodeName(NodeId node) {
    if (node >= NODE_COUNT) return "?";
    return NODES[node].name;
}

const char* dirName(Dir dir) {
    switch (dir) {
        case Dir::NORTH: return "N";
        case Dir::EAST: return "E";
        case Dir::SOUTH: return "S";
        case Dir::WEST: return "W";
        default: return "-";
    }
}

const char* turnName(Turn turn) {
    switch (turn) {
        case Turn::STRAIGHT: return "STRAIGHT";
        case Turn::RIGHT: return "RIGHT";
        case Turn::BACK: return "BACK";
        case Turn::LEFT: return "LEFT";
        default: return "NONE";
    }
}

}  // namespace navmap
