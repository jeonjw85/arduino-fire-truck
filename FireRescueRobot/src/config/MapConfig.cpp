#include "MapConfig.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define MAP_PROGMEM PROGMEM
#else
#define MAP_PROGMEM
#endif

namespace navmap {
namespace {

// ---------------------------------------------------------------------------
// REFERENCE MAP — replace this table with the team's real foam course.
//
// Layout (compass on the floor plan):
//
//   HOUSE_1      HOUSE_2      HOUSE_3
//      |            |            |
//   J_A_LEFT --- J_A_CENTER --- J_A_RIGHT
//      |            |            |
//   BRANCH_L4        |         BRANCH_R5
//      |            |            |
//   BRANCH_L6        |         BRANCH_R7
//      |            |            |
//   J_B_LEFT --- J_B_CENTER --- J_B_RIGHT
//      |            |            |
//   BRANCH_L8        |         BRANCH_R9
//      |            |            |
//   WATER_STATION -- J_C_LEFT --- J_C_CENTER --- J_C_RIGHT -- FIRE_STATION
//
// HOUSE_4 -- BRANCH_L4  (west)
// HOUSE_5 -- BRANCH_R5  (east)
// HOUSE_6 -- BRANCH_L6  (west)
// HOUSE_7 -- BRANCH_R7  (east)
// HOUSE_8 -- BRANCH_L8  (west)
// HOUSE_9 -- BRANCH_R9  (east)
//
// Rules enforced by MapManager::validate():
//   1. every destination has exactly one edge (dead-end driveway)
//   2. the graph is fully connected
//   3. no node has two edges leaving in the same compass direction
//   4. non-zero arrival codes are unique; 0 means no marker
//
// Register each edge once; MapManager treats every edge as bidirectional.
// ---------------------------------------------------------------------------
const MapEdge EDGES[] MAP_PROGMEM = {
    // Bottom row: Home on the right, water station on the left.
    {FIRE_STATION, JUNCTION_C_RIGHT, Dir::WEST},
    {WATER_STATION, JUNCTION_C_LEFT, Dir::EAST},
    {JUNCTION_C_LEFT, JUNCTION_C_CENTER, Dir::EAST},
    {JUNCTION_C_CENTER, JUNCTION_C_RIGHT, Dir::EAST},

    // Lower verticals and the bottom houses.
    {JUNCTION_C_LEFT, BRANCH_L8, Dir::NORTH},
    {BRANCH_L8, JUNCTION_B_LEFT, Dir::NORTH},
    {BRANCH_L8, HOUSE_8, Dir::WEST},
    {JUNCTION_C_CENTER, JUNCTION_B_CENTER, Dir::NORTH},
    {JUNCTION_C_RIGHT, BRANCH_R9, Dir::NORTH},
    {BRANCH_R9, JUNCTION_B_RIGHT, Dir::NORTH},
    {BRANCH_R9, HOUSE_9, Dir::EAST},

    // Rung B.
    {JUNCTION_B_LEFT, JUNCTION_B_CENTER, Dir::EAST},
    {JUNCTION_B_CENTER, JUNCTION_B_RIGHT, Dir::EAST},

    // Middle verticals and the middle houses.
    {JUNCTION_B_LEFT, BRANCH_L6, Dir::NORTH},
    {BRANCH_L6, BRANCH_L4, Dir::NORTH},
    {BRANCH_L6, HOUSE_6, Dir::WEST},
    {BRANCH_L4, JUNCTION_A_LEFT, Dir::NORTH},
    {BRANCH_L4, HOUSE_4, Dir::WEST},
    {JUNCTION_B_CENTER, JUNCTION_A_CENTER, Dir::NORTH},
    {JUNCTION_B_RIGHT, BRANCH_R7, Dir::NORTH},
    {BRANCH_R7, BRANCH_R5, Dir::NORTH},
    {BRANCH_R7, HOUSE_7, Dir::EAST},
    {BRANCH_R5, JUNCTION_A_RIGHT, Dir::NORTH},
    {BRANCH_R5, HOUSE_5, Dir::EAST},

    // Rung A and the top houses.
    {JUNCTION_A_LEFT, JUNCTION_A_CENTER, Dir::EAST},
    {JUNCTION_A_CENTER, JUNCTION_A_RIGHT, Dir::EAST},
    {JUNCTION_A_LEFT, HOUSE_1, Dir::NORTH},
    {JUNCTION_A_CENTER, HOUSE_2, Dir::NORTH},
    {JUNCTION_A_RIGHT, HOUSE_3, Dir::NORTH},
};

constexpr uint8_t EDGE_COUNT = sizeof(EDGES) / sizeof(EDGES[0]);

// Number of arrival bars per node. 0 = no marker, 0xFF = not a destination.
const uint8_t NODE_BARS[NODE_COUNT] MAP_PROGMEM = {
    0,     // FIRE_STATION
    0xFF,  // JUNCTION_A_LEFT
    0xFF,  // JUNCTION_A_CENTER
    0xFF,  // JUNCTION_A_RIGHT
    0xFF,  // JUNCTION_B_LEFT
    0xFF,  // JUNCTION_B_CENTER
    0xFF,  // JUNCTION_B_RIGHT
    0xFF,  // JUNCTION_C_LEFT
    0xFF,  // JUNCTION_C_CENTER
    0xFF,  // JUNCTION_C_RIGHT
    0xFF,  // BRANCH_L4
    0xFF,  // BRANCH_L6
    0xFF,  // BRANCH_R5
    0xFF,  // BRANCH_R7
    0xFF,  // BRANCH_L8
    0xFF,  // BRANCH_R9
    0,     // HOUSE_1
    0,     // HOUSE_2
    0,     // HOUSE_3
    0,     // HOUSE_4
    0,     // HOUSE_5
    0,     // HOUSE_6
    0,     // HOUSE_7
    0,     // HOUSE_8
    0,     // HOUSE_9
    0,     // WATER_STATION
};

const char kNameFireStation[] MAP_PROGMEM = "FIRE_STATION";
const char kNameJunctionALeft[] MAP_PROGMEM = "JUNCTION_A_LEFT";
const char kNameJunctionACenter[] MAP_PROGMEM = "JUNCTION_A_CENTER";
const char kNameJunctionARight[] MAP_PROGMEM = "JUNCTION_A_RIGHT";
const char kNameJunctionBLeft[] MAP_PROGMEM = "JUNCTION_B_LEFT";
const char kNameJunctionBCenter[] MAP_PROGMEM = "JUNCTION_B_CENTER";
const char kNameJunctionBRight[] MAP_PROGMEM = "JUNCTION_B_RIGHT";
const char kNameJunctionCLeft[] MAP_PROGMEM = "JUNCTION_C_LEFT";
const char kNameJunctionCCenter[] MAP_PROGMEM = "JUNCTION_C_CENTER";
const char kNameJunctionCRight[] MAP_PROGMEM = "JUNCTION_C_RIGHT";
const char kNameBranchL4[] MAP_PROGMEM = "BRANCH_L4";
const char kNameBranchL6[] MAP_PROGMEM = "BRANCH_L6";
const char kNameBranchR5[] MAP_PROGMEM = "BRANCH_R5";
const char kNameBranchR7[] MAP_PROGMEM = "BRANCH_R7";
const char kNameBranchL8[] MAP_PROGMEM = "BRANCH_L8";
const char kNameBranchR9[] MAP_PROGMEM = "BRANCH_R9";
const char kNameHouse1[] MAP_PROGMEM = "HOUSE_1";
const char kNameHouse2[] MAP_PROGMEM = "HOUSE_2";
const char kNameHouse3[] MAP_PROGMEM = "HOUSE_3";
const char kNameHouse4[] MAP_PROGMEM = "HOUSE_4";
const char kNameHouse5[] MAP_PROGMEM = "HOUSE_5";
const char kNameHouse6[] MAP_PROGMEM = "HOUSE_6";
const char kNameHouse7[] MAP_PROGMEM = "HOUSE_7";
const char kNameHouse8[] MAP_PROGMEM = "HOUSE_8";
const char kNameHouse9[] MAP_PROGMEM = "HOUSE_9";
const char kNameWaterStation[] MAP_PROGMEM = "WATER_STATION";

const char* const NODE_NAMES[NODE_COUNT] MAP_PROGMEM = {
    kNameFireStation,
    kNameJunctionALeft,
    kNameJunctionACenter,
    kNameJunctionARight,
    kNameJunctionBLeft,
    kNameJunctionBCenter,
    kNameJunctionBRight,
    kNameJunctionCLeft,
    kNameJunctionCCenter,
    kNameJunctionCRight,
    kNameBranchL4,
    kNameBranchL6,
    kNameBranchR5,
    kNameBranchR7,
    kNameBranchL8,
    kNameBranchR9,
    kNameHouse1,
    kNameHouse2,
    kNameHouse3,
    kNameHouse4,
    kNameHouse5,
    kNameHouse6,
    kNameHouse7,
    kNameHouse8,
    kNameHouse9,
    kNameWaterStation,
};

}  // namespace

uint8_t edgeCount() { return EDGE_COUNT; }

MapEdge edgeAt(uint8_t index) {
#if defined(__AVR__)
    MapEdge edge;
    memcpy_P(&edge, &EDGES[index], sizeof(MapEdge));
    return edge;
#else
    return EDGES[index];
#endif
}

uint8_t degree(NodeId node) {
    uint8_t count = 0;
    for (uint8_t i = 0; i < EDGE_COUNT; ++i) {
        const MapEdge edge = edgeAt(i);
        if (edge.a == node || edge.b == node) ++count;
    }
    return count;
}

bool isDestination(NodeId node) { return degree(node) == 1; }

uint8_t arrivalCode(NodeId node) {
    if (node >= NODE_COUNT) return 0xFF;
#if defined(__AVR__)
    return pgm_read_byte(&NODE_BARS[node]);
#else
    return NODE_BARS[node];
#endif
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
#if defined(__AVR__)
    static char buffer[20];
    const char* ptr =
        reinterpret_cast<const char*>(pgm_read_ptr(&NODE_NAMES[node]));
    strcpy_P(buffer, ptr);
    return buffer;
#else
    return NODE_NAMES[node];
#endif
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
