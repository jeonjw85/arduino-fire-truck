#pragma once

#include <stdint.h>

// Map model. This header, MapConfig.cpp and MapManager are the ONLY places
// that describe the physical course. Everything else is generic graph
// navigation.
//
// Compass convention on the floor plan:
//   NORTH = toward the top of the map
//   EAST  = right when standing at the fire station looking at the map
// "Heading" is the compass direction the robot is currently driving.

namespace navmap {

enum NodeId : uint8_t {
    FIRE_STATION = 0,
    JUNCTION_A_LEFT,
    JUNCTION_A_CENTER,
    JUNCTION_A_RIGHT,
    JUNCTION_B_LEFT,
    JUNCTION_B_CENTER,
    JUNCTION_B_RIGHT,
    JUNCTION_C_LEFT,
    JUNCTION_C_CENTER,
    JUNCTION_C_RIGHT,
    BRANCH_L4,
    BRANCH_L6,
    BRANCH_R5,
    BRANCH_R7,
    BRANCH_L8,
    BRANCH_R9,
    HOUSE_1,
    HOUSE_2,
    HOUSE_3,
    HOUSE_4,
    HOUSE_5,
    HOUSE_6,
    HOUSE_7,
    HOUSE_8,
    HOUSE_9,
    WATER_STATION,
    NODE_COUNT
};

// Values are ordered so that arithmetic works:
//   turn = (target - heading + 4) % 4
enum class Dir : uint8_t {
    NORTH = 0,
    EAST = 1,
    SOUTH = 2,
    WEST = 3,
    NONE = 4
};

// Relative turn instruction, ordered so that:
//   dir = heading + turn
enum class Turn : uint8_t {
    STRAIGHT = 0,
    RIGHT = 1,
    BACK = 2,
    LEFT = 3,
    NONE = 4
};

// Heading when the robot is placed at the fire station for HOME.
constexpr Dir START_HEADING = Dir::WEST;

struct MapEdge {
    NodeId a;
    NodeId b;
    Dir dir_from_a;  // compass direction leaving `a` toward `b`
};

// Highest arrival code the map may use (wide black bars on a driveway).
constexpr uint8_t MAX_ARRIVAL_CODE = 7;

// Number of edges described in MapConfig.cpp.
uint8_t edgeCount();
const MapEdge& edgeAt(uint8_t index);

// A node is a destination when exactly one edge touches it.
bool isDestination(NodeId node);
uint8_t degree(NodeId node);

// Arrival code (number of wide black bars) for a destination node.
// 0 means no marker (arrive at the line end). Returns 0xFF for junctions.
uint8_t arrivalCode(NodeId node);

// Compass helpers.
Dir opposite(Dir dir);
Dir applyTurn(Dir heading, Turn turn);
Turn turnBetween(Dir heading, Dir target);

// Flash-resident human readable names.
const char* nodeName(NodeId node);
const char* dirName(Dir dir);
const char* turnName(Turn turn);

}  // namespace navmap
