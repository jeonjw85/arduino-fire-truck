#pragma once

#include <stdint.h>

#include "../config/MapConfig.h"
#include "../config/RobotConfig.h"

// Parsed command from the smartphone.
struct Command {
    enum class Type : uint8_t {
        NONE = 0,
        FIRE,
        STOP,
        STATUS,
        RESET,
        HOME,
        REFILL_DONE,
        DEBUG_ON,
        DEBUG_OFF,
        SIM_JUNCTION,
        SIM_LINE,
        SIM_FLAME,
        SIM_WATER,
        SIM_CLEAR,
        SIM_BAR,    // inject one arrival bar
        SIM_END,    // inject the end of the driveway
        BENCH,      // bench mode on/off
        BAD,
    };

    Type type = Type::NONE;
    navmap::NodeId target = navmap::FIRE_STATION;
    uint8_t value = 0;  // SIM payload
};

// Line protocol parser. Deliberately free of Arduino calls so the exact same
// code is unit tested on the host (test/host/test_protocol.cpp).
//
// Grammar (one command per line, '\n' terminated, '\r' ignored):
//   FIRE:HOUSE_<n>
//   STOP | STATUS | RESET | HOME | REFILL:DONE | DBG:0 | DBG:1
//   SIM:JUNCTION | SIM:LINE:<0-31> | SIM:FLAME:<0-3>
//   SIM:WATER:<0|1> | SIM:CLEAR
//   SIM:BAR | SIM:END | BENCH:<0|1>
namespace protocol {

// Parses one line (without the newline). Returns false for anything that is
// not a complete, well-formed command.
bool parse(const char* line, Command& out);

// Renders a house id as the protocol token, e.g. "HOUSE_3".
// Returns false for nodes that are not houses.
bool houseName(navmap::NodeId node, char* buffer, uint8_t size);

}  // namespace protocol
