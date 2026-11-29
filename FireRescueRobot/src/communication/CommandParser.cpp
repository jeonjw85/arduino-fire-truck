#include "CommandParser.h"

#include <string.h>

#include "../config/PinConfig.h"

namespace protocol {
namespace {

bool startsWith(const char* text, const char* prefix) {
    while (*prefix) {
        if (*text++ != *prefix++) return false;
    }
    return true;
}

bool equals(const char* a, const char* b) {
    return strcmp(a, b) == 0;
}

bool parseValue(const char* text, uint8_t& out) {
    if (*text == '\0') return false;
    uint16_t value = 0;
    while (*text) {
        if (*text < '0' || *text > '9') return false;
        value = static_cast<uint16_t>(value * 10 + (*text - '0'));
        if (value > 255) return false;
        ++text;
    }
    out = static_cast<uint8_t>(value);
    return true;
}

bool parseHouse(const char* text, navmap::NodeId& out) {
    if (!startsWith(text, "HOUSE_")) return false;
    const char digit = text[6];
    if (digit < '1' || digit > '9') return false;
    if (text[7] != '\0') return false;

    const uint8_t offset = static_cast<uint8_t>(digit - '1');
    const uint8_t raw = static_cast<uint8_t>(navmap::HOUSE_1) + offset;
    // HOUSE_5+ would collide with WATER_STATION; houses are HOUSE_1..HOUSE_4.
    if (raw > static_cast<uint8_t>(navmap::HOUSE_4)) return false;

    const navmap::NodeId node = static_cast<navmap::NodeId>(raw);
    if (!navmap::isDestination(node)) return false;
    if (navmap::arrivalCode(node) == 0xFF) return false;
    out = node;
    return true;
}

}  // namespace

bool parse(const char* line, Command& out) {
    out = Command();
    if (line == nullptr || *line == '\0') return false;

    if (startsWith(line, "FIRE:")) {
        navmap::NodeId house;
        if (!parseHouse(line + 5, house)) return false;
        out.type = Command::Type::FIRE;
        out.target = house;
        return true;
    }

    if (equals(line, "STOP")) {
        out.type = Command::Type::STOP;
        return true;
    }
    if (equals(line, "STATUS")) {
        out.type = Command::Type::STATUS;
        return true;
    }
    if (equals(line, "RESET")) {
        out.type = Command::Type::RESET;
        return true;
    }
    if (equals(line, "HOME")) {
        out.type = Command::Type::HOME;
        return true;
    }
    if (equals(line, "REFILL:DONE")) {
        out.type = Command::Type::REFILL_DONE;
        return true;
    }
    if (equals(line, "DBG:1")) {
        out.type = Command::Type::DEBUG_ON;
        return true;
    }
    if (equals(line, "DBG:0")) {
        out.type = Command::Type::DEBUG_OFF;
        return true;
    }

    if (!cfg::SIMULATION_ENABLED) return false;

    if (equals(line, "SIM:JUNCTION")) {
        out.type = Command::Type::SIM_JUNCTION;
        return true;
    }
    if (equals(line, "SIM:CLEAR")) {
        out.type = Command::Type::SIM_CLEAR;
        return true;
    }
    if (equals(line, "SIM:BAR")) {
        out.type = Command::Type::SIM_BAR;
        return true;
    }
    if (equals(line, "SIM:END")) {
        out.type = Command::Type::SIM_END;
        return true;
    }
    if (startsWith(line, "BENCH:")) {
        if (!parseValue(line + 6, out.value)) return false;
        if (out.value > 1) return false;
        out.type = Command::Type::BENCH;
        return true;
    }
    if (startsWith(line, "SIM:LINE:")) {
        if (!parseValue(line + 9, out.value)) return false;
        // 0..31 force a mask; 255 restores the real sensors.
        if (out.value > pins::LINE_MASK_ALL_BLACK && out.value != 255) {
            return false;
        }
        out.type = Command::Type::SIM_LINE;
        return true;
    }
    if (startsWith(line, "SIM:FLAME:")) {
        if (!parseValue(line + 10, out.value)) return false;
        if (out.value > 3) return false;
        out.type = Command::Type::SIM_FLAME;
        return true;
    }
    if (startsWith(line, "SIM:WATER:")) {
        if (!parseValue(line + 10, out.value)) return false;
        if (out.value > 1) return false;
        out.type = Command::Type::SIM_WATER;
        return true;
    }
    return false;
}

bool houseName(navmap::NodeId node, char* buffer, uint8_t size) {
    if (node < navmap::HOUSE_1 || node > navmap::HOUSE_4) return false;
    if (size < 8) return false;
    const uint8_t index = static_cast<uint8_t>(node - navmap::HOUSE_1) + 1;
    buffer[0] = 'H';
    buffer[1] = 'O';
    buffer[2] = 'U';
    buffer[3] = 'S';
    buffer[4] = 'E';
    buffer[5] = '_';
    buffer[6] = static_cast<char>('0' + index);
    buffer[7] = '\0';
    return true;
}

}  // namespace protocol
