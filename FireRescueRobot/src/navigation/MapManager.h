#pragma once

#include <stdint.h>

#include "../config/MapConfig.h"

// Generic graph queries over the table in MapConfig.cpp.
// Contains no Arduino dependencies so it can be unit tested on the host.

namespace navmap {

enum class MapStatus : uint8_t {
    OK = 0,
    BAD_EDGE,
    DUPLICATE_DIRECTION,
    DISCONNECTED,
    BAD_DESTINATION,      // leaf without an arrival code
    DUPLICATE_CODE,       // two destinations share an arrival code
    UNREACHABLE_STATION,  // fire station is not a destination
};

struct Neighbor {
    NodeId node;
    Dir dir;  // direction leaving `node` toward this neighbour
};

class MapManager {
   public:
    // Structural validation performed once at boot. A map that fails this
    // check must not be used for a mission.
    MapStatus validate() const;

    // Fills `out` with neighbours of `node`. Returns the number written.
    uint8_t neighbors(NodeId node, Neighbor* out, uint8_t maxOut) const;

    // Compass direction of the edge from -> to. False when not adjacent.
    bool findDirection(NodeId from, NodeId to, Dir& out) const;

};

const char* mapStatusName(MapStatus status);

}  // namespace navmap
