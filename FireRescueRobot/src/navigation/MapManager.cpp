#include "MapManager.h"

namespace navmap {
namespace {

struct QueueEntry {
    NodeId node;
    uint8_t cost;
};

bool hasDuplicateDirection(NodeId node) {
    uint8_t seen = 0;
    const uint8_t total = edgeCount();
    for (uint8_t i = 0; i < total; ++i) {
        const MapEdge& edge = edgeAt(i);
        Dir dir;
        if (edge.a == node) {
            dir = edge.dir_from_a;
        } else if (edge.b == node) {
            dir = opposite(edge.dir_from_a);
        } else {
            continue;
        }
        const uint8_t mask = static_cast<uint8_t>(1u << static_cast<uint8_t>(dir));
        if (seen & mask) return true;
        seen |= mask;
    }
    return false;
}

}  // namespace

uint8_t MapManager::neighbors(NodeId node, Neighbor* out, uint8_t maxOut) const {
    uint8_t count = 0;
    const uint8_t total = edgeCount();
    for (uint8_t i = 0; i < total && count < maxOut; ++i) {
        const MapEdge& edge = edgeAt(i);
        if (edge.a == node) {
            out[count++] = {edge.b, edge.dir_from_a};
        } else if (edge.b == node) {
            out[count++] = {edge.a, opposite(edge.dir_from_a)};
        }
    }
    return count;
}

bool MapManager::findDirection(NodeId from, NodeId to, Dir& out) const {
    const uint8_t total = edgeCount();
    for (uint8_t i = 0; i < total; ++i) {
        const MapEdge& edge = edgeAt(i);
        if (edge.a == from && edge.b == to) {
            out = edge.dir_from_a;
            return true;
        }
        if (edge.b == from && edge.a == to) {
            out = opposite(edge.dir_from_a);
            return true;
        }
    }
    return false;
}

MapStatus MapManager::validate() const {
    const uint8_t total = edgeCount();

    // Basic edge sanity: no self loops, no out-of-range nodes, no NONE dirs.
    for (uint8_t i = 0; i < total; ++i) {
        const MapEdge& edge = edgeAt(i);
        if (edge.a >= NODE_COUNT || edge.b >= NODE_COUNT) return MapStatus::BAD_EDGE;
        if (edge.a == edge.b) return MapStatus::BAD_EDGE;
        if (edge.dir_from_a == Dir::NONE) return MapStatus::BAD_EDGE;
        // Registering the same pair twice is a modelling error.
        for (uint8_t j = i + 1; j < total; ++j) {
            const MapEdge& other = edgeAt(j);
            if ((edge.a == other.a && edge.b == other.b) ||
                (edge.a == other.b && edge.b == other.a)) {
                return MapStatus::BAD_EDGE;
            }
        }
    }

    // Every node must know at most one edge per compass direction.
    for (uint8_t n = 0; n < NODE_COUNT; ++n) {
        if (hasDuplicateDirection(static_cast<NodeId>(n))) {
            return MapStatus::DUPLICATE_DIRECTION;
        }
    }

    // Fire station must be a leaf so it can be recognised as a destination.
    if (!isDestination(FIRE_STATION)) return MapStatus::UNREACHABLE_STATION;

    // Destinations need a code. Non-zero codes must be unique; 0 = no marker.
    uint8_t codes = 0;
    for (uint8_t n = 0; n < NODE_COUNT; ++n) {
        const NodeId node = static_cast<NodeId>(n);
        if (!isDestination(node)) continue;
        const uint8_t code = arrivalCode(node);
        if (code == 0xFF) return MapStatus::BAD_DESTINATION;
        // Codes must be small enough for the arrival detector. Code 0 means
        // "no bar marker", so several destinations may share it.
        if (code > MAX_ARRIVAL_CODE) return MapStatus::BAD_DESTINATION;
        if (code != 0) {
            if (codes & (1u << code)) return MapStatus::DUPLICATE_CODE;
            codes |= static_cast<uint8_t>(1u << code);
        }
    }

    // BFS from the fire station to prove connectivity.
    bool visited[NODE_COUNT] = {false};
    QueueEntry queue[NODE_COUNT];
    uint8_t head = 0;
    uint8_t tail = 0;
    queue[tail++] = {FIRE_STATION, 0};
    visited[FIRE_STATION] = true;
    uint8_t reached = 1;

    while (head < tail) {
        const NodeId current = queue[head++].node;
        Neighbor list[NODE_COUNT];
        const uint8_t count = neighbors(current, list, NODE_COUNT);
        for (uint8_t i = 0; i < count; ++i) {
            if (visited[list[i].node]) continue;
            visited[list[i].node] = true;
            ++reached;
            if (tail < NODE_COUNT) queue[tail++] = {list[i].node, 0};
        }
    }
    if (reached != NODE_COUNT) return MapStatus::DISCONNECTED;

    return MapStatus::OK;
}

const char* mapStatusName(MapStatus status) {
    switch (status) {
        case MapStatus::OK: return "OK";
        case MapStatus::BAD_EDGE: return "BAD_EDGE";
        case MapStatus::DUPLICATE_DIRECTION: return "DUPLICATE_DIRECTION";
        case MapStatus::DISCONNECTED: return "DISCONNECTED";
        case MapStatus::BAD_DESTINATION: return "BAD_DESTINATION";
        case MapStatus::DUPLICATE_CODE: return "DUPLICATE_CODE";
        case MapStatus::UNREACHABLE_STATION: return "UNREACHABLE_STATION";
        default: return "UNKNOWN";
    }
}

}  // namespace navmap
