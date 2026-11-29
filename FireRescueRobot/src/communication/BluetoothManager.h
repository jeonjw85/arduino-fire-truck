#pragma once

#include <Arduino.h>

#include "../config/MapConfig.h"
#include "../config/RobotConfig.h"
#include "CommandParser.h"

// HC-06 driver and line protocol on the hardware serial port (D0/D1).
//
// IMPORTANT: D0/D1 are shared with the USB bridge, so the serial monitor is
// not usable while the HC-06 is connected. Upload with the module detached
// from D0, or use the "DBG:" log lines over Bluetooth instead.
class BluetoothManager {
   public:
    void begin();

    // Reads available characters into the line buffer. Non-blocking.
    void update(uint32_t now);

    // Pops one fully parsed command. False when the queue is empty.
    bool poll(Command& out);

    // ---- Outgoing messages -------------------------------------------------
    void sendAck(navmap::NodeId house);
    void sendStatus(const char* status);
    void sendResult(const char* result);
    void sendError(const char* code);
    void sendRaw(const char* text);

    // "DBG:" prefixed diagnostics. Silently dropped when disabled.
    void debug(const char* text);

    void setDebugEnabled(bool enabled) { debugEnabled_ = enabled; }
    bool debugEnabled() const { return debugEnabled_; }

    // Diagnostics.
    uint16_t badLines() const { return badLines_; }
    uint16_t droppedCommands() const { return droppedCommands_; }

   private:
    bool enqueue(const Command& command);
    void println(const char* text);

    char line_[cfg::BT_RX_BUFFER_SIZE];
    uint8_t length_ = 0;
    bool overrun_ = false;

    Command queue_[cfg::BT_COMMAND_QUEUE_SIZE];
    uint8_t head_ = 0;
    uint8_t tail_ = 0;
    uint8_t count_ = 0;

    bool debugEnabled_ = cfg::DEBUG_ENABLED;
    uint16_t badLines_ = 0;
    uint16_t droppedCommands_ = 0;
};
