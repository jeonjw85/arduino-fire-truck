#include "BluetoothManager.h"

void BluetoothManager::begin() {
    Serial.begin(cfg::SERIAL_BAUD);
    length_ = 0;
    overrun_ = false;
    head_ = tail_ = count_ = 0;

    // Announce readiness. STATUS:IDLE is also the documented "boot complete"
    // message, so the phone knows the link is alive.
    Serial.print(F("STATUS:IDLE\n"));
}

void BluetoothManager::update(uint32_t now) {
    (void)now;
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());

        // Tolerate CRLF from phone apps.
        if (c == '\r') continue;

        if (c == '\n') {
            if (overrun_) {
                overrun_ = false;
                length_ = 0;
                ++badLines_;
                Serial.print(F("ERROR:BAD_COMMAND\n"));
                continue;
            }
            if (length_ == 0) continue;

            line_[length_] = '\0';
            Command command;
            if (protocol::parse(line_, command)) {
                if (!enqueue(command)) {
                    ++droppedCommands_;
                    Serial.print(F("ERROR:BUSY\n"));
                }
            } else {
                ++badLines_;
                Serial.print(F("ERROR:BAD_COMMAND\n"));
            }
            length_ = 0;
            continue;
        }

        if (overrun_) continue;

        if (length_ < sizeof(line_) - 1) {
            line_[length_++] = c;
        } else {
            // Overlong line: drop everything up to the next newline instead of
            // parsing a truncated fragment.
            overrun_ = true;
            length_ = 0;
        }
    }
}

bool BluetoothManager::enqueue(const Command& command) {
    if (count_ >= cfg::BT_COMMAND_QUEUE_SIZE) {
        // Emergency STOP must never be dropped when the queue is saturated.
        if (command.type == Command::Type::STOP) {
            head_ = 0;
            tail_ = 1 % cfg::BT_COMMAND_QUEUE_SIZE;
            count_ = 1;
            queue_[0] = command;
            return true;
        }
        return false;
    }
    queue_[tail_] = command;
    tail_ = static_cast<uint8_t>((tail_ + 1) % cfg::BT_COMMAND_QUEUE_SIZE);
    ++count_;
    return true;
}

bool BluetoothManager::poll(Command& out) {
    if (count_ == 0) return false;
    out = queue_[head_];
    head_ = static_cast<uint8_t>((head_ + 1) % cfg::BT_COMMAND_QUEUE_SIZE);
    --count_;
    return true;
}

void BluetoothManager::println(const char* text) {
    Serial.print(text);
    Serial.print('\n');
}

void BluetoothManager::sendRaw(const char* text) { println(text); }

void BluetoothManager::sendAck(navmap::NodeId house) {
    Serial.print(F("ACK:"));
    Serial.print(navmap::nodeName(house));
    Serial.print('\n');
}

void BluetoothManager::sendStatus(const char* status) {
    Serial.print(F("STATUS:"));
    Serial.print(status);
    Serial.print('\n');
}

void BluetoothManager::sendResult(const char* result) {
    Serial.print(F("RESULT:"));
    Serial.print(result);
    Serial.print('\n');
}

void BluetoothManager::sendError(const char* code) {
    Serial.print(F("ERROR:"));
    Serial.print(code);
    Serial.print('\n');
}

void BluetoothManager::debug(const char* text) {
    if (!debugEnabled_) return;
    Serial.print(F("DBG:"));
    Serial.print(text);
    Serial.print('\n');
}
