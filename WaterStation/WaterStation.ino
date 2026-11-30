// Water station controller.
//
// RC522 NFC reader detects the robot tag. A valid tag starts a fixed-time
// fill. Repeated tag reads during the fill do not extend it, and a cooldown
// blocks another fill for COOLDOWN_MS after the pump stops.
//
// Wiring (Arduino Uno):
//   RC522 SDA/SS -> D10
//   RC522 SCK    -> D13
//   RC522 MOSI   -> D11
//   RC522 MISO   -> D12
//   RC522 RST    -> D9
//   RC522 VCC    -> 3.3V (do not use 5V)
//   RC522 GND    -> GND
//   Relay IN     -> D6
//   LED idle     -> D4
//   LED filling  -> D5
//   LED done     -> D7
//
// RC522 is a 3.3V part. Its inputs are not 5V tolerant on every board. Use a
// level shifter or resistor dividers on SCK/MOSI/SS if the module does not
// include one.

#include <SPI.h>
#include <MFRC522.h>

namespace {

constexpr uint8_t PIN_RELAY = 6;
constexpr bool RELAY_ACTIVE_LOW = true;

constexpr uint8_t PIN_LED_IDLE = 4;
constexpr uint8_t PIN_LED_FILL = 5;
constexpr uint8_t PIN_LED_DONE = 7;

constexpr uint8_t PIN_RC522_SS = 10;
constexpr uint8_t PIN_RC522_RST = 9;

constexpr uint32_t FILL_MS = 3000;
constexpr uint32_t COOLDOWN_MS = 30000;
constexpr uint32_t TAG_RELEASE_MS = 500;
constexpr uint32_t POLL_MS = 100;
constexpr uint32_t BLINK_MS = 250;

constexpr uint8_t UID_LEN = 4;
// Fill this with the robot tag UID printed on the serial monitor.
// All zero means "not set": the reader prints UIDs but never starts a fill.
const uint8_t ROBOT_UID[UID_LEN] = {0x00, 0x00, 0x00, 0x00};
constexpr bool ACCEPT_ANY_TAG = false;

MFRC522 rfid(PIN_RC522_SS, PIN_RC522_RST);

enum class State : uint8_t { IDLE, FILLING, COOLDOWN, ERROR };

State state = State::IDLE;
uint32_t stateSince = 0;
uint32_t lastPoll = 0;
uint32_t tagAbsentSince = 0;
bool tagAbsentActive = false;
bool tagPresent = false;
bool tagReleased = true;
bool blinkOn = false;
uint32_t lastBlink = 0;

void relayWrite(bool on) {
    const bool level = RELAY_ACTIVE_LOW ? !on : on;
    digitalWrite(PIN_RELAY, level ? HIGH : LOW);
}

void leds(bool idle, bool filling, bool done) {
    digitalWrite(PIN_LED_IDLE, idle ? HIGH : LOW);
    digitalWrite(PIN_LED_FILL, filling ? HIGH : LOW);
    digitalWrite(PIN_LED_DONE, done ? HIGH : LOW);
}

bool uidIsSet() {
    for (uint8_t i = 0; i < UID_LEN; ++i) {
        if (ROBOT_UID[i] != 0) return true;
    }
    return false;
}

bool uidMatches(const MFRC522::Uid& uid) {
    if (ACCEPT_ANY_TAG) return true;
    if (!uidIsSet()) return false;
    if (uid.size != UID_LEN) return false;
    for (uint8_t i = 0; i < UID_LEN; ++i) {
        if (uid.uidByte[i] != ROBOT_UID[i]) return false;
    }
    return true;
}

void printUid(const MFRC522::Uid& uid) {
    Serial.print(F("UID:"));
    for (uint8_t i = 0; i < uid.size; ++i) {
        Serial.print(' ');
        if (uid.uidByte[i] < 0x10) Serial.print('0');
        Serial.print(uid.uidByte[i], HEX);
    }
    Serial.println();
}

void startFill(uint32_t now) {
    relayWrite(true);
    state = State::FILLING;
    stateSince = now;
    leds(false, true, false);
    Serial.print(F("FILL start "));
    Serial.print(FILL_MS / 1000);
    Serial.println(F(" s"));
}

void stopFill(uint32_t now) {
    relayWrite(false);
    state = State::COOLDOWN;
    stateSince = now;
    tagReleased = false;
    blinkOn = false;
    lastBlink = now;
    leds(false, false, true);
    Serial.print(F("FILL done, cooldown "));
    Serial.print(COOLDOWN_MS / 1000);
    Serial.println(F(" s"));
}

// Wakes both IDLE and HALTed ISO14443-A tags so presence stays accurate while
// the robot remains parked over the reader (PICC_IsNewCardPresent sends REQA,
// which ignores HALTed tags and would falsely report absence or deadlock a
// robot that returns during cooldown).
bool detectCard() {
    byte atqa[2];
    byte atqaSize = sizeof(atqa);
    rfid.PCD_WriteRegister(MFRC522::TxModeReg, 0x00);
    rfid.PCD_WriteRegister(MFRC522::RxModeReg, 0x00);
    rfid.PCD_WriteRegister(MFRC522::ModWidthReg, 0x26);
    const MFRC522::StatusCode status = rfid.PICC_WakeupA(atqa, &atqaSize);
    return status == MFRC522::STATUS_OK || status == MFRC522::STATUS_COLLISION;
}

void pollTag(uint32_t now) {
    if (now - lastPoll < POLL_MS) return;
    lastPoll = now;

    if (!detectCard() || !rfid.PICC_ReadCardSerial()) {
        tagPresent = false;
        if (!tagAbsentActive) {
            tagAbsentActive = true;
            tagAbsentSince = now;
        }
        return;
    }

    tagPresent = true;
    tagAbsentActive = false;
    const bool valid = uidMatches(rfid.uid);
    if (!valid) {
        printUid(rfid.uid);
        Serial.println(F("unknown tag ignored"));
        rfid.PICC_HaltA();
        return;
    }

    if (state == State::IDLE) {
        startFill(now);
    } else if (state == State::FILLING) {
        Serial.println(F("tag ignored during fill"));
    } else if (state == State::COOLDOWN) {
        Serial.println(F("tag ignored during cooldown"));
    }
    rfid.PICC_HaltA();
}

void updateState(uint32_t now) {
    switch (state) {
        case State::FILLING:
            if (now - stateSince >= FILL_MS) stopFill(now);
            break;

        case State::COOLDOWN:
            if (!tagReleased && !tagPresent && tagAbsentActive &&
                (now - tagAbsentSince) >= TAG_RELEASE_MS) {
                tagReleased = true;
            }
            if ((now - stateSince) >= COOLDOWN_MS && tagReleased) {
                state = State::IDLE;
                stateSince = now;
                leds(true, false, false);
                Serial.println(F("IDLE"));
            }
            break;

        default:
            break;
    }
}

void updateLeds(uint32_t now) {
    if (state != State::COOLDOWN && state != State::ERROR) return;
    if (now - lastBlink < BLINK_MS) return;
    lastBlink = now;
    blinkOn = !blinkOn;
    leds(state == State::ERROR, false, blinkOn);
}

}  // namespace

void setup() {
    // Drive the safe output level before enabling OUTPUT so an active-LOW
    // relay does not pulse LOW for a few microseconds at boot.
    relayWrite(false);
    pinMode(PIN_RELAY, OUTPUT);

    pinMode(PIN_LED_IDLE, OUTPUT);
    pinMode(PIN_LED_FILL, OUTPUT);
    pinMode(PIN_LED_DONE, OUTPUT);
    leds(false, false, false);

    Serial.begin(9600);
    SPI.begin();
    rfid.PCD_Init();

    const uint8_t version = rfid.PCD_ReadRegister(MFRC522::VersionReg);
    if (version == 0x00 || version == 0xFF) {
        state = State::ERROR;
        leds(true, false, false);
        Serial.println(F("RC522 not found"));
    } else {
        state = State::IDLE;
        leds(true, false, false);
        Serial.print(F("RC522 ready 0x"));
        Serial.print(version, HEX);
        Serial.println();
    }

    stateSince = millis();
    tagAbsentSince = stateSince;
    tagAbsentActive = true;
    tagReleased = true;
    lastPoll = stateSince;
    lastBlink = stateSince;

    if (!uidIsSet() && !ACCEPT_ANY_TAG) {
        Serial.println(F("ROBOT_UID is empty: tag UID is printed but fill is blocked"));
    }
}

void loop() {
    const uint32_t now = millis();
    if (state != State::ERROR) {
        pollTag(now);
        updateState(now);
    }
    updateLeds(now);
}
