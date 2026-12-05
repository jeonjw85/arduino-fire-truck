// Module test - pump and relay safety (D6)
//
// SAFETY: disconnect the pump from its battery for the first part.
// Only run the wet test with the pump in a container of water.
//
// PASS criteria
//   * at boot the relay is OFF (no click, pin at its safe level)
//   * 'r' energises for 1 s then releases
//   * 'o' forces ON until 'x'
//   * 'x' always turns it OFF immediately
//   * 'm' checks the max-on cutoff by running PUMP_MAX_ON_MS and verifying the
//        controller reports exceededMaxOn() at the end
//
// This sketch drives PumpController directly, so it verifies the same
// polarity and timeout code the mission uses.

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/control/PumpController.h"

PumpController pump;

void report() {
    Serial.print(F("relayPin="));
    Serial.print(pump.relayPinLevel() == HIGH ? F("HIGH") : F("LOW"));
    Serial.print(F("  pump="));
    Serial.print(pump.isOn() ? F("ON ") : F("off"));
    Serial.print(F("  onFor="));
    Serial.print(pump.onDuration(millis()));
    Serial.println(F("ms"));
}

void setup() {
    Serial.begin(9600);

    // Safe level before enabling OUTPUT, exactly like the shipping firmware.
    digitalWrite(pins::RELAY, cfg::RELAY_ACTIVE_LOW ? HIGH : LOW);
    pinMode(pins::RELAY, OUTPUT);

    pump.begin();

    Serial.println(F("PUMP / RELAY TEST"));
    Serial.println(F("r=1s pulse  o=force ON  x=OFF  m=max-on check"));
    Serial.print(F("RELAY_ACTIVE_LOW="));
    Serial.println(cfg::RELAY_ACTIVE_LOW ? F("true") : F("false"));
    Serial.print(F("PUMP_MAX_ON_MS="));
    Serial.println(cfg::PUMP_MAX_ON_MS);

    report();

    // Boot safety: the pump must be off. If it is on, the polarity is wrong.
    if (pump.isOn()) {
        Serial.println(F("FAIL: pump ON at boot -> invert RELAY_ACTIVE_LOW"));
    } else {
        Serial.println(F("PASS: pump OFF at boot"));
    }
}

void loop() {
    if (Serial.available() == 0) return;

    const char c = static_cast<char>(Serial.read());

    switch (c) {
        case 'r':
            Serial.println(F("pulse ON 1 s"));
            pump.on(millis());
            report();
            delay(1000);
            pump.off();
            Serial.println(F("pulse done"));
            report();
            break;

        case 'o':
            pump.force(true);
            Serial.println(F("FORCED ON - send x to stop"));
            report();
            break;

        case 'x':
            pump.force(false);
            pump.off();
            Serial.println(F("OFF"));
            report();
            break;

        case 'm': {
            // Verify the max-on guard using the same call the mission makes.
            Serial.println(F("max-on check (pump will run to the limit)"));
            pump.on(millis());
            const uint32_t start = millis();
            while (!pump.exceededMaxOn(millis())) {
                if (millis() - start > cfg::PUMP_MAX_ON_MS + 2000) {
                    Serial.println(F("FAIL: exceededMaxOn never fired"));
                    pump.off();
                    return;
                }
            }
            Serial.println(F("PASS: max-on cutoff reached"));
            pump.off();
            report();
            break;
        }

        default:
            Serial.println(F("unknown key"));
            break;
    }
}
