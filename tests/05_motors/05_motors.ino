// Module test — drive servos (D12/D13)
//
// Self-scoring bench test. FIRST RUN WITH THE WHEELS OFF THE GROUND.
//
//   'f'  forward 2 s      'b'  backward 2 s
//   'l'  spin left 1.5 s  'r'  spin right 1.5 s
//   's'  stop immediately
//   't'  straight-line test: drive 2 s and report the drift implied by the
//        built-in expectation (operator scores the result)
//   'p'  pulse sweep: steps the stop pulse by the current sweep step so you
//        can find the true mechanical stop point (wheels off the ground)
//   '+' / '-'  raise / lower the sweep step
//   'k'  kill (immediate stop, latched until 'x')
//   'x'  clear the emergency-stop latch
//
// PASS criteria
//   * 'f' moves the robot forward, both wheels in the same direction
//   * 's' leaves both wheels completely still
//   * 'l'/'r' rotate the robot in place without translating
//
// The straight-line drift is measured by the operator: mark the start, drive
// forward 1 m, and measure the lateral error. Record it in docs/calibration.md.

#include <Arduino.h>

#include "src/config/PinConfig.h"
#include "src/config/RobotConfig.h"
#include "src/control/MotorController.h"

MotorController motors;

// Pulse sweep state (calibration of SERVO_STOP_US).
int16_t g_offsetUs = 0;
int16_t g_sweepStepUs = 20;

void report() {
    Serial.print(F("Lspeed="));
    Serial.print(motors.leftSpeed());
    Serial.print(F(" Rspeed="));
    Serial.print(motors.rightSpeed());
    Serial.print(F("  Lup="));
    Serial.print(motors.leftPulseUs());
    Serial.print(F(" Rup="));
    Serial.print(motors.rightPulseUs());
    Serial.println();
}

void timedDrive(const __FlashStringHelper* label, int16_t left, int16_t right,
                uint32_t ms) {
    Serial.println(label);
    motors.setSpeeds(left, right);
    report();
    delay(ms);
    motors.stop();
    report();
}

void setup() {
    Serial.begin(9600);
    motors.begin();
    motors.stop();

    Serial.println(F("MOTOR TEST  (wheels off the ground first!)"));
    Serial.println(F("f=fwd b=back l=left r=right s=stop k=kill x=clear"));
    Serial.print(F("stop pulse="));
    Serial.print(cfg::SERVO_STOP_US);
    Serial.print(F("us  span="));
    Serial.print(cfg::SERVO_SPAN_US);
    Serial.print(F("us  base speed="));
    Serial.println(cfg::BASE_SPEED);
}

void loop() {
    if (Serial.available() == 0) return;

    const char c = static_cast<char>(Serial.read());

    switch (c) {
        case 'f':
            timedDrive(F("forward"), cfg::BASE_SPEED, cfg::BASE_SPEED, 2000);
            break;
        case 'b':
            timedDrive(F("backward"), -cfg::BASE_SPEED, -cfg::BASE_SPEED, 2000);
            break;
        case 'l':
            timedDrive(F("spin left"), -cfg::TURN_SPEED, cfg::TURN_SPEED, 1500);
            break;
        case 'r':
            timedDrive(F("spin right"), cfg::TURN_SPEED, -cfg::TURN_SPEED, 1500);
            break;
        case 's':
            motors.stop();
            Serial.println(F("STOP"));
            report();
            break;
        case 't':
            Serial.println(F("STRAIGHT TEST: mark start, drive 1 m, measure drift"));
            timedDrive(F("straight"), cfg::BASE_SPEED, cfg::BASE_SPEED, 2000);
            Serial.println(F("Record drift in docs/calibration.md"));
            break;
        case 'k':
            motors.emergencyStop();
            Serial.println(F("EMERGENCY STOP (send 'x' to clear)"));
            break;
        case 'x':
            motors.clearInhibit();
            motors.stop();
            Serial.println(F("cleared"));
            break;

        case 'p': {
            // Step the raw pulse around the configured stop value. The wheels
            // must be off the ground: this bypasses the speed model.
            g_offsetUs += g_sweepStepUs;
            if (g_offsetUs > 200) g_offsetUs = -200;

            const uint16_t pulse = static_cast<uint16_t>(
                static_cast<int16_t>(cfg::SERVO_STOP_US) + g_offsetUs);

            Serial.print(F("raw pulse "));
            Serial.print(pulse);
            Serial.print(F("us (offset "));
            Serial.print(g_offsetUs);
            Serial.println(F("us) - is the left wheel still?"));

            // Apply it to the left servo only, right stays at its stop value,
            // so the two sides can be compared independently.
            motors.writeRawPulses(pulse, cfg::SERVO_STOP_US);
            break;
        }

        case '+':
            if (g_sweepStepUs < 100) g_sweepStepUs += 10;
            Serial.print(F("sweep step "));
            Serial.print(g_sweepStepUs);
            Serial.println(F("us"));
            break;

        case '-':
            if (g_sweepStepUs > 10) g_sweepStepUs -= 10;
            Serial.print(F("sweep step "));
            Serial.print(g_sweepStepUs);
            Serial.println(F("us"));
            break;
        default:
            Serial.println(F("unknown key"));
            break;
    }
}
