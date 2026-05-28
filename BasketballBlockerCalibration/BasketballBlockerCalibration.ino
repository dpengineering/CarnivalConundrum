
//      ******************************************************************
//      *                                                                *
//      *              BasketballBlockerCalibration.ino                  *
//      *                                                                *
//      *   DPEA Basketball Blocker - Travel Calibration Tool            *
//      *                                                                *
//      *   Use this sketch ONCE to measure the full rod travel in       *
//      *   stepper steps, then copy the result into BasketballBlocker.  *
//      *   ino as ROD_TRAVEL_MM (or override FULL_EXTEND_STEPS directly *
//      *   if you prefer to skip the physical-units math).              *
//      *                                                                *
//      *   Procedure:                                                   *
//      *      1) Upload this sketch to the AMIBJr.2 (Nano Every)        *
//      *      2) Open the Serial Monitor at 9600 baud                   *
//      *      3) Wait for the stepper to home to the fully-extended      *
//      *         (blocking) position — position becomes 0.              *
//      *      4) Hold the OPEN button (D4) to jog the rods OPEN        *
//      *         Hold the EXTEND button (D12) to jog the rods EXTENDED  *
//      *         Release either button to stop.                         *
//      *      5) Jog until the rods are fully retracted (fully open).   *
//      *         Read the step count from the Serial Monitor.           *
//      *      6) In BasketballBlocker.ino set:                          *
//      *              FULL_EXTEND_STEPS = <that value>                  *
//      *         OR, if you prefer physical units:                      *
//      *              ROD_TRAVEL_MM = <that value> / STEPS_PER_REV      *
//      *                              * SCREW_PITCH_MM                  *
//      *                                                                *
//      *   Safety:                                                      *
//      *      The EXTEND jog has a soft limit at step 0 (home) — the   *
//      *      motor decelerates and stops at the home position and will  *
//      *      not drive past it.                                         *
//      *      The home limit switch also acts as a hard stop.           *
//      *                                                                *
//      ******************************************************************

#include <Arduino.h>
#include "AMIBJr.h"
#include "FlexyStepper.h"


// ─────────────────────────────────────────────────────────────────────────────
//  Constants
//  Must match the values in BasketballBlocker.ino.
// ─────────────────────────────────────────────────────────────────────────────

const int STEPPER_MICROSTEPPING = 4;   // 200 × 4 = 800 steps/rev

// Jog buttons — use the outermost preset buttons from the main sketch.
const int OPEN_JOG_BUTTON_PIN   = 4;   // D4 — jog toward fully open
const int EXTEND_JOG_BUTTON_PIN = 12;  // D12 — jog toward fully extended

// Motion parameters
const float JOG_SPEED_STEPS_PER_SECOND             = 1600.0f;
const float HOMING_SPEED_STEPS_PER_SECOND          = 400.0f;
const float STEPPER_ACCEL_STEPS_PER_SECOND_PER_SECOND = 1600.0f;

// Large targets used while jogging so FlexyStepper never starts its
// deceleration ramp while the button is still held.
const long INFINITE_OPEN_TARGET   =  1000000000L;
const long INFINITE_EXTEND_TARGET = -1000000000L;

// Maximum steps allowed during the initial homing move. If the home sensor
// never triggers within this distance, the sketch drops into jogging mode
// anyway so you can diagnose the wiring.
const long HOMING_MAX_STEPS = 100000L;

// Home sensor polarity (INPUT_PULLUP: LOW = triggered)
const int HOME_SENSOR_TRIGGERED = LOW;

// How often to print the current step count.
const unsigned long PRINT_INTERVAL_MS = 250;


// ─────────────────────────────────────────────────────────────────────────────
//  Globals
// ─────────────────────────────────────────────────────────────────────────────

FlexyStepper       stepper;
static unsigned long g_lastPrintMs = 0;


// ─────────────────────────────────────────────────────────────────────────────
//  Setup
// ─────────────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(9600);
    delay(100);
    Serial.println(F("BasketballBlockerCalibration starting..."));
    Serial.println(F("Homing - driving toward fully-extended until home sensor triggers."));

    setupAMIBJr(STEPPER_MICROSTEPPING);

    pinMode(HOME_SENSOR_PIN,      INPUT_PULLUP);
    pinMode(OPEN_JOG_BUTTON_PIN,  INPUT_PULLUP);
    pinMode(EXTEND_JOG_BUTTON_PIN, INPUT_PULLUP);

    digitalWrite(STEPPER_ENABLE_PIN, STEPPER_ENABLE_ENABLED);
    stepper.connectToPins(STEPPER_STEP_PIN, STEPPER_DIRECTION_PIN);
    stepper.setAccelerationInStepsPerSecondPerSecond(STEPPER_ACCEL_STEPS_PER_SECOND_PER_SECOND);

    // 3-phase homing: fast approach → back-off → slow re-approach at 1/8 speed.
    // Blocking during startup only. Direction -1 = toward fully extended.
    bool homed = stepper.moveToHomeInStepsReal(
        -1,
        HOMING_SPEED_STEPS_PER_SECOND,
        HOMING_MAX_STEPS,
        HOME_SENSOR_PIN);

    // Anchor target to match zeroed position so processMovement() stays idle.
    stepper.setTargetPositionInSteps(0);

    if (!homed) {
        Serial.println(F("WARNING: home sensor never triggered within HOMING_MAX_STEPS."));
        Serial.println(F("Check HOME_SENSOR_PIN wiring. Position is arbitrary (not 0)."));
    } else {
        Serial.println(F("Homed. Fully-extended position = 0."));
    }

    stepper.setSpeedInStepsPerSecond(JOG_SPEED_STEPS_PER_SECOND);

    Serial.println(F(""));
    Serial.println(F("Hold D4  (OPEN button)   to jog rods OPEN (toward fully open)."));
    Serial.println(F("Hold D12 (EXTEND button) to jog rods EXTENDED (toward home, soft limit at 0)."));
    Serial.println(F("Release to stop. When fully open, copy the step count into BasketballBlocker.ino."));
    Serial.println(F(""));
}


// ─────────────────────────────────────────────────────────────────────────────
//  Main Loop
// ─────────────────────────────────────────────────────────────────────────────

void loop() {
    runJogging();
    printPositionPeriodically();
}


// ─────────────────────────────────────────────────────────────────────────────
//  Jogging
// ─────────────────────────────────────────────────────────────────────────────

void runJogging() {
    static bool wasButtonHeld = false;

    bool openHeld   = (digitalRead(OPEN_JOG_BUTTON_PIN)   == LOW);
    bool extendHeld = (digitalRead(EXTEND_JOG_BUTTON_PIN) == LOW);

    // Hard limit: if the home sensor fires while jogging toward extended,
    // freeze immediately and re-anchor to 0.
    if (digitalRead(HOME_SENSOR_PIN) == HOME_SENSOR_TRIGGERED && extendHeld) {
        stepper.setCurrentPositionInSteps(0);
        stepper.setTargetPositionInSteps(0);
        wasButtonHeld = false;
        return;
    }

    if (openHeld && !extendHeld) {
        // Jog toward fully open — no hard limit in this direction.
        stepper.setTargetPositionInSteps(INFINITE_OPEN_TARGET);
        wasButtonHeld = true;
    } else if (extendHeld) {
        // Jog toward fully extended — soft limit at step 0 (home).
        // FlexyStepper's decel ramp stops the motor cleanly at 0.
        stepper.setTargetPositionInSteps(0);
        wasButtonHeld = true;
    } else {
        if (wasButtonHeld) {
            stepper.setTargetPositionToStop();
            wasButtonHeld = false;
        }
    }

    stepper.processMovement();
}


// ─────────────────────────────────────────────────────────────────────────────
//  Position Output
// ─────────────────────────────────────────────────────────────────────────────

void printPositionPeriodically() {
    unsigned long now = millis();
    if (now - g_lastPrintMs < PRINT_INTERVAL_MS)
        return;
    g_lastPrintMs = now;

    Serial.print(F("Position (steps): "));
    Serial.println(stepper.getCurrentPositionInSteps());
}

// -------------------------------------- End --------------------------------------
