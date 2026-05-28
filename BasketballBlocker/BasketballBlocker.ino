
//      ******************************************************************
//      *                                                                *
//      *                    BasketballBlocker.ino                       *
//      *                                                                *
//      *      DPEA Basketball Blocker Controller                        *
//      *                                                                *
//      *   Drives two blocking rods via a stepper-powered leadscrew    *
//      *   to block a basketball from entering a hoop.                 *
//      *                                                                *
//      *   Hardware:                                                    *
//      *      AMIBJr.2 (Arduino Nano Every, ATmega4809)                 *
//      *      Stepper motor on DRV8825 channel                          *
//      *      Home sensor at the fully-extended (blocking) position     *
//      *      4 preset-position buttons                                 *
//      *      Indicator LED on D9                                        *
//      *                                                                *
//      *   Button layout:                                               *
//      *      D4  — Fully Open     (rods retracted, not blocking)      *
//      *      D5  — One-Third      (1/3 extended)                      *
//      *      D6  — Two-Thirds     (2/3 extended)                      *
//      *      D12 — Fully Extended (rods fully out, fully blocking)    *
//      *                                                                *
//      *   Behavior:                                                    *
//      *      On power-up: homes to fully-extended (blocking) position  *
//      *      Buttons move rods to preset positions non-blocking.       *
//      *      A new button press mid-move updates the target.           *
//      *                                                                *
//      *   Calibration:                                                  *
//      *      FULL_EXTEND_STEPS = 77777 (measured with                 *
//      *      BasketballBlockerCalibration sketch).                     *
//      *      Open Serial Monitor at 9600 baud to watch state.         *
//      *                                                                *
//      ******************************************************************

#include <Arduino.h>
#include "AMIBJr.h"
#include "FlexyStepper.h"


// ─────────────────────────────────────────────────────────────────────────────
//  Tunable Constants
// ─────────────────────────────────────────────────────────────────────────────

const int STEPPER_MICROSTEPPING = 4;   // 200 × 4 = 800 steps/rev

// Measured with BasketballBlockerCalibration: 0 = fully extended, 77777 = fully open.
const long FULL_EXTEND_STEPS = 77777L;

// Safety bound for homing. Must be larger than the full mechanical stroke so
// the deceleration ramp only fires in the fault case (sensor never triggers).
const long HOMING_MAX_STEPS = FULL_EXTEND_STEPS + 10000L;

// Motion parameters
const float STEPPER_SPEED_STEPS_PER_SECOND            = 3200.0f;
const float STEPPER_ACCEL_STEPS_PER_SECOND_PER_SECOND = 6400.0f;

// Direction the stepper must turn to reach the home sensor (fully extended).
// If the rods move the wrong way during homing, flip this to 1L.
const long HOMING_DIRECTION = -1L;

// Home sensor polarity. The sensor is wired INPUT_PULLUP so LOW = triggered.
const int HOME_SENSOR_TRIGGERED = LOW;


// ─────────────────────────────────────────────────────────────────────────────
//  Pin Assignments
//  Change these constants if you rewire the panel connectors.
// ─────────────────────────────────────────────────────────────────────────────

const int FULLY_OPEN_BUTTON_PIN     = 4;
const int ONE_THIRD_BUTTON_PIN      = 5;
const int TWO_THIRDS_BUTTON_PIN     = 6;
const int FULLY_EXTENDED_BUTTON_PIN = 12;

const int INDICATOR_LED_PIN = 9;


// ─────────────────────────────────────────────────────────────────────────────
//  Preset Positions (steps from home)
//
//  Step 0 = home = fully extended (rods out, fully blocking).
//  Positive steps = rods retracting toward fully open.
// ─────────────────────────────────────────────────────────────────────────────

const long POS_FULLY_EXTENDED = 0L;
const long POS_TWO_THIRDS     = FULL_EXTEND_STEPS / 3L;
const long POS_ONE_THIRD      = FULL_EXTEND_STEPS * 2L / 3L;
const long POS_FULLY_OPEN     = FULL_EXTEND_STEPS;


// ─────────────────────────────────────────────────────────────────────────────
//  Debounced Button
//  wasPressed() returns true exactly once per physical press.
//  Must be called every loop iteration for correct edge detection.
// ─────────────────────────────────────────────────────────────────────────────

struct DebouncedButton {
    int           pin;
    bool          lastStable;
    bool          lastRaw;
    unsigned long changeMs;

    static const unsigned long DEBOUNCE_MS = 25;

    void begin(int p) {
        pin        = p;
        lastStable = HIGH;
        lastRaw    = HIGH;
        changeMs   = 0;
        pinMode(pin, INPUT_PULLUP);
    }

    bool wasPressed() {
        bool          raw = digitalRead(pin);
        unsigned long now = millis();
        if (raw != lastRaw) { lastRaw = raw; changeMs = now; }
        if (now - changeMs >= DEBOUNCE_MS) {
            bool prev  = lastStable;
            lastStable = raw;
            if (prev == HIGH && lastStable == LOW) return true;
        }
        return false;
    }
};


// ─────────────────────────────────────────────────────────────────────────────
//  State Machine
// ─────────────────────────────────────────────────────────────────────────────

enum BlockerState {
    STATE_HOMING,   // driving toward home sensor on power-up
    STATE_RUNNING,  // normal operation — buttons set preset positions
    STATE_ERROR,    // home sensor never triggered; check wiring then reset
};


// ─────────────────────────────────────────────────────────────────────────────
//  Globals
// ─────────────────────────────────────────────────────────────────────────────

FlexyStepper stepper;

DebouncedButton btnFullyOpen;
DebouncedButton btnOneThird;
DebouncedButton btnTwoThirds;
DebouncedButton btnFullyExtended;

static BlockerState  g_state          = STATE_HOMING;
static unsigned long g_errorMsgLastMs = 0;


// ─────────────────────────────────────────────────────────────────────────────
//  Setup
// ─────────────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(9600);
    delay(100);
    Serial.println(F("BasketballBlocker starting..."));
    Serial.print(F("FULL_EXTEND_STEPS = "));
    Serial.println(FULL_EXTEND_STEPS);

    setupAMIBJr(STEPPER_MICROSTEPPING);

    pinMode(HOME_SENSOR_PIN, INPUT_PULLUP);
    pinMode(INDICATOR_LED_PIN, OUTPUT);
    digitalWrite(INDICATOR_LED_PIN, LOW);

    btnFullyOpen.begin(FULLY_OPEN_BUTTON_PIN);
    btnOneThird.begin(ONE_THIRD_BUTTON_PIN);
    btnTwoThirds.begin(TWO_THIRDS_BUTTON_PIN);
    btnFullyExtended.begin(FULLY_EXTENDED_BUTTON_PIN);

    digitalWrite(STEPPER_ENABLE_PIN, STEPPER_ENABLE_ENABLED);
    stepper.connectToPins(STEPPER_STEP_PIN, STEPPER_DIRECTION_PIN);
    stepper.setSpeedInStepsPerSecond(STEPPER_SPEED_STEPS_PER_SECOND);
    stepper.setAccelerationInStepsPerSecondPerSecond(STEPPER_ACCEL_STEPS_PER_SECOND_PER_SECOND);

    enterHoming();
}


// ─────────────────────────────────────────────────────────────────────────────
//  Main Loop
// ─────────────────────────────────────────────────────────────────────────────

void loop() {
    switch (g_state) {
        case STATE_HOMING:  runHoming();  break;
        case STATE_RUNNING: runRunning(); break;
        case STATE_ERROR:   runError();   break;
    }
}


// ─────────────────────────────────────────────────────────────────────────────
//  State Handlers
// ─────────────────────────────────────────────────────────────────────────────

//
// STATE_HOMING
//   Drive toward home sensor. Normal exit: sensor triggers → zero position →
//   STATE_RUNNING. Fault exit: HOMING_MAX_STEPS elapsed without trigger →
//   STATE_ERROR.
//
void runHoming() {
    if (digitalRead(HOME_SENSOR_PIN) == HOME_SENSOR_TRIGGERED) {
        stepper.setCurrentPositionInSteps(0);
        stepper.setTargetPositionInSteps(0);
        enterRunning();
        return;
    }

    if (stepper.motionComplete()) {
        enterError();
        return;
    }

    stepper.processMovement();
}

//
// STATE_RUNNING
//   Buttons command preset positions. A new press mid-move simply updates
//   the target; FlexyStepper handles acceleration/deceleration to the new
//   position automatically.
//
void runRunning() {
    bool pressedFullyOpen     = btnFullyOpen.wasPressed();
    bool pressedOneThird      = btnOneThird.wasPressed();
    bool pressedTwoThirds     = btnTwoThirds.wasPressed();
    bool pressedFullyExtended = btnFullyExtended.wasPressed();

    if (pressedFullyExtended) {
        stepper.setTargetPositionInSteps(POS_FULLY_EXTENDED);
        Serial.println(F("-> Fully Extended"));
    } else if (pressedTwoThirds) {
        stepper.setTargetPositionInSteps(POS_TWO_THIRDS);
        Serial.println(F("-> Two-Thirds"));
    } else if (pressedOneThird) {
        stepper.setTargetPositionInSteps(POS_ONE_THIRD);
        Serial.println(F("-> One-Third"));
    } else if (pressedFullyOpen) {
        stepper.setTargetPositionInSteps(POS_FULLY_OPEN);
        Serial.println(F("-> Fully Open"));
    }

    stepper.processMovement();
}

//
// STATE_ERROR
//   Terminal. Drain buttons (prevents queuing). Repeat reminder on Serial.
//
void runError() {
    btnFullyOpen.wasPressed();
    btnOneThird.wasPressed();
    btnTwoThirds.wasPressed();
    btnFullyExtended.wasPressed();

    const unsigned long REMINDER_MS = 5000UL;
    if (millis() - g_errorMsgLastMs >= REMINDER_MS) {
        Serial.println(F("ERROR: home sensor never triggered. Check wiring and reset."));
        g_errorMsgLastMs = millis();
    }
}


// ─────────────────────────────────────────────────────────────────────────────
//  State Transition Functions
// ─────────────────────────────────────────────────────────────────────────────

void enterHoming() {
    Serial.println(F("STATE: HOMING"));
    digitalWrite(INDICATOR_LED_PIN, LOW);
    stepper.setTargetPositionInSteps(HOMING_DIRECTION * HOMING_MAX_STEPS);
    g_state = STATE_HOMING;
}

void enterRunning() {
    Serial.println(F("STATE: RUNNING"));
    digitalWrite(INDICATOR_LED_PIN, HIGH);
    g_state = STATE_RUNNING;
}

void enterError() {
    Serial.println(F("STATE: ERROR - home sensor never triggered"));
    stepper.setTargetPositionInSteps(stepper.getCurrentPositionInSteps());
    g_errorMsgLastMs = millis();
    g_state = STATE_ERROR;
}
