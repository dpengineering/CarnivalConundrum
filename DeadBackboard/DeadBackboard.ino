
//      ******************************************************************
//      *                                                                *
//      *                      DeadBackboard.ino                         *
//      *                                                                *
//      *      DPEA Carnival Conundrum — Dead Backboard Controller        *
//      *                                                                *
//      *   Controls an air piston that moves a basketball backboard.   *
//      *   Solenoid is OFF by default. Button 1 energizes it (piston   *
//      *   extends, backboard moves out). Button 2 de-energizes it     *
//      *   (piston retracts, backboard moves back).                    *
//      *                                                                *
//      *   A pot-scaled timeout automatically de-energizes the         *
//      *   solenoid to prevent overheating. The pot is re-read every   *
//      *   loop, so adjusting the knob while the solenoid is on        *
//      *   extends or shortens the remaining allowed time live.        *
//      *                                                                *
//      *   Hardware: AMIBJr.2 (Arduino Nano Every)                     *
//      *     DRIVER_1_PIN (D11) — solenoid  (HIGH = energized)         *
//      *     D6  — Button 1: energize solenoid / extend piston         *
//      *     D12 — Button 2: de-energize solenoid / retract piston     *
//      *     A0  — Timeout scale potentiometer                         *
//      *       0%  pot →  5 min  (50%  of nominal)                     *
//      *      50%  pot → 10 min  (100% — nominal)                      *
//      *     100%  pot → 15 min  (150% of nominal)                     *
//      *     D9  — Indicator LED (on while solenoid is energized)      *
//      *                                                                *
//      ******************************************************************

#include <Arduino.h>
#include "AMIBJr.h"


// ---------------------------------------------------------------------------
// Pin assignments
// ---------------------------------------------------------------------------
const int BUTTON_1_PIN      = 6;    // D6  — energize solenoid
const int BUTTON_2_PIN      = 12;   // D12 — de-energize solenoid
const int INDICATOR_LED_PIN = 9;    // D9  — on while solenoid is energized
const int POT_PIN           = A0;   // Timeout scale potentiometer


// ---------------------------------------------------------------------------
// Timing
//
// NOMINAL_ON_TIME_MS — maximum energized time at 50% pot (nominal).
// The pot scales this 0.5× – 1.5×:
//   0%  pot →  5 min   (50%  of nominal)
//   50% pot → 10 min   (100% — nominal)
//   100% pot → 15 min  (150% of nominal)
// ---------------------------------------------------------------------------
const unsigned long NOMINAL_ON_TIME_MS = 10UL * 60UL * 1000UL;   // 10 minutes


// ---------------------------------------------------------------------------
// readTimeoutScale() — maps pot position to a timing multiplier
// ---------------------------------------------------------------------------
float readTimeoutScale()
{
    return 0.5f + (analogRead(POT_PIN) / 1023.0f);
}


// ---------------------------------------------------------------------------
// getMaxOnTimeMs() — current maximum on-time, re-read from pot each call
// ---------------------------------------------------------------------------
unsigned long getMaxOnTimeMs()
{
    return (unsigned long)((float)NOMINAL_ON_TIME_MS * readTimeoutScale());
}


// ---------------------------------------------------------------------------
// DebouncedButton
// wasPressed() returns true exactly once per physical press.
// Must be called every loop iteration for correct edge detection.
// ---------------------------------------------------------------------------
struct DebouncedButton
{
    int           pin;
    bool          lastStable;
    bool          lastRaw;
    unsigned long changeMs;

    static const unsigned long DEBOUNCE_MS = 25;

    void begin(int p)
    {
        pin        = p;
        lastStable = HIGH;
        lastRaw    = HIGH;
        changeMs   = 0;
        pinMode(pin, INPUT_PULLUP);
    }

    bool wasPressed()
    {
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


// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------
enum BackboardState
{
    STATE_OFF,   // solenoid de-energized — default, backboard at rest
    STATE_ON,    // solenoid energized — backboard extended
};

static BackboardState g_state     = STATE_OFF;
static unsigned long  g_onStartMs = 0;


// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
DebouncedButton btn1;   // D6  — energize
DebouncedButton btn2;   // D12 — de-energize


// ---------------------------------------------------------------------------
// Solenoid helpers
// ---------------------------------------------------------------------------
void solenoidOn()
{
    digitalWrite(DRIVER_1_PIN,      HIGH);
    digitalWrite(INDICATOR_LED_PIN, HIGH);
}

void solenoidOff()
{
    digitalWrite(DRIVER_1_PIN,      LOW);
    digitalWrite(INDICATOR_LED_PIN, LOW);
}


// ---------------------------------------------------------------------------
// State transitions
// ---------------------------------------------------------------------------
void enterOn()
{
    solenoidOn();
    g_onStartMs = millis();
    g_state     = STATE_ON;
    Serial.print(F("ON  — max time: "));
    Serial.print(getMaxOnTimeMs() / 60000UL);
    Serial.println(F(" min"));
}

void enterOff(const __FlashStringHelper* reason)
{
    solenoidOff();
    g_state = STATE_OFF;
    Serial.print(F("OFF — "));
    Serial.println(reason);
}


// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(9600);
    delay(100);
    Serial.println(F("DeadBackboard starting..."));

    setupAMIBJr(8);   // initialises DRIVER_1_PIN as OUTPUT LOW

    btn1.begin(BUTTON_1_PIN);
    btn2.begin(BUTTON_2_PIN);

    pinMode(INDICATOR_LED_PIN, OUTPUT);
    solenoidOff();
}


// ---------------------------------------------------------------------------
// loop
// ---------------------------------------------------------------------------
void loop()
{
    switch (g_state)
    {
        // -------------------------------------------------------------------
        // STATE_OFF — solenoid off, waiting for Button 1
        // -------------------------------------------------------------------
        case STATE_OFF:
        {
            if (btn1.wasPressed())
                enterOn();

            btn2.wasPressed();   // consume so presses don't queue
            break;
        }

        // -------------------------------------------------------------------
        // STATE_ON — solenoid energized.
        // Button 2 or timeout de-energizes it.
        // Pot is re-read each iteration so the user can adjust the
        // remaining allowed time live by turning the knob.
        // -------------------------------------------------------------------
        case STATE_ON:
        {
            unsigned long elapsed = millis() - g_onStartMs;
            if (elapsed >= getMaxOnTimeMs())
            {
                enterOff(F("timeout — solenoid auto de-energized to prevent overheating"));
                break;
            }

            if (btn2.wasPressed())
            {
                enterOff(F("Button 2 pressed"));
                break;
            }

            btn1.wasPressed();   // consume while already on
            break;
        }
    }
}
