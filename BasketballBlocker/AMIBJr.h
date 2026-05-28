
//      ******************************************************************
//      *                                                                *
//      *                          AMIBJr.h                              *
//      *                                                                *
//      *        DPEA AMIBJr.2 Board Constant Declarations               *
//      *                                                                *
//      *    Smaller companion to the AMIB. Uses an Arduino Nano         *
//      *    (ATmega328P) instead of a Mega. Suited for projects where   *
//      *    the full AMIB is overkill:                                  *
//      *      - 1 high-current driver (IRF4905, 6A continuous, PWM)    *
//      *      - 1 stepper motor (DRV8825 plugin or DM542T external)    *
//      *      - 1 servo connector (1 standard or 2 micro servos)       *
//      *      - 7 general-purpose 3-pin I/O connectors                 *
//      *      - 1 analog-only 3-pin connector                          *
//      *      - 1 I2C connector                                         *
//      *      - 1 PCB button (analog-only pin — uses analogRead)       *
//      *      - 1 home sensor input                                     *
//      *      - 12–24V input, onboard 5V regulator (~1.5A)             *
//      *                                                                *
//      *      Stan Reifel / DPEA                        5/21/2023       *
//      *      Header by DPEA                                            *
//      *      Copyright (c) Dos Pueblos Engineering Academy             *
//      *                                                                *
//      ******************************************************************

#pragma once

#include <Arduino.h>


// ---------------------------------------------------------------------------
// Arduino Nano complete pin map
//
// Shows every Nano pin and which header claims it. Useful when adding new
// signals or checking for conflicts across AMIBJr.h and any module header
// that builds on it (e.g. StepperSolenoidModule.h).
//
//  Pin  | Constant / role                        | Defined in
//  -----|----------------------------------------|----------------------
//  D0   | Serial RX                              | (reserved)
//  D1   | Serial TX                              | (reserved)
//  D2   | HOME_SENSOR_PIN  (INT0)                | AMIBJr.h
//  D3   | SERVO_PIN / MASTER_ON_OFF_PIN          | AMIBJr.h / StepperSolenoidModule.h
//  D4   | MODE_SELECT_PIN                        | StepperSolenoidModule.h
//  D5   | STEPPER_DIR_SWITCH_PIN                 | StepperSolenoidModule.h
//  D6   | BUTTON_1_PIN                           | StepperSolenoidModule.h
//  D7   | STEPPER_DIRECTION_PIN                  | AMIBJr.h
//  D8   | STEPPER_STEP_PIN                       | AMIBJr.h
//  D9   | INDICATOR_LIGHT_PIN                    | StepperSolenoidModule.h
//  D10  | STEPPER_DRV8825_M0_PIN                 | AMIBJr.h
//  D11  | DRIVER_1_PIN  (PWM, high-current)      | AMIBJr.h
//  D12  | BUTTON_2_PIN                           | StepperSolenoidModule.h
//  D13  | STEPPER_DRV8825_M1_PIN                 | AMIBJr.h
//  A0 / D14 | POT_1_PIN                          | StepperSolenoidModule.h
//  A1 / D15 | STEPPER_DRV8825_M2_PIN             | AMIBJr.h
//  A2 / D16 | STEPPER_ENABLE_PIN  (active LOW)   | AMIBJr.h
//  A3 / D17 | DEBUG_PIN  (I2C connector)         | StepperSolenoidModule.h
//  A4 / D18 | — free —  (I2C SDA)               | —
//  A5 / D19 | — free —  (I2C SCL)               | —
//  A6 / D20 | POT_2_PIN  (analog-only)           | StepperSolenoidModule.h
//  A7 / D21 | PCB_BUTTON_PIN  (analog-only)      | AMIBJr.h
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// High-current driver
// IRF4905 high-side FET, 6A continuous, PWM capable
// HIGH = load on, LOW = load off
// Use digitalWrite() for on/off, analogWrite() for power control (0–255)
// ---------------------------------------------------------------------------
const int DRIVER_1_PIN = 11;            // PWM capable


// ---------------------------------------------------------------------------
// Stepper motor (DRV8825 plugin or DM542T external driver)
// Enable is active LOW: LOW = enabled, HIGH = disabled
// DRV8825 microstepping table (M0/M1/M2):
//   0,0,0 = Full  |  1,0,0 = 1/2  |  0,1,0 = 1/4  |  1,1,0 = 1/8
//   0,0,1 = 1/16  |  1,0,1 = 1/32
// Valid microstepping values for setupAMIBJr(): 1, 2, 4, 8, 16
// ---------------------------------------------------------------------------
const int STEPPER_STEP_PIN      = 8;
const int STEPPER_DIRECTION_PIN = 7;
const int STEPPER_ENABLE_PIN    = 16;   // A2 on Nano, active LOW

const int STEPPER_DRV8825_M0_PIN = 10;
const int STEPPER_DRV8825_M1_PIN = 13;
const int STEPPER_DRV8825_M2_PIN = 15;  // A1 on Nano

const int STEPPER_ENABLE_ENABLED  = LOW;
const int STEPPER_ENABLE_DISABLED = HIGH;


// ---------------------------------------------------------------------------
// Servo
// ---------------------------------------------------------------------------
const int SERVO_PIN = 3;               // PWM capable


// ---------------------------------------------------------------------------
// Home sensor input
// ---------------------------------------------------------------------------
const int HOME_SENSOR_PIN = 2;         // INT0 — supports hardware interrupt


// ---------------------------------------------------------------------------
// PCB button
// IMPORTANT: A7 is an analog-only pin on the Nano — use analogRead(), NOT
// digitalRead(). Returns < 128 when pressed (pulled toward GND).
// ---------------------------------------------------------------------------
const int PCB_BUTTON_PIN = A7;

inline boolean isPCBButtonPushed()
{
    return analogRead(PCB_BUTTON_PIN) < 128;
}


// ---------------------------------------------------------------------------
// setupAMIBJr()
//
// Initializes all pins to safe defaults. Call at the top of setup().
//   microStepping: 1, 2, 4, 8, or 16
// ---------------------------------------------------------------------------
void setupAMIBJr(int microStepping = 8)
{
    // High-current driver — off
    pinMode(DRIVER_1_PIN, OUTPUT);
    digitalWrite(DRIVER_1_PIN, LOW);

    // Servo pin — let the Servo library manage it after attach()
    // (no pinMode needed; left here as a reminder of the assignment)

    // Home sensor
    pinMode(HOME_SENSOR_PIN, INPUT);

    // Stepper — disabled, step and dir low
    pinMode(STEPPER_ENABLE_PIN,    OUTPUT);
    digitalWrite(STEPPER_ENABLE_PIN, STEPPER_ENABLE_DISABLED);
    pinMode(STEPPER_STEP_PIN,      OUTPUT);
    digitalWrite(STEPPER_STEP_PIN, LOW);
    pinMode(STEPPER_DIRECTION_PIN, OUTPUT);
    digitalWrite(STEPPER_DIRECTION_PIN, LOW);

    pinMode(STEPPER_DRV8825_M0_PIN, OUTPUT);
    pinMode(STEPPER_DRV8825_M1_PIN, OUTPUT);
    pinMode(STEPPER_DRV8825_M2_PIN, OUTPUT);

    // Set microstepping pins
    switch (microStepping)
    {
        case 2:
            digitalWrite(STEPPER_DRV8825_M0_PIN, HIGH);
            digitalWrite(STEPPER_DRV8825_M1_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M2_PIN, LOW);
            break;
        case 4:
            digitalWrite(STEPPER_DRV8825_M0_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M1_PIN, HIGH);
            digitalWrite(STEPPER_DRV8825_M2_PIN, LOW);
            break;
        case 8:
            digitalWrite(STEPPER_DRV8825_M0_PIN, HIGH);
            digitalWrite(STEPPER_DRV8825_M1_PIN, HIGH);
            digitalWrite(STEPPER_DRV8825_M2_PIN, LOW);
            break;
        case 16:
            digitalWrite(STEPPER_DRV8825_M0_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M1_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M2_PIN, HIGH);
            break;
        default:
            // Full step
            digitalWrite(STEPPER_DRV8825_M0_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M1_PIN, LOW);
            digitalWrite(STEPPER_DRV8825_M2_PIN, LOW);
            break;
    }
}
