#pragma once

// ============================================================================
// ESP32-C3 SCARA ROBOT CONTROLLER v1.0
// ============================================================================
// Complete configuration file
// Hardware: ESP32-C3 SuperMini + 3x 28BYJ-48 + 3x ULN2003A
// No extra hardware required (no limit switches, no sensors)
// ============================================================================

#include <Arduino.h>
#include <types.h>

// ============================================================================
// ROBOT GEOMETRY - 5-bar Parallel SCARA
// ============================================================================
// 
// Mechanical Layout:
//
//         (Pen Point P)
//               ●
//              / \
//             /   \
//        L2 /       \ L2  (100mm)
//           /         \
//      [Elbow A]   [Elbow B]
//           \         /
//            \       /
//           L1 \     / L1  (70mm)
//              |     |
//     [Motor A]       [Motor B]
//              ======
//           shoulder = 50mm
//
// D = 50mm (shoulder distance between motors)
// L1 = 70mm (upper arm: motor to elbow)
// L2 = 100mm (lower arm: elbow to pen)

// Shoulder distance (D) - distance between motor shafts
const float D = 50.0;   // mm

// Upper arm length (L1) - from motor output to elbow joint
const float L1 = 70.0;   // mm

// Lower arm length (L2) - from elbow joint to pen tip
const float L2 = 100.0;  // mm

// ============================================================================
// STEPPE R MOTOR CONFIGURATION - 28BYJ-48 with ULN2003
// ============================================================================
// 28BYJ-48 specifications:
// - 4-phase stepper motor
// - 4096 steps per revolution (full-step mode)
// - 64:1 internal gear reduction
// - Rated voltage: 5V
// - Coil resistance: ~50Ω per phase

// Steps per revolution (full step mode)
const float STEPS_PER_REV = 4096.0;

// Gear reduction factor
const float GEAR_REDUCTION = 1.0;

// Steps per degree of motor shaft rotation
// For 28BYJ-48: 4096 steps / 360° ≈ 11.38 steps/degree
const float STEPS_PER_DEGREE = (STEPS_PER_REV * GEAR_REDUCTION) / 360.0;

// 28BYJ-48 half-step sequence for ULN2003
// IN4 | IN3 | IN2 | IN1
const uint8_t STEP_SEQ[8] = {
    0b0001,  // Step 0: 1000
    0b0011,  // Step 1: 1100
    0b0010,  // Step 2: 0100
    0b0110,  // Step 3: 0110
    0b0100,  // Step 4: 0010
    0b1100,  // Step 5: 0011
    0b1000,  // Step 6: 0001
    0b1001   // Step 7: 1001
};

// ============================================================================
// WORKING ENVELOPE
// ============================================================================
// Based on arm lengths:
// - Maximum reach: L1 + L2 = 170mm
// - Minimum reach: |L1 - L2| = 30mm
// - Pen works in +Y direction (above motors)

const float MIN_Y = 30.0;     // Minimum Y (pen closest to motors)
const float MAX_Y = 165.0;    // Maximum Y (pen farthest from motors)
const float MIN_X = -80.0;    // Minimum X (left limit)
const float MAX_X = 80.0;      // Maximum X (right limit)

// Home position (center of workspace)
const Position HOMING_POSITION = {x: 0.0, y: 100.0};

// ============================================================================
// SPEED SETTINGS
// ============================================================================

const float MIN_SPEED = 5.0;       // Minimum speed mm/s
const float MAX_SPEED = 50.0;       // Maximum speed mm/s
const float DEFAULT_SPEED = 20.0;   // Default speed mm/s

const float POSITION_TOLERANCE = 0.5;  // mm

// ============================================================================
// PIN CONFIGURATION - ESP32-C3 SuperMini
// ============================================================================
// Using only GPIO pins available on ESP32-C3 SuperMini
// No extra hardware required (no limit switches, no sensors)

// LEFT MOTOR (Motor A) - GPIO 0, 1, 2, 3
static const int LEFT_IN1 = GPIO_NUM_0;
static const int LEFT_IN2 = GPIO_NUM_1;
static const int LEFT_IN3 = GPIO_NUM_2;
static const int LEFT_IN4 = GPIO_NUM_3;

// RIGHT MOTOR (Motor B) - GPIO 4, 5, 6, 7
static const int RIGHT_IN1 = GPIO_NUM_4;
static const int RIGHT_IN2 = GPIO_NUM_5;
static const int RIGHT_IN3 = GPIO_NUM_6;
static const int RIGHT_IN4 = GPIO_NUM_7;

// LIFT MOTOR (Pen lift) - GPIO 8, 9, 10, 18
static const int LIFT_IN1 = GPIO_NUM_8;
static const int LIFT_IN2 = GPIO_NUM_9;
static const int LIFT_IN3 = GPIO_NUM_10;
static const int LIFT_IN4 = GPIO_NUM_18;

// LED (built-in on ESP32-C3 SuperMini)
static const int LED_PIN = GPIO_NUM_3;

// ============================================================================
// CALIBRATION OFFSETS
// ============================================================================
// Adjust these values to calibrate the robot after assembly
// These are added to the calculated motor steps

const long CAL_LEFT_OFFSET = 0;      // Steps offset for left motor
const long CAL_RIGHT_OFFSET = 0;     // Steps offset for right motor

// Home position steps from mechanical zero
const long HOME_LEFT_STEPS = 0;
const long HOME_RIGHT_STEPS = 0;

// ============================================================================
// LIFT MOTOR (PEN) SETTINGS
// ============================================================================

const int LIFT_STEPS_UP = 500;     // Steps to lift pen (drawing done)
const int LIFT_STEPS_DOWN = 0;     // Steps when pen is down (drawing)
const int LIFT_SPEED = 300;        // Steps per second for lift motor
const int LIFT_WAIT_MS = 200;      // Wait time after lift operation (ms)

// ============================================================================
// WiFi SETTINGS
// ============================================================================

const char* WIFI_AP_NAME = "SCARA-Robot";    // AP name if no WiFi saved
const char* WIFI_AP_PASSWORD = "";          // No password for AP
const char* LOCAL_DOMAIN = "scara.local";    // mDNS hostname

// ============================================================================
// SERVER SETTINGS
// ============================================================================

const int WEB_SERVER_PORT = 80;
const int SERIAL_BAUD = 115200;

// ============================================================================
// STATUS LED PATTERNS
// ============================================================================

const int LED_BLINK_FAST = 100;    // ms - Searching WiFi
const int LED_BLINK_SLOW = 500;    // ms - Connected
const int LED_BLINK_NONE = 0;      // No blink - Error

// ============================================================================
// MOTOR SPEED SETTINGS
// ============================================================================

const int MOTOR_MIN_SPEED = 100;    // Steps per second minimum
const int MOTOR_MAX_SPEED = 1000;  // Steps per second maximum
const int MOTOR_DEFAULT_SPEED = 500; // Steps per second default

// ============================================================================
// DEBUG SETTINGS
// ============================================================================

const bool DEBUG_MODE = false;
const bool SERIAL_DEBUG = true;

// ============================================================================
// FIRMWARE INFO
// ============================================================================

const char* FIRMWARE_VERSION = "1.0.0";
const char* FIRMWARE_DATE = __DATE__;
const char* FIRMWARE_TIME = __TIME__;