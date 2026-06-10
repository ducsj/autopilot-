#pragma once

// ============================================================================
// TYPES.H - Data structures for ESP32-C3 SCARA Robot
// ============================================================================

#include <Arduino.h>

// ============================================================================
// MOTOR ANGLE STRUCTURE
// ============================================================================
// Stores motor angles in degrees
// Left motor angle: 0° = pointing up (+Y direction)
// Right motor angle: 0° = pointing up (+Y direction)

struct Angles
{
    float left;   // Left motor angle in degrees
    float right;  // Right motor angle in degrees
};

// ============================================================================
// CARTESIAN POSITION STRUCTURE
// ============================================================================
// Stores position in millimeters
// X: horizontal position (0 = center between motors)
// Y: vertical position (0 = motor line, positive = above)

struct Position
{
    float x;      // X position in mm
    float y;      // Y position in mm
};

// ============================================================================
// ROBOT STATE ENUMERATION
// ============================================================================

enum RobotState
{
    STATE_IDLE = 0,          // Robot is idle, ready for commands
    STATE_MOVING = 1,        // Robot is moving to target position
    STATE_HOMING = 2,        // Robot is performing homing sequence
    STATE_LIFTING = 3,       // Robot is lifting/lowering pen
    STATE_ERROR = 4,         // Robot has encountered an error
    STATE_PAUSED = 5         // Robot is paused (E-stop triggered)
};

// ============================================================================
// TOOL STATE ENUMERATION
// ============================================================================

enum ToolState
{
    TOOL_RAISED = 0,         // Pen is raised (not drawing)
    TOOL_LOWERED = 1,        // Pen is lowered (drawing)
    TOOL_UNKNOWN = 2          // Tool state unknown
};

// ============================================================================
// MOTOR DIRECTION ENUMERATION
// ============================================================================

enum MotorDirection
{
    DIR_CW = 0,              // Clockwise
    DIR_CCW = 1,            // Counter-clockwise
    DIR_NONE = 2             // No movement
};

// ============================================================================
// G-CODE STATE STRUCTURE
// ============================================================================

struct GCodeState
{
    float feedRate;          // Current feed rate (mm/min)
    float spindleSpeed;      // Current spindle speed (RPM)
    bool absoluteMode;       // true = absolute, false = relative
    Position currentPos;     // Current position
    Angles currentAngles;    // Current motor angles
    ToolState toolState;      // Current tool state
};

// ============================================================================
// ROBOT CONFIGURATION STRUCTURE
// ============================================================================

struct RobotConfig
{
    float shoulder;          // Shoulder distance (mm)
    float upperArm;          // Upper arm length (mm)
    float lowerArm;          // Lower arm length (mm)
    float minX, maxX;       // X limits (mm)
    float minY, maxY;        // Y limits (mm)
    float homeX, homeY;      // Home position (mm)
    float minSpeed;          // Minimum speed (mm/s)
    float maxSpeed;          // Maximum speed (mm/s)
    float defaultSpeed;      // Default speed (mm/s)
};

// ============================================================================
// STATUS RESPONSE STRUCTURE
// ============================================================================

struct StatusResponse
{
    float x;
    float y;
    float leftAngle;
    float rightAngle;
    bool busy;
    bool penUp;
    float speed;
    long leftSteps;
    long rightSteps;
    RobotState state;
};

// ============================================================================
// MOVE COMMAND STRUCTURE
// ============================================================================

struct MoveCommand
{
    Position target;
    float speed;
    bool penDown;
};

// ============================================================================
// CALIBRATION DATA STRUCTURE
// ============================================================================

struct CalibrationData
{
    long leftOffset;         // Left motor step offset
    long rightOffset;       // Right motor step offset
    long homeLeftSteps;      // Steps from home to origin (left)
    long homeRightSteps;     // Steps from home to origin (right)
    float angleOffset;       // Angle offset for both motors
};

// ============================================================================
// WEB UI CONFIGURATION
// ============================================================================

struct UIConfig
{
    char robotName[32];
    char version[16];
    bool showGrid;
    bool darkMode;
    int refreshRate;
};