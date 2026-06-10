// ============================================================================
// TYPES.H - Data structures for ESP32-C3 SCARA Robot
// ============================================================================

#ifndef TYPES_H
#define TYPES_H

// Motor angle structure (in degrees)
struct Angles {
    float left;   // Left motor angle in degrees
    float right;  // Right motor angle in degrees
};

// Cartesian position structure (in mm)
struct Position {
    float x;
    float y;
};

// Robot state enumeration
enum RobotState {
    STATE_IDLE,
    STATE_MOVING,
    STATE_HOMING,
    STATE_LIFTING,
    STATE_ERROR
};

// Tool state
enum ToolState {
    TOOL_RAISED,
    TOOL_LOWERED
};

#endif // TYPES_H