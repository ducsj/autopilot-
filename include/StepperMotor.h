#pragma once

// ============================================================================
// STEPPERMOTOR.H - Stepper motor controller for 28BYJ-48
// ============================================================================
// 
// 28BYJ-48 Stepper Motor Specifications:
// - 4-phase stepper motor
// - 4096 steps per revolution (full-step mode)
// - 64:1 gear reduction (internal)
// - Rated voltage: 5V
// - Coil resistance: ~50Ω per phase
//
// ULN2003 Driver Board:
// - 7 darlington transistor arrays
// - Supports up to 500mA output current
// - Built-in flyback diodes
// ============================================================================

#include <Arduino.h>
#include <config.h>

// ============================================================================
// STEPPER MOTOR CLASS
// ============================================================================

class StepperMotor
{
public:
    // Constructor
    // in1-in4: GPIO pins connected to ULN2003 IN1-IN4
    StepperMotor(int in1, int in2, int in3, int in4);
    
    // Initialize motor pins
    void begin();
    
    // Set target position in steps
    void setTarget(long target);
    
    // Get target position
    long getTarget();
    
    // Get current position
    long getPosition();
    
    // Set position (for calibration)
    void setPosition(long pos);
    
    // Set speed in steps per second
    void setSpeed(uint32_t speed);
    
    // Get current speed
    uint32_t getSpeed();
    
    // Enable motor (allows stepping)
    void enable();
    
    // Disable motor (releases coils, saves power)
    void disable();
    
    // Check if motor is enabled
    bool isEnabled();
    
    // Update motor (call frequently in loop)
    // Returns true if motor stepped this call
    bool update();
    
    // Check if motor reached target
    bool isAtTarget();
    
    // Stop motor immediately
    void stop();
    
    // Emergency stop (releases motor immediately)
    void emergencyStop();
    
    // Get current direction
    MotorDirection getDirection();
    
    // Move relative steps (positive = CW, negative = CCW)
    void moveRelative(long steps);
    
    // Move to absolute position
    void moveTo(long position);
    
    // Get remaining steps to target
    long remainingSteps();
    
    // Reset motor to zero position
    void reset();
    
    // Set microstep mode (1, 2, 4, 8, 16)
    void setMicrostep(uint8_t mode);
    
    // Get microstep mode
    uint8_t getMicrostep();

private:
    // GPIO pins
    int _in1, _in2, _in3, _in4;
    
    // Motor state
    volatile long _target;
    volatile long _position;
    volatile uint32_t _speed;
    volatile uint8_t _seqIndex;
    volatile bool _enabled;
    volatile MotorDirection _direction;
    
    // Timing
    uint32_t _lastStep;
    uint32_t _stepInterval;
    uint8_t _microstep;
    
    // Write step sequence to motor
    void writeStep(uint8_t index);
    
    // Step clockwise
    void stepCW();
    
    // Step counter-clockwise
    void stepCCW();
    
    // Calculate step interval from speed
    void updateInterval();
};

// ============================================================================
// GLOBAL MOTOR INSTANCES
// ============================================================================

extern StepperMotor leftMotor;
extern StepperMotor rightMotor;
extern StepperMotor liftMotor;