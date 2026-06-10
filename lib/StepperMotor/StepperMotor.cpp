#include "StepperMotor.h"

// ============================================================================
// STEPPERMOTOR.CPP - Stepper motor controller implementation
// ============================================================================

// 28BYJ-48 half-step sequence for ULN2003
// Half-step mode gives smoother motion and more torque
const uint8_t HALF_STEP_SEQ[8] = {
    0b0001,  // 0: 1000 (IN4 only off)
    0b0011,  // 1: 1100
    0b0010,  // 2: 0100 (IN1 only off)
    0b0110,  // 3: 0110
    0b0100,  // 4: 0010 (IN2 only off)
    0b1100,  // 5: 0110
    0b1000,  // 6: 0001 (IN3 only off)
    0b1001   // 7: 1001
};

// ============================================================================
// CONSTRUCTOR
// ============================================================================

StepperMotor::StepperMotor(int in1, int in2, int in3, int in4)
    : _in1(in1), _in2(in2), _in3(in3), _in4(in4)
    , _target(0), _position(0), _speed(500)
    , _seqIndex(0), _enabled(false), _direction(DIR_NONE)
    , _lastStep(0), _stepInterval(2000), _microstep(1)
{
    updateInterval();
}

// ============================================================================
// INITIALIZATION
// ============================================================================

void StepperMotor::begin()
{
    // Set all pins as outputs
    pinMode(_in1, OUTPUT);
    pinMode(_in2, OUTPUT);
    pinMode(_in3, OUTPUT);
    pinMode(_in4, OUTPUT);
    
    // Initialize all pins LOW (motor disabled)
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
    digitalWrite(_in3, LOW);
    digitalWrite(_in4, LOW);
    
    // Set initial step interval
    updateInterval();
}

// ============================================================================
// STEP SEQUENCE CONTROL
// ============================================================================

void StepperMotor::writeStep(uint8_t index)
{
    // Get pattern from sequence (mask to 3 bits for 8 steps)
    uint8_t pattern = HALF_STEP_SEQ[index & 0x07];
    
    // Write to GPIO pins
    // IN1 -> bit 0, IN2 -> bit 1, IN3 -> bit 2, IN4 -> bit 3
    digitalWrite(_in1, (pattern & 0b0001) ? HIGH : LOW);
    digitalWrite(_in2, (pattern & 0b0010) ? HIGH : LOW);
    digitalWrite(_in3, (pattern & 0b0100) ? HIGH : LOW);
    digitalWrite(_in4, (pattern & 0b1000) ? HIGH : LOW);
}

void StepperMotor::stepCW()
{
    // Advance sequence index clockwise
    _seqIndex = (_seqIndex + 1) & 0x07;
    _position++;
    _direction = DIR_CW;
    writeStep(_seqIndex);
}

void StepperMotor::stepCCW()
{
    // Advance sequence index counter-clockwise
    _seqIndex = (_seqIndex - 1) & 0x07;
    if (_seqIndex > 7) _seqIndex = 7;
    _position--;
    _direction = DIR_CCW;
    writeStep(_seqIndex);
}

// ============================================================================
// SPEED CONTROL
// ============================================================================

void StepperMotor::updateInterval()
{
    // Calculate microseconds between steps
    // speed = steps per second, so interval = 1000000 / speed
    _stepInterval = 1000000 / _speed;
}

void StepperMotor::setSpeed(uint32_t speed)
{
    // Constrain speed to valid range
    _speed = constrain(speed, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
    updateInterval();
}

uint32_t StepperMotor::getSpeed()
{
    return _speed;
}

// ============================================================================
// TARGET AND POSITION CONTROL
// ============================================================================

void StepperMotor::setTarget(long target)
{
    _target = target;
}

long StepperMotor::getTarget()
{
    return _target;
}

long StepperMotor::getPosition()
{
    return _position;
}

void StepperMotor::setPosition(long pos)
{
    _position = pos;
    _target = pos;
}

long StepperMotor::remainingSteps()
{
    return _target - _position;
}

// ============================================================================
// MOTOR ENABLE/DISABLE
// ============================================================================

void StepperMotor::enable()
{
    _enabled = true;
}

void StepperMotor::disable()
{
    _enabled = false;
    // Release all coils
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
    digitalWrite(_in3, LOW);
    digitalWrite(_in4, LOW);
}

bool StepperMotor::isEnabled()
{
    return _enabled;
}

// ============================================================================
// UPDATE (main control loop)
// ============================================================================

bool StepperMotor::update()
{
    // Don't step if disabled
    if (!_enabled) return false;
    
    // Don't step if at target
    if (_position == _target) {
        _direction = DIR_NONE;
        return false;
    }
    
    // Check if enough time has passed since last step
    uint32_t now = micros();
    if (now - _lastStep >= _stepInterval) {
        // Step in direction needed to reach target
        if (_position < _target) {
            stepCW();
        } else {
            stepCCW();
        }
        _lastStep = now;
        return true;
    }
    
    return false;
}

// ============================================================================
// STATUS CHECKS
// ============================================================================

bool StepperMotor::isAtTarget()
{
    return _position == _target;
}

MotorDirection StepperMotor::getDirection()
{
    return _direction;
}

// ============================================================================
// STOP AND RESET
// ============================================================================

void StepperMotor::stop()
{
    // Stop at current position
    _target = _position;
    _direction = DIR_NONE;
}

void StepperMotor::emergencyStop()
{
    // Immediately release motor
    disable();
    _target = _position;
    _direction = DIR_NONE;
    _enabled = false;
}

void StepperMotor::reset()
{
    _position = 0;
    _target = 0;
    _direction = DIR_NONE;
    _seqIndex = 0;
}

// ============================================================================
// RELATIVE AND ABSOLUTE MOVEMENT
// ============================================================================

void StepperMotor::moveRelative(long steps)
{
    _target = _position + steps;
}

void StepperMotor::moveTo(long position)
{
    _target = position;
}

// ============================================================================
// MICROSTEP MODE
// ============================================================================

void StepperMotor::setMicrostep(uint8_t mode)
{
    // Clamp microstep to valid values
    _microstep = constrain(mode, (uint8_t)1, (uint8_t)16);
}

uint8_t StepperMotor::getMicrostep()
{
    return _microstep;
}