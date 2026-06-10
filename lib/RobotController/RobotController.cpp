#include "RobotController.h"
#include <math.h>
#include <algorithm>

RobotController::RobotController()
    : _leftMotor(nullptr), _rightMotor(nullptr), _liftMotor(nullptr), _ik(nullptr)
    , _currentPos({0, 0}), _currentAngles({0, 0})
    , _toolState(TOOL_RAISED), _state(STATE_IDLE), _speed(DEFAULT_SPEED)
{
}

void RobotController::begin(StepperMotor& left, StepperMotor& right, StepperMotor& lift, InverseKinematics& ik)
{
    _leftMotor = &left;
    _rightMotor = &right;
    _liftMotor = &lift;
    _ik = &ik;
    
    Serial.println("RobotController: Initialized");
}

void RobotController::update()
{
    if (_leftMotor) _leftMotor->update();
    if (_rightMotor) _rightMotor->update();
    if (_liftMotor) _liftMotor->update();
    
    updatePositionFromMotors();
    
    // Check if movement complete
    if (_state == STATE_MOVING) {
        if (_leftMotor->isAtTarget() && _rightMotor->isAtTarget()) {
            _state = STATE_IDLE;
            Serial.println("Movement complete");
        }
    }
    
    // Process G-code buffer
    if (_gcodeBuffer.length() > 0 && _state == STATE_IDLE) {
        int newlineIndex = _gcodeBuffer.indexOf('\n');
        if (newlineIndex == -1) newlineIndex = _gcodeBuffer.length();
        
        String line = _gcodeBuffer.substring(0, newlineIndex);
        _gcodeBuffer = _gcodeBuffer.substring(newlineIndex + 1);
        
        executeGCodeLine(line);
    }
}

void RobotController::updatePositionFromMotors()
{
    if (!_leftMotor || !_rightMotor || !_ik) return;
    
    long leftSteps = _leftMotor->getPosition();
    long rightSteps = _rightMotor->getPosition();
    
    _currentAngles.left = _ik->stepsToAngle(leftSteps, true);
    _currentAngles.right = _ik->stepsToAngle(rightSteps, false);
    
    _currentPos = _ik->calculatePosition(_currentAngles.left, _currentAngles.right);
}

void RobotController::moveTo(float x, float y)
{
    Angles angles;
    
    if (!_ik->calculateAngles(x, y, angles)) {
        Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
        return;
    }
    
    long leftTarget = _ik->angleToSteps(angles.left, true);
    long rightTarget = _ik->angleToSteps(angles.right, false);
    
    Serial.printf("Moving to (%.1f, %.1f) -> Left: %ld, Right: %ld\n", x, y, leftTarget, rightTarget);
    
    if (_leftMotor) _leftMotor->setTarget(leftTarget);
    if (_rightMotor) _rightMotor->setTarget(rightTarget);
    
    _state = STATE_MOVING;
    
    // Wait for completion (blocking)
    while (!_leftMotor->isAtTarget() || !_rightMotor->isAtTarget()) {
        update();
        delay(1);
    }
    
    _state = STATE_IDLE;
}

void RobotController::moveToAsync(float x, float y)
{
    Angles angles;
    
    if (!_ik->calculateAngles(x, y, angles)) {
        Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
        return;
    }
    
    long leftTarget = _ik->angleToSteps(angles.left, true);
    long rightTarget = _ik->angleToSteps(angles.right, false);
    
    if (_leftMotor) _leftMotor->setTarget(leftTarget);
    if (_rightMotor) _rightMotor->setTarget(rightTarget);
    
    _state = STATE_MOVING;
}

void RobotController::home()
{
    Serial.println("Homing...");
    _state = STATE_HOMING;
    
    moveTo(HOMING_POSITION.x, HOMING_POSITION.y);
    
    _state = STATE_IDLE;
    Serial.println("Homing complete");
}

void RobotController::assembly()
{
    Serial.println("Moving to assembly position...");
    
    // Move to a position easy for assembly (arms horizontal)
    moveTo(0, 80);
    
    Serial.println("Assembly position reached");
}

void RobotController::penUp()
{
    Serial.println("Pen up");
    _state = STATE_LIFTING;
    
    if (_liftMotor) _liftMotor->setTarget(LIFT_STEPS_UP);
    _toolState = TOOL_RAISED;
    
    while (!_liftMotor->isAtTarget()) {
        _liftMotor->update();
        delay(1);
    }
    
    delay(LIFT_WAIT_MS);
    _state = STATE_IDLE;
}

void RobotController::penDown()
{
    Serial.println("Pen down");
    _state = STATE_LIFTING;
    
    if (_liftMotor) _liftMotor->setTarget(LIFT_STEPS_DOWN);
    _toolState = TOOL_LOWERED;
    
    while (!_liftMotor->isAtTarget()) {
        _liftMotor->update();
        delay(1);
    }
    
    delay(LIFT_WAIT_MS);
    _state = STATE_IDLE;
}

void RobotController::setSpeed(float speed)
{
    _speed = constrain(speed, MIN_SPEED, MAX_SPEED);
    
    // Convert mm/s to steps/s (rough approximation)
    // Actual conversion depends on position
    uint32_t motorSpeed = (uint32_t)(_speed * 25);
    motorSpeed = constrain(motorSpeed, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
    
    if (_leftMotor) _leftMotor->setSpeed(motorSpeed);
    if (_rightMotor) _rightMotor->setSpeed(motorSpeed);
    
    Serial.printf("Speed set to %.1f mm/s (motor: %d steps/s)\n", _speed, motorSpeed);
}

float RobotController::getSpeed()
{
    return _speed;
}

Position RobotController::getPosition()
{
    return _currentPos;
}

Angles RobotController::getAngles()
{
    return _currentAngles;
}

RobotState RobotController::getState()
{
    return _state;
}

bool RobotController::isBusy()
{
    return _state != STATE_IDLE;
}

bool RobotController::isPenUp()
{
    return _toolState == TOOL_RAISED;
}

void RobotController::emergencyStop()
{
    Serial.println("EMERGENCY STOP!");
    
    if (_leftMotor) _leftMotor->emergencyStop();
    if (_rightMotor) _rightMotor->emergencyStop();
    if (_liftMotor) _liftMotor->emergencyStop();
    
    _state = STATE_PAUSED;
    _gcodeBuffer = "";
}

void RobotController::setCalibration(long left, long right)
{
    if (_ik) {
        _ik->setCalibration(left, right);
        Serial.printf("Calibration set: Left=%ld, Right=%ld\n", left, right);
    }
}

void RobotController::getCalibration(long &left, long &right)
{
    if (_ik) {
        _ik->getCalibration(left, right);
    }
}

void RobotController::processGCode(String gcode)
{
    _gcodeBuffer += gcode + "\n";
}

String RobotController::getGCodeBuffer()
{
    return _gcodeBuffer;
}

void RobotController::clearGCodeBuffer()
{
    _gcodeBuffer = "";
}

void RobotController::executeGCodeLine(String line)
{
    line.trim();
    if (line.length() == 0 || line.startsWith(";")) return;
    
    // Parse command
    char cmd = line.charAt(0);
    
    // Parse parameters
    std::map<char, float> params;
    int spaceIndex = line.indexOf(' ');
    String paramStr = spaceIndex > 0 ? line.substring(spaceIndex + 1) : "";
    
    paramStr.replace(" ", "");
    while (paramStr.length() > 0) {
        char p = paramStr.charAt(0);
        float val = paramStr.substring(1).toFloat();
        params[p] = val;
        
        int nextSpace = paramStr.indexOf(' ', 1);
        if (nextSpace == -1) break;
        paramStr = paramStr.substring(nextSpace + 1);
    }
    
    switch (cmd) {
        case 'G':
        {
            int g = params.count('0') ? params['0'] : params.count(' ');
            if (params.count('G')) g = params['G'];
            
            switch ((int)g) {
                case 0: // G0 - Rapid move
                case 1: // G1 - Linear move
                {
                    float x = params.count('X') ? params['X'] : _currentPos.x;
                    float y = params.count('Y') ? params['Y'] : _currentPos.y;
                    float f = params.count('F') ? params['F'] : _speed;
                    
                    if (params.count('F')) setSpeed(f);
                    
                    Serial.printf("G1: X=%.1f Y=%.1f F=%.1f\n", x, y, f);
                    moveTo(x, y);
                    break;
                }
                case 2: // G2 - Clockwise arc
                case 3: // G3 - Counter-clockwise arc
                {
                    // Simplified: convert arc to line
                    float x = params.count('X') ? params['X'] : _currentPos.x;
                    float y = params.count('Y') ? params['Y'] : _currentPos.y;
                    Serial.printf("G%c: Arc (simplified) to X=%.1f Y=%.1f\n", g, x, y);
                    moveTo(x, y);
                    break;
                }
                case 28: // G28 - Home
                    Serial.println("G28: Homing");
                    home();
                    break;
                case 90: // G90 - Absolute mode
                    Serial.println("G90: Absolute mode");
                    break;
                case 91: // G91 - Relative mode
                    Serial.println("G91: Relative mode");
                    break;
            }
            break;
        }
        case 'M':
        {
            int m = params.count('0') ? params['0'] : 0;
            if (params.count('M')) m = params['M'];
            
            switch (m) {
                case 3: // M3 - Spindle on (Pen down)
                case 03:
                    Serial.println("M3: Pen down");
                    penDown();
                    break;
                case 5: // M5 - Spindle off (Pen up)
                case 05:
                    Serial.println("M5: Pen up");
                    penUp();
                    break;
                case 999: // M999 - Restart
                    Serial.println("M999: Restart");
                    delay(100);
                    ESP.restart();
                    break;
            }
            break;
        }
        default:
            Serial.printf("Unknown: %s\n", line.c_str());
    }
}