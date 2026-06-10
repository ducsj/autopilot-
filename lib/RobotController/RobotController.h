#pragma once

#include <Arduino.h>
#include "config.h"
#include "types.h"
#include "StepperMotor.h"
#include "InverseKinematics.h"

class RobotController
{
public:
    RobotController();
    
    // Initialize with motor and IK references
    void begin(StepperMotor& left, StepperMotor& right, StepperMotor& lift, InverseKinematics& ik);
    
    // Update loop (call frequently)
    void update();
    
    // Movement
    void moveTo(float x, float y);
    void moveToAsync(float x, float y);
    void home();
    void assembly();
    
    // Pen control
    void penUp();
    void penDown();
    
    // Speed
    void setSpeed(float speed);
    float getSpeed();
    
    // Status
    Position getPosition();
    Angles getAngles();
    RobotState getState();
    bool isBusy();
    bool isPenUp();
    
    // Emergency stop
    void emergencyStop();
    
    // Calibration
    void setCalibration(long left, long right);
    void getCalibration(long &left, long &right);
    
    // G-code processing
    void processGCode(String gcode);
    String getGCodeBuffer();
    void clearGCodeBuffer();
    
private:
    StepperMotor* _leftMotor;
    StepperMotor* _rightMotor;
    StepperMotor* _liftMotor;
    InverseKinematics* _ik;
    
    Position _currentPos;
    Angles _currentAngles;
    ToolState _toolState;
    RobotState _state;
    float _speed;
    
    String _gcodeBuffer;
    
    void updatePositionFromMotors();
    void executeGCodeLine(String line);
};