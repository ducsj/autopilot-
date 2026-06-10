#pragma once

#include <Arduino.h>

class InverseKinematics
{
public:
    // Constructor: D=shoulder distance, L1=upper arm, L2=lower arm
    InverseKinematics(float D, float L1, float L2);
    
    // Calculate motor angles from Cartesian position
    bool calculateAngles(float x, float y, float &leftAngle, float &rightAngle);
    
    // Calculate position from motor angles
    void calculatePosition(float leftAngle, float rightAngle, float &x, float &y);
    
    // Convert angle to steps
    long angleToSteps(float angle, bool isLeft);
    
    // Convert steps to angle
    float stepsToAngle(long steps, bool isLeft);
    
    // Check if position is reachable
    bool isReachable(float x, float y);
    
    // Get geometry
    float getD() { return _D; }
    float getL1() { return _L1; }
    float getL2() { return _L2; }
    float getMaxReach() { return _L1 + _L2; }
    float getMinReach() { return abs(_L1 - _L2); }
    
    // Calibration
    void setCalibration(long left, long right);
    void getCalibration(long &left, long &right);
    
private:
    float _D;   // Shoulder distance (mm)
    float _L1;  // Upper arm length (mm)
    float _L2;  // Lower arm length (mm)
    
    float _stepsPerDeg;
    long _calLeft;
    long _calRight;
};