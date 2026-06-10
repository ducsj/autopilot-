#include "InverseKinematics.h"
#include <math.h>

InverseKinematics::InverseKinematics(float D, float L1, float L2)
    : _D(D), _L1(L1), _L2(L2)
    , _stepsPerDeg(STEPS_PER_DEGREE)
    , _calLeft(0), _calRight(0)
{
    Serial.printf("IK: D=%.1f L1=%.1f L2=%.1f\n", D, L1, L2);
}

bool InverseKinematics::calculateAngles(float x, float y, float &leftAngle, float &rightAngle)
{
    // 5-bar parallel SCARA inverse kinematics
    // Motor A at (-D/2, 0), Motor B at (+D/2, 0)
    
    if (!isReachable(x, y)) return false;
    
    float halfD = _D / 2.0;
    
    // Distance from each motor to pen
    float dA = sqrt(pow(x + halfD, 2) + pow(y, 2));
    float dB = sqrt(pow(x - halfD, 2) + pow(y, 2));
    
    // Law of cosines for Motor A
    float cosA = (pow(_L1, 2) + pow(dA, 2) - pow(_L2, 2)) / (2.0f * _L1 * dA);
    cosA = constrain(cosA, -1.0f, 1.0f);
    float alphaA = acos(cosA);
    
    // Angle from Motor A to pen
    float phiA = atan2(y, x + halfD);
    
    // Motor A angle
    leftAngle = degrees(phiA - alphaA);
    
    // Law of cosines for Motor B
    float cosB = (pow(_L1, 2) + pow(dB, 2) - pow(_L2, 2)) / (2.0f * _L1 * dB);
    cosB = constrain(cosB, -1.0f, 1.0f);
    float alphaB = acos(cosB);
    
    // Angle from Motor B to pen
    float phiB = atan2(y, x - halfD);
    
    // Motor B angle
    rightAngle = degrees(phiB + alphaB);
    
    return true;
}

void InverseKinematics::calculatePosition(float leftAngle, float rightAngle, float &x, float &y)
{
    float halfD = _D / 2.0;
    
    float angleA = radians(leftAngle);
    float angleB = radians(rightAngle);
    
    // Elbow positions
    float elbowAX = -halfD + _L1 * cos(angleA);
    float elbowAY = _L1 * sin(angleA);
    
    float elbowBX = halfD + _L1 * cos(angleB);
    float elbowBY = _L1 * sin(angleB);
    
    // Midpoint between elbows
    float midX = (elbowAX + elbowBX) / 2.0;
    float midY = (elbowAY + elbowBY) / 2.0;
    
    // Vector elbowA to elbowB
    float vecX = elbowBX - elbowAX;
    float vecY = elbowBY - elbowAY;
    float vecLen = sqrt(vecX * vecX + vecY * vecY);
    
    // Perpendicular unit vector
    float perpX = -vecY / vecLen;
    float perpY = vecX / vecLen;
    
    // Pen position
    x = midX + _L2 * perpX;
    y = midY + _L2 * perpY;
}

long InverseKinematics::angleToSteps(float angle, bool isLeft)
{
    if (isLeft) {
        return (long)(angle * _stepsPerDeg) + _calLeft;
    } else {
        return (long)(angle * _stepsPerDeg) + _calRight;
    }
}

float InverseKinematics::stepsToAngle(long steps, bool isLeft)
{
    if (isLeft) {
        return ((float)(steps - _calLeft)) / _stepsPerDeg;
    } else {
        return ((float)(steps - _calRight)) / _stepsPerDeg;
    }
}

bool InverseKinematics::isReachable(float x, float y)
{
    float halfD = _D / 2.0;
    
    // Pen must be above motor line
    if (y < 0) return false;
    
    float dA = sqrt(pow(x + halfD, 2) + pow(y, 2));
    float dB = sqrt(pow(x - halfD, 2) + pow(y, 2));
    
    float maxReach = _L1 + _L2;
    float minReach = abs(_L1 - _L2);
    
    if (dA > maxReach || dA < minReach) return false;
    if (dB > maxReach || dB < minReach) return false;
    
    return true;
}

void InverseKinematics::setCalibration(long left, long right)
{
    _calLeft = left;
    _calRight = right;
}

void InverseKinematics::getCalibration(long &left, long &right)
{
    left = _calLeft;
    right = _calRight;
}