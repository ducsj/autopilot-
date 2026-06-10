// ============================================================================
// ESP32-C3 SCARA ROBOT CONTROLLER v1.0
// ============================================================================
// Complete single-file Arduino sketch
// Hardware: ESP32-C3 SuperMini + 3x 28BYJ-48 + 3x ULN2003A
// No extra hardware required
// ============================================================================
// 
// Robot Geometry:
//           (Pen Point P)
//                 ●
//                / \
//               /   \
//          L2 /       \ L2  (100mm)
//             /         \
//        [Elbow A] [Elbow B]
//             \         /
//              \       /
//             L1 \     / L1  (70mm)
//                |     |
//       [Motor A]       [Motor B]
//                ======
//             shoulder = 50mm
// ============================================================================

#include <Arduino.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <math.h>

// ============================================================================
// CONFIGURATION
// ============================================================================

// Robot Geometry
const float D = 50.0;   // Shoulder distance (mm)
const float L1 = 70.0;  // Upper arm length (mm)
const float L2 = 100.0; // Lower arm length (mm)

// Stepper Motor (28BYJ-48)
const float STEPS_PER_DEGREE = (4096.0 * 64.0) / 360.0;  // ~728 steps/degree

// Working Envelope
const float MIN_Y = 30.0, MAX_Y = 165.0;
const float MIN_X = -80.0, MAX_X = 80.0;
#define HOMING_POSITION {0.0, 100.0}

// Speed Settings
const float MIN_SPEED = 5.0, MAX_SPEED = 50.0, DEFAULT_SPEED = 20.0;

// ESP32-C3 SuperMini Pin Configuration
#define LEFT_IN1  GPIO_NUM_0
#define LEFT_IN2  GPIO_NUM_1
#define LEFT_IN3  GPIO_NUM_2
#define LEFT_IN4  GPIO_NUM_3

#define RIGHT_IN1 GPIO_NUM_4
#define RIGHT_IN2 GPIO_NUM_5
#define RIGHT_IN3 GPIO_NUM_6
#define RIGHT_IN4 GPIO_NUM_7

#define LIFT_IN1  GPIO_NUM_8
#define LIFT_IN2  GPIO_NUM_9
#define LIFT_IN3  GPIO_NUM_10
#define LIFT_IN4  GPIO_NUM_18

#define LED_PIN   GPIO_NUM_3

// Calibration
const long CAL_LEFT_OFFSET = 0;
const long CAL_RIGHT_OFFSET = 0;

// Lift Motor
const int LIFT_STEPS_UP = 500;
const int LIFT_STEPS_DOWN = 0;
const int LIFT_SPEED = 300;
const int LIFT_WAIT_MS = 200;

// WiFi
const char* WIFI_AP_NAME = "SCARA-Robot";
const char* LOCAL_DOMAIN = "scara.local";

// Motor Speed
const int MOTOR_MIN_SPEED = 100;
const int MOTOR_MAX_SPEED = 1000;
const int MOTOR_DEFAULT_SPEED = 500;

// 28BYJ-48 Half-Step Sequence
const uint8_t STEP_SEQ[8] = {
    0b0001,  // 0: 1000
    0b0011,  // 1: 1100
    0b0010,  // 2: 0100
    0b0110,  // 3: 0110
    0b0100,  // 4: 0010
    0b1100,  // 5: 0011
    0b1000,  // 6: 0001
    0b1001   // 7: 1001
};

// ============================================================================
// DATA STRUCTURES
// ============================================================================

struct Position {
    float x;
    float y;
};

struct Angles {
    float left;
    float right;
};

enum RobotState { STATE_IDLE, STATE_MOVING, STATE_HOMING, STATE_LIFTING, STATE_ERROR, STATE_PAUSED };
enum ToolState { TOOL_RAISED, TOOL_LOWERED };
enum MotorDirection { DIR_CW, DIR_CCW, DIR_NONE };

// ============================================================================
// STEPPER MOTOR CLASS
// ============================================================================

class StepperMotor {
public:
    StepperMotor(int in1, int in2, int in3, int in4)
        : _in1(in1), _in2(in2), _in3(in3), _in4(in4)
        , _target(0), _position(0), _speed(500)
        , _seqIndex(0), _enabled(false), _direction(DIR_NONE)
        , _lastStep(0), _stepInterval(2000) {}
    
    void begin() {
        pinMode(_in1, OUTPUT);
        pinMode(_in2, OUTPUT);
        pinMode(_in3, OUTPUT);
        pinMode(_in4, OUTPUT);
        digitalWrite(_in1, LOW);
        digitalWrite(_in2, LOW);
        digitalWrite(_in3, LOW);
        digitalWrite(_in4, LOW);
        _stepInterval = 1000000 / _speed;
    }
    
    void setTarget(long target) { _target = target; }
    long getTarget() { return _target; }
    long getPosition() { return _position; }
    void setPosition(long pos) { _position = pos; _target = pos; }
    
    void setSpeed(uint32_t speed) {
        _speed = constrain(speed, MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
        _stepInterval = 1000000 / _speed;
    }
    uint32_t getSpeed() { return _speed; }
    
    void enable() { _enabled = true; }
    void disable() {
        _enabled = false;
        digitalWrite(_in1, LOW);
        digitalWrite(_in2, LOW);
        digitalWrite(_in3, LOW);
        digitalWrite(_in4, LOW);
    }
    bool isEnabled() { return _enabled; }
    
    bool update() {
        if (!_enabled) return false;
        if (_position == _target) {
            _direction = DIR_NONE;
            return false;
        }
        uint32_t now = micros();
        if (now - _lastStep >= _stepInterval) {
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
    
    bool isAtTarget() { return _position == _target; }
    void stop() { _target = _position; _direction = DIR_NONE; }
    void emergencyStop() { disable(); _target = _position; _direction = DIR_NONE; _enabled = false; }
    void reset() { _position = 0; _target = 0; _direction = DIR_NONE; _seqIndex = 0; }
    MotorDirection getDirection() { return _direction; }
    long remainingSteps() { return _target - _position; }
    
private:
    int _in1, _in2, _in3, _in4;
    volatile long _target;
    volatile long _position;
    volatile uint32_t _speed;
    volatile uint8_t _seqIndex;
    volatile bool _enabled;
    volatile MotorDirection _direction;
    uint32_t _lastStep;
    uint32_t _stepInterval;
    
    void writeStep(uint8_t idx) {
        uint8_t p = STEP_SEQ[idx & 0x07];
        digitalWrite(_in1, (p & 0b0001) ? HIGH : LOW);
        digitalWrite(_in2, (p & 0b0010) ? HIGH : LOW);
        digitalWrite(_in3, (p & 0b0100) ? HIGH : LOW);
        digitalWrite(_in4, (p & 0b1000) ? HIGH : LOW);
    }
    
    void stepCW() {
        _seqIndex = (_seqIndex + 1) & 0x07;
        _position++;
        _direction = DIR_CW;
        writeStep(_seqIndex);
    }
    
    void stepCCW() {
        _seqIndex = (_seqIndex - 1) & 0x07;
        if (_seqIndex > 7) _seqIndex = 7;
        _position--;
        _direction = DIR_CCW;
        writeStep(_seqIndex);
    }
};

// ============================================================================
// INVERSE KINEMATICS CLASS
// ============================================================================

class InverseKinematics {
public:
    InverseKinematics(float d, float l1, float l2)
        : _D(d), _L1(l1), _L2(l2)
        , _calLeft(0), _calRight(0)
        , _stepsPerDeg(STEPS_PER_DEGREE) {}
    
    bool calculateAngles(float x, float y, Angles &angles) {
        if (!isReachable(x, y)) return false;
        
        float halfD = _D / 2.0;
        float dA = sqrt(pow(x + halfD, 2) + pow(y, 2));
        float dB = sqrt(pow(x - halfD, 2) + pow(y, 2));
        
        float cosA = (pow(_L1, 2) + pow(dA, 2) - pow(_L2, 2)) / (2.0f * _L1 * dA);
        cosA = constrain(cosA, -1.0f, 1.0f);
        float alphaA = acos(cosA);
        float phiA = atan2(y, x + halfD);
        angles.left = degrees(phiA - alphaA);
        
        float cosB = (pow(_L1, 2) + pow(dB, 2) - pow(_L2, 2)) / (2.0f * _L1 * dB);
        cosB = constrain(cosB, -1.0f, 1.0f);
        float alphaB = acos(cosB);
        float phiB = atan2(y, x - halfD);
        angles.right = degrees(phiB + alphaB);
        
        return true;
    }
    
    void calculatePosition(float leftAngle, float rightAngle, Position &pos) {
        float halfD = _D / 2.0;
        float angleA = radians(leftAngle);
        float angleB = radians(rightAngle);
        
        float elbowAX = -halfD + _L1 * cos(angleA);
        float elbowAY = _L1 * sin(angleA);
        float elbowBX = halfD + _L1 * cos(angleB);
        float elbowBY = _L1 * sin(angleB);
        
        float midX = (elbowAX + elbowBX) / 2.0;
        float midY = (elbowAY + elbowBY) / 2.0;
        
        float vecX = elbowBX - elbowAX;
        float vecY = elbowBY - elbowAY;
        float vecLen = sqrt(vecX * vecX + vecY * vecY);
        
        float perpX = -vecY / vecLen;
        float perpY = vecX / vecLen;
        
        pos.x = midX + _L2 * perpX;
        pos.y = midY + _L2 * perpY;
    }
    
    long angleToSteps(float angle, bool isLeft) {
        if (isLeft) return (long)(angle * _stepsPerDeg) + _calLeft;
        else return (long)(angle * _stepsPerDeg) + _calRight;
    }
    
    float stepsToAngle(long steps, bool isLeft) {
        if (isLeft) return ((float)(steps - _calLeft)) / _stepsPerDeg;
        else return ((float)(steps - _calRight)) / _stepsPerDeg;
    }
    
    bool isReachable(float x, float y) {
        float halfD = _D / 2.0;
        if (y < 0) return false;
        
        float dA = sqrt(pow(x + halfD, 2) + pow(y, 2));
        float dB = sqrt(pow(x - halfD, 2) + pow(y, 2));
        
        float maxReach = _L1 + _L2;
        float minReach = abs(_L1 - _L2);
        
        if (dA > maxReach || dA < minReach) return false;
        if (dB > maxReach || dB < minReach) return false;
        
        return true;
    }
    
    void setCalibration(long left, long right) { _calLeft = left; _calRight = right; }
    void getCalibration(long &left, long &right) { left = _calLeft; right = _calRight; }
    
private:
    float _D, _L1, _L2;
    float _stepsPerDeg;
    long _calLeft, _calRight;
};

// ============================================================================
// ROBOT CONTROLLER CLASS
// ============================================================================

class RobotController {
public:
    void begin(StepperMotor &left, StepperMotor &right, StepperMotor &lift, InverseKinematics &ik) {
        _left = &left;
        _right = &right;
        _lift = &lift;
        _ik = &ik;
        _state = STATE_IDLE;
        _toolState = TOOL_RAISED;
        _speed = DEFAULT_SPEED;
        _gcodeBuffer = "";
    }
    
    void update() {
        if (_left) _left->update();
        if (_right) _right->update();
        if (_lift) _lift->update();
        
        updatePositionFromMotors();
        
        if (_state == STATE_MOVING) {
            if (_left->isAtTarget() && _right->isAtTarget()) {
                _state = STATE_IDLE;
                Serial.println("Movement complete");
            }
        }
        
        if (_gcodeBuffer.length() > 0 && _state == STATE_IDLE) {
            int nl = _gcodeBuffer.indexOf('\n');
            if (nl == -1) nl = _gcodeBuffer.length();
            String line = _gcodeBuffer.substring(0, nl);
            _gcodeBuffer = _gcodeBuffer.substring(nl + 1);
            executeGCodeLine(line);
        }
    }
    
    void updatePositionFromMotors() {
        if (!_left || !_right || !_ik) return;
        
        long leftSteps = _left->getPosition();
        long rightSteps = _right->getPosition();
        
        _angles.left = _ik->stepsToAngle(leftSteps, true);
        _angles.right = _ik->stepsToAngle(rightSteps, false);
        _ik->calculatePosition(_angles.left, _angles.right, _pos);
    }
    
    void moveTo(float x, float y) {
        Angles angles;
        if (!_ik->calculateAngles(x, y, angles)) {
            Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
            return;
        }
        
        long leftTarget = _ik->angleToSteps(angles.left, true);
        long rightTarget = _ik->angleToSteps(angles.right, false);
        
        Serial.printf("Moving to (%.1f, %.1f) -> Left: %ld, Right: %ld\n", x, y, leftTarget, rightTarget);
        
        if (_left) _left->setTarget(leftTarget);
        if (_right) _right->setTarget(rightTarget);
        
        _state = STATE_MOVING;
        
        while (!_left->isAtTarget() || !_right->isAtTarget()) {
            update();
            delay(1);
        }
        
        _state = STATE_IDLE;
    }
    
    void moveToAsync(float x, float y) {
        Angles angles;
        if (!_ik->calculateAngles(x, y, angles)) {
            Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
            return;
        }
        
        if (_left) _left->setTarget(_ik->angleToSteps(angles.left, true));
        if (_right) _right->setTarget(_ik->angleToSteps(angles.right, false));
        
        _state = STATE_MOVING;
    }
    
    void home() {
        Serial.println("Homing...");
        _state = STATE_HOMING;
        Position homePos = HOMING_POSITION;
        moveTo(homePos.x, homePos.y);
        _state = STATE_IDLE;
        Serial.println("Homing complete");
    }
    
    void assembly() {
        Serial.println("Moving to assembly position...");
        moveTo(0, 80);
        Serial.println("Assembly position reached");
    }
    
    void penUp() {
        Serial.println("Pen up");
        _state = STATE_LIFTING;
        if (_lift) _lift->setTarget(LIFT_STEPS_UP);
        _toolState = TOOL_RAISED;
        while (!_lift->isAtTarget()) { _lift->update(); delay(1); }
        delay(LIFT_WAIT_MS);
        _state = STATE_IDLE;
    }
    
    void penDown() {
        Serial.println("Pen down");
        _state = STATE_LIFTING;
        if (_lift) _lift->setTarget(LIFT_STEPS_DOWN);
        _toolState = TOOL_LOWERED;
        while (!_lift->isAtTarget()) { _lift->update(); delay(1); }
        delay(LIFT_WAIT_MS);
        _state = STATE_IDLE;
    }
    
    void setSpeed(float speed) {
        _speed = constrain(speed, MIN_SPEED, MAX_SPEED);
        uint32_t motorSpeed = constrain((uint32_t)(_speed * 25), MOTOR_MIN_SPEED, MOTOR_MAX_SPEED);
        if (_left) _left->setSpeed(motorSpeed);
        if (_right) _right->setSpeed(motorSpeed);
        Serial.printf("Speed: %.1f mm/s\n", _speed);
    }
    
    float getSpeed() { return _speed; }
    Position getPosition() { return _pos; }
    Angles getAngles() { return _angles; }
    RobotState getState() { return _state; }
    bool isBusy() { return _state != STATE_IDLE; }
    bool isPenUp() { return _toolState == TOOL_RAISED; }
    
    void emergencyStop() {
        Serial.println("EMERGENCY STOP!");
        if (_left) _left->emergencyStop();
        if (_right) _right->emergencyStop();
        if (_lift) _lift->emergencyStop();
        _state = STATE_PAUSED;
        _gcodeBuffer = "";
    }
    
    void setCalibration(long left, long right) { if (_ik) _ik->setCalibration(left, right); }
    void getCalibration(long &left, long &right) { if (_ik) _ik->getCalibration(left, right); }
    
    void processGCode(String gcode) { _gcodeBuffer += gcode + "\n"; }
    String getGCodeBuffer() { return _gcodeBuffer; }
    void clearGCodeBuffer() { _gcodeBuffer = ""; }
    
    void getMotorSteps(long &left, long &right) {
        left = _left ? _left->getPosition() : 0;
        right = _right ? _right->getPosition() : 0;
    }
    
private:
    StepperMotor* _left = nullptr;
    StepperMotor* _right = nullptr;
    StepperMotor* _lift = nullptr;
    InverseKinematics* _ik = nullptr;
    
    Position _pos = {0, 0};
    Angles _angles = {0, 0};
    ToolState _toolState = TOOL_RAISED;
    RobotState _state = STATE_IDLE;
    float _speed = DEFAULT_SPEED;
    String _gcodeBuffer = "";
    
    void executeGCodeLine(String line) {
        line.trim();
        if (line.length() == 0 || line.startsWith(";")) return;
        
        char cmd = line.charAt(0);
        
        if (cmd == 'G') {
            int g = line.substring(1).toFloat();
            
            if (g == 0 || g == 1) {
                float x = _pos.x, y = _pos.y, f = _speed;
                
                int spaceIdx = line.indexOf(' ');
                String params = spaceIdx > 0 ? line.substring(spaceIdx + 1) : "";
                
                for (int i = 0; i < params.length(); i++) {
                    char p = params.charAt(i);
                    if (p == 'X' || p == 'Y' || p == 'F') {
                        int nextSpace = params.indexOf(' ', i + 1);
                        String valStr = params.substring(i + 1, nextSpace > 0 ? nextSpace : params.length());
                        float val = valStr.toFloat();
                        
                        if (p == 'X') x = val;
                        else if (p == 'Y') y = val;
                        else if (p == 'F') { f = val; setSpeed(f); }
                    }
                }
                
                Serial.printf("G%d: X=%.1f Y=%.1f F=%.1f\n", g, x, y, f);
                moveTo(x, y);
            }
            else if (g == 28) {
                Serial.println("G28: Homing");
                home();
            }
        }
        else if (cmd == 'M') {
            int m = line.substring(1).toFloat();
            
            if (m == 3 || m == 03) {
                Serial.println("M3: Pen down");
                penDown();
            }
            else if (m == 5 || m == 05) {
                Serial.println("M5: Pen up");
                penUp();
            }
            else if (m == 999) {
                Serial.println("M999: Restart");
                delay(100);
                ESP.restart();
            }
        }
    }
};

// ============================================================================
// GLOBAL INSTANCES
// ============================================================================

StepperMotor leftMotor(LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
StepperMotor rightMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
StepperMotor liftMotor(LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);
InverseKinematics ik(D, L1, L2);
RobotController robot;

AsyncWebServer server(80);
WiFiManager wm;

// ============================================================================
// STATUS LED
// ============================================================================

unsigned long lastLedBlink = 0;
bool ledState = false;

void updateStatusLED() {
    unsigned long now = millis();
    if (now - lastLedBlink >= 500) {
        ledState = !ledState;
        digitalWrite(LED_PIN, ledState ? HIGH : LOW);
        lastLedBlink = now;
    }
}

// ============================================================================
// PRINT BANNER
// ============================================================================

void printBanner() {
    Serial.println();
    Serial.println("===========================================");
    Serial.println("  ESP32-C3 SCARA Robot Controller v1.0");
    Serial.println("===========================================");
    Serial.printf("Robot Geometry:\n");
    Serial.printf("  Shoulder (D): %.1f mm\n", D);
    Serial.printf("  Upper Arm (L1): %.1f mm\n", L1);
    Serial.printf("  Lower Arm (L2): %.1f mm\n", L2);
    Serial.printf("Working Envelope:\n");
    Serial.printf("  X: %.1f to %.1f mm\n", MIN_X, MAX_X);
    Serial.printf("  Y: %.1f to %.1f mm\n", MIN_Y, MAX_Y);
    Serial.printf("Pin Configuration:\n");
    Serial.printf("  Left Motor:  %d, %d, %d, %d\n", LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
    Serial.printf("  Right Motor: %d, %d, %d, %d\n", RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
    Serial.printf("  Lift Motor:  %d, %d, %d, %d\n", LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);
    Serial.println("===========================================");
}

// ============================================================================
// WEB SERVER
// ============================================================================

void setupWebServer() {
    Serial.println("Setting up web server...");
    
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");
    
    // Root - Web UI
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        String html = R"=====(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SCARA Robot</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:Arial;margin:0;padding:15px;background:#1a1a2e;color:#fff}
h1{color:#00d4ff;text-align:center;margin-bottom:20px}
.card{background:#16213e;border-radius:12px;padding:20px;margin-bottom:15px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.item{background:#0f0f23;padding:12px;border-radius:8px;text-align:center}
.item label{font-size:11px;color:#888;display:block}
.item span{font-size:16px;font-weight:bold;color:#00d4ff}
input{width:100%;padding:12px;margin:5px 0;border:1px solid #333;border-radius:8px;background:#0f0f23;color:#fff;font-size:16px}
button{width:100%;padding:14px;margin:5px 0;border:none;border-radius:8px;font-size:14px;font-weight:600;cursor:pointer}
.btn-pri{background:#00d4ff;color:#000}
.btn-sec{background:#333;color:#fff}
.btn-dan{background:#ff4757;color:#fff}
.btn-suc{background:#2ed573;color:#000}
.row{display:flex;gap:10px}
.row>*{flex:1}
textarea{width:100%;height:100px;padding:10px;border-radius:8px;background:#0f0f23;color:#fff;font-family:monospace;font-size:13px}
canvas{width:100%;aspect-ratio:1;background:#0f0f23;border-radius:8px;display:block}
#log{background:#0a0a1a;padding:10px;height:100px;overflow-y:auto;border-radius:8px;font:12px monospace}
.busy{color:#ffa502}
.idle{color:#2ed573}
</style>
</head>
<body>
<h1>🤖 SCARA Robot Controller</h1>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">📍 Robot Position</h3>
<canvas id="c" width="300" height="300"></canvas>
<div class="grid" style="margin-top:15px">
<div class="item"><label>X (mm)</label><span id="cx">0.0</span></div>
<div class="item"><label>Y (mm)</label><span id="cy">100.0</span></div>
<div class="item"><label>State</label><span id="cs" class="idle">Idle</span></div>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">📊 Motor Status</h3>
<div class="grid">
<div class="item"><label>Left Angle</label><span id="la">0.0°</span></div>
<div class="item"><label>Right Angle</label><span id="ra">0.0°</span></div>
<div class="item"><label>Left Steps</label><span id="ls">0</span></div>
<div class="item"><label>Right Steps</label><span id="rs">0</span></div>
<div class="item"><label>Pen</label><span id="ps">Up</span></div>
<div class="item"><label>Speed</label><span id="sp">20</span></div>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">🎯 Move Robot</h3>
<div class="row">
<div><label>X (mm)</label><input type="number" id="mx" value="0" min="-80" max="80"></div>
<div><label>Y (mm)</label><input type="number" id="my" value="100" min="30" max="165"></div>
</div>
<button class="btn-pri" onclick="move()">▶ Move to Position</button>
<div class="row">
<button class="btn-sec" onclick="home()">🏠 Home</button>
<button class="btn-sec" onclick="asm()">🔧 Assembly</button>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">✏️ Pen Control</h3>
<div class="row">
<button class="btn-suc" onclick="pen('up')">⬆ Raise Pen</button>
<button class="btn-pri" onclick="pen('down')">⬇ Lower Pen</button>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">⚡ Speed Control</h3>
<input type="range" id="sl" min="5" max="50" value="20" style="width:100%" oninput="document.getElementById('sv').textContent=this.value">
<div style="text-align:center;margin-top:10px"><span id="sv">20</span> mm/s</div>
<button class="btn-sec" onclick="speed()">Apply Speed</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">📝 G-Code</h3>
<textarea id="gc" placeholder="M3 (pen down)
G1 X20 Y100 F20
G1 X-20 Y100
M5 (pen up)"></textarea>
<button class="btn-pri" onclick="send()">▶ Send G-Code</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">🔧 Calibration</h3>
<div class="row">
<div><label>Left Offset</label><input type="number" id="cl" value="0"></div>
<div><label>Right Offset</label><input type="number" id="cr" value="0"></div>
</div>
<button class="btn-sec" onclick="cal()">💾 Save Calibration</button>
<button class="btn-dan" onclick="estop()">⏹ Emergency Stop</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:15px">📋 Activity Log</h3>
<div id="log"></div>
<button class="btn-sec" onclick="document.getElementById('log').innerHTML=''" style="margin-top:10px">Clear Log</button>
</div>

<script>
let t=setInterval(upd,500);
function L(m,t='i'){const l=document.getElementById('log');l.innerHTML+='<div><span style="color:#666">'+new Date().toLocaleTimeString()+'</span> <span style="color:'+(t=='e'?'#ff4757':t=='s'?'#2ed573':'#fff')+'">'+m+'</span></div>';l.scrollTop=l.scrollHeight}
async function upd(){try{const r=await fetch('/status');const d=await r.json();
document.getElementById('cx').textContent=d.x.toFixed(1);
document.getElementById('cy').textContent=d.y.toFixed(1);
document.getElementById('cs').textContent=d.busy?'Moving':'Idle';
document.getElementById('cs').className=d.busy?'busy':'idle';
document.getElementById('la').textContent=d.leftAngle.toFixed(1)+'°';
document.getElementById('ra').textContent=d.rightAngle.toFixed(1)+'°';
document.getElementById('ls').textContent=d.leftSteps;
document.getElementById('rs').textContent=d.rightSteps;
document.getElementById('ps').textContent=d.penUp?'Up':'Down';
document.getElementById('sp').textContent=d.speed;
draw(d.x,d.y);}catch(e){L('Connection error','e')}}
function draw(x,y){
const c=document.getElementById('c');const ctx=c.getContext('2d');
const w=300,h=300,s=w/200,cx=w/2,cy=h/2;
ctx.fillStyle='#0f0f23';ctx.fillRect(0,0,w,h);
ctx.strokeStyle='#222';for(let i=-80;i<=80;i+=20){ctx.beginPath();ctx.moveTo(cx+i*s,0);ctx.lineTo(cx+i*s,h);ctx.stroke()}
for(let i=0;i<=160;i+=20){ctx.beginPath();ctx.moveTo(0,cy-i*s);ctx.lineTo(w,cy-i*s);ctx.stroke()}
ctx.fillStyle='#00d4ff';ctx.beginPath();ctx.arc(cx-25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#7b68ee';ctx.beginPath();ctx.arc(cx+25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#2ed573';ctx.beginPath();ctx.arc(cx+x*s,cy-y*s,5,0,Math.PI*2);ctx.fill();}
async function move(){try{await fetch('/move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:parseFloat(document.getElementById('mx').value),y:parseFloat(document.getElementById('my').value)})});L('Moving to ('+document.getElementById('mx').value+', '+document.getElementById('my').value+')')}catch(e){L('Move error','e')}}
async function home(){try{await fetch('/home',{method:'POST'});L('Homing...');document.getElementById('mx').value='0';document.getElementById('my').value='100'}catch(e){L('Home error','e')}}
async function asm(){try{await fetch('/assembly',{method:'POST'});L('Moving to assembly position')}catch(e){L('Assembly error','e')}}
async function pen(s){try{await fetch('/pen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(s=='up'?{up:true}:{down:true})});L('Pen '+s)}catch(e){L('Pen error','e')}}
async function speed(){try{await fetch('/speed',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({speed:parseFloat(document.getElementById('sl').value)})});L('Speed: '+document.getElementById('sl').value+' mm/s')}catch(e){L('Speed error','e')}}
async function send(){const g=document.getElementById('gc').value;if(!g.trim())return;try{await fetch('/gcode?gcode='+encodeURIComponent(g),{method:'POST'});L('G-code sent');document.getElementById('gc').value=''}catch(e){L('G-code error','e')}}
async function cal(){try{await fetch('/cal',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({left:parseInt(document.getElementById('cl').value),right:parseInt(document.getElementById('cr').value)})});L('Calibration saved')}catch(e){L('Cal error','e')}}
async function estop(){if(!confirm('EMERGENCY STOP?'))return;try{await fetch('/estop',{method:'POST'});L('EMERGENCY STOP!','e')}catch(e){L('E-Stop error','e')}}
draw(0,100);L('Connected');
</script>
</body>
</html>
)=====";
        req->send(200, "text/html", html);
    });
    
    // Status
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* r = req->beginResponseStream("application/json");
        JsonDocument doc;
        Position pos = robot.getPosition();
        Angles ang = robot.getAngles();
        long ls, rs;
        robot.getMotorSteps(ls, rs);
        
        doc["x"] = pos.x;
        doc["y"] = pos.y;
        doc["leftAngle"] = ang.left;
        doc["rightAngle"] = ang.right;
        doc["leftSteps"] = ls;
        doc["rightSteps"] = rs;
        doc["busy"] = robot.isBusy();
        doc["penUp"] = robot.isPenUp();
        doc["speed"] = robot.getSpeed();
        
        serializeJson(doc, *r);
        req->send(r);
    });
    
    // Move
    server.on("/move", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                robot.moveToAsync(doc["x"] | 0, doc["y"] | 0);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });
    
    // Pen
    server.on("/pen", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                if (doc["up"].as<bool>()) robot.penUp();
                else if (doc["down"].as<bool>()) robot.penDown();
                else { req->send(400, "text/plain", "Invalid"); return; }
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });
    
    // Speed
    server.on("/speed", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                robot.setSpeed(doc["speed"] | DEFAULT_SPEED);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });
    
    // G-code
    server.on("/gcode", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("gcode", true)) {
            String gcode = req->getParam("gcode", true)->value();
            gcode.replace("\\n", "\n");
            gcode.replace("\\r", "\r");
            robot.processGCode(gcode);
            req->send(200, "text/plain", "OK");
        } else req->send(400, "text/plain", "Missing");
    });
    
    // Home
    server.on("/home", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.home();
        req->send(200, "text/plain", "OK");
    });
    
    // Assembly
    server.on("/assembly", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.assembly();
        req->send(200, "text/plain", "OK");
    });
    
    // E-Stop
    server.on("/estop", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.emergencyStop();
        req->send(200, "text/plain", "EMERGENCY STOP");
    });
    
    // Calibration
    server.on("/cal", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* r = req->beginResponseStream("application/json");
        JsonDocument doc;
        long l, r2;
        robot.getCalibration(l, r2);
        doc["left"] = l;
        doc["right"] = r2;
        serializeJson(doc, *r);
        req->send(r);
    });
    
    server.on("/cal", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                robot.setCalibration(doc["left"] | 0, doc["right"] | 0);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });
    
    // Restart
    server.on("/restart", HTTP_POST, [](AsyncWebServerRequest* req) {
        req->send(200, "text/plain", "Restarting...");
        delay(200);
        ESP.restart();
    });
    
    // Info
    server.on("/info", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* r = req->beginResponseStream("application/json");
        JsonDocument doc;
        doc["version"] = "1.0";
        doc["board"] = "ESP32-C3";
        doc["motors"] = "3x 28BYJ-48";
        doc["uptime"] = millis();
        doc["freeHeap"] = ESP.getFreeHeap();
        doc["wifi"] = WiFi.SSID();
        doc["rssi"] = WiFi.RSSI();
        serializeJson(doc, *r);
        req->send(r);
    });
    
    // 404
    server.onNotFound([](AsyncWebServerRequest* req) {
        req->send(404, "text/plain", "Not found");
    });
    
    // CORS options
    server.on("/move", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
    server.on("/pen", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
    server.on("/speed", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
    server.on("/cal", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
    server.on("/gcode", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
    
    server.begin();
    Serial.println("Web server started on port 80");
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(100);
    
    printBanner();
    
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    
    Serial.println("Initializing stepper motors...");
    leftMotor.begin();
    rightMotor.begin();
    liftMotor.begin();
    
    leftMotor.setSpeed(MOTOR_DEFAULT_SPEED);
    rightMotor.setSpeed(MOTOR_DEFAULT_SPEED);
    liftMotor.setSpeed(LIFT_SPEED);
    
    leftMotor.enable();
    rightMotor.enable();
    liftMotor.enable();
    
    Serial.println("Motors initialized");
    
    robot.begin(leftMotor, rightMotor, liftMotor, ik);
    
    Serial.println("\nConnecting to WiFi...");
    WiFi.setSleep(WIFI_PS_NONE);
    
    wm.setConnectRetries(3);
    wm.setConnectTimeout(15);
    wm.setAPTimeout(60);
    
    bool connected = wm.autoConnect(WIFI_AP_NAME);
    
    if (!connected) {
        Serial.println("WiFi connection failed, starting AP...");
    }
    
    Serial.println();
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.print("RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
    
    if (MDNS.begin(LOCAL_DOMAIN)) {
        Serial.print("mDNS: http://");
        Serial.print(LOCAL_DOMAIN);
        Serial.println("/");
        MDNS.addService("http", "tcp", 80);
    }
    
    setupWebServer();
    
    Serial.println("\n===========================================");
    Serial.println("SCARA Robot Ready!");
    Serial.println("===========================================");
    
    robot.home();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    robot.update();
    updateStatusLED();
}