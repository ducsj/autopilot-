// ============================================================================
// ESP32-C3 SCARA ROBOT CONTROLLER v1.0
// Hardware: ESP32-C3 SuperMini + 3x 28BYJ-48 + 3x ULN2003A
// No extra hardware (no limit switches, no sensors)
// ============================================================================

// ============================================================================
// INCLUDES
// ============================================================================
#include <Arduino.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <math.h>
#include "types.h"

// ============================================================================
// CONFIGURATION
// ============================================================================

// Robot Geometry - 5-bar Parallel SCARA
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

const float D = 50.0;   // Shoulder distance (mm)
const float L1 = 70.0;  // Upper arm length (mm)
const float L2 = 100.0; // Lower arm length (mm)

// Stepper Motor Configuration - 28BYJ-48
const float STEPS_PER_REV = 4096.0;
const float GEAR_REDUCTION = 1.0;
const float STEPS_PER_DEGREE = (STEPS_PER_REV * GEAR_REDUCTION) / 360.0;  // ~11.38 steps/degree

// Working Envelope
const float MIN_Y = 30.0, MAX_Y = 165.0;
const float MIN_X = -80.0, MAX_X = 80.0;
const Position HOMING_POSITION = {x: 0.0, y: 100.0};

// Speed Settings
const float MIN_SPEED = 5.0, MAX_SPEED = 50.0, DEFAULT_SPEED = 20.0;
const float POSITION_TOLERANCE = 0.5;

// PIN CONFIGURATION - ESP32-C3 SuperMini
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

// LIFT MOTOR - GPIO 8, 9, 10, 18
static const int LIFT_IN1 = GPIO_NUM_8;
static const int LIFT_IN2 = GPIO_NUM_9;
static const int LIFT_IN3 = GPIO_NUM_10;
static const int LIFT_IN4 = GPIO_NUM_18;

// Calibration
const long CAL_LEFT_OFFSET = 0;
const long CAL_RIGHT_OFFSET = 0;

// Lift Motor Settings
const int LIFT_STEPS_UP = 500;
const int LIFT_STEPS_DOWN = 0;
const int LIFT_SPEED = 300;
const int LIFT_WAIT_MS = 200;

// WiFi
const char* WIFI_AP_NAME = "SCARA-Robot";
const char* LOCAL_DOMAIN = "scara.local";

// 28BYJ-48 Half-Step Sequence
const uint8_t STEP_SEQ[8] = {
    0b0001, 0b0011, 0b0010, 0b0110,
    0b0100, 0b1100, 0b1000, 0b1001
};

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

// Web Server
AsyncWebServer server(80);

// Stepper Motors
Stepper leftMotor(LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
Stepper rightMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
Stepper liftMotor(LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);

// Inverse Kinematics
InverseKinematics ik(D, L1, L2);

// Robot State
Position currentPos = {0, 0};
Angles currentAngles = {0, 0};
ToolState toolState = TOOL_RAISED;
RobotState state = STATE_IDLE;
float speed = DEFAULT_SPEED;
String gcodeBuffer = "";

// ============================================================================
// STEPPER CLASS
// ============================================================================

Stepper::Stepper(int in1, int in2, int in3, int in4)
    : _in1(in1), _in2(in2), _in3(in3), _in4(in4)
    , _seqIndex(0), _target(0), _position(0)
    , _speed(500), _lastStep(0), _interval(2000)
    , _enabled(false)
{}

void Stepper::begin()
{
    pinMode(_in1, OUTPUT);
    pinMode(_in2, OUTPUT);
    pinMode(_in3, OUTPUT);
    pinMode(_in4, OUTPUT);
    
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
    digitalWrite(_in3, LOW);
    digitalWrite(_in4, LOW);
    
    _interval = 1000000 / _speed;
}

void Stepper::writeStep(int idx)
{
    uint8_t pattern = STEP_SEQ[idx & 0x07];
    digitalWrite(_in1, (pattern & 0b0001) ? HIGH : LOW);
    digitalWrite(_in2, (pattern & 0b0010) ? HIGH : LOW);
    digitalWrite(_in3, (pattern & 0b0100) ? HIGH : LOW);
    digitalWrite(_in4, (pattern & 0b1000) ? HIGH : LOW);
}

void Stepper::stepCW()
{
    _seqIndex = (_seqIndex + 1) & 0x07;
    _position++;
    writeStep(_seqIndex);
}

void Stepper::stepCCW()
{
    _seqIndex = (_seqIndex - 1) & 0x07;
    if (_seqIndex < 0) _seqIndex = 7;
    _position--;
    writeStep(_seqIndex);
}

void Stepper::setTarget(long steps) { _target = steps; }
long Stepper::getTarget() { return _target; }
long Stepper::getPosition() { return _position; }

void Stepper::setSpeed(uint32_t speed)
{
    _speed = speed;
    _interval = 1000000 / speed;
}

uint32_t Stepper::getSpeed() { return _speed; }

bool Stepper::update()
{
    if (!_enabled) return false;
    if (_position == _target) return false;
    
    uint32_t now = micros();
    if (now - _lastStep >= _interval) {
        if (_position < _target) stepCW();
        else stepCCW();
        _lastStep = now;
        return true;
    }
    return false;
}

void Stepper::enable() { _enabled = true; }

void Stepper::disable()
{
    _enabled = false;
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
    digitalWrite(_in3, LOW);
    digitalWrite(_in4, LOW);
}

bool Stepper::isAtTarget() { return _position == _target; }
void Stepper::stop() { _target = _position; }

// ============================================================================
// INVERSE KINEMATICS
// ============================================================================

InverseKinematics::InverseKinematics(float shoulder, float upperArm, float lowerArm)
    : _D(shoulder), _L1(upperArm), _L2(lowerArm)
    , _calLeft(0), _calRight(0)
    , _stepsPerDeg(STEPS_PER_DEGREE)
{}

bool InverseKinematics::calculateAngles(float x, float y, Angles &angles)
{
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

Position InverseKinematics::calculatePosition(float leftAngle, float rightAngle)
{
    Position pos;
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
    
    return pos;
}

long InverseKinematics::angleToSteps(float angle, bool isLeft)
{
    if (isLeft) return (long)(angle * _stepsPerDeg) + _calLeft;
    else return (long)(angle * _stepsPerDeg) + _calRight;
}

float InverseKinematics::stepsToAngle(long steps, bool isLeft)
{
    if (isLeft) return ((float)(steps - _calLeft)) / _stepsPerDeg;
    else return ((float)(steps - _calRight)) / _stepsPerDeg;
}

bool InverseKinematics::isReachable(float x, float y)
{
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

// ============================================================================
// ROBOT FUNCTIONS
// ============================================================================

void robotBegin()
{
    Serial.println("Initializing stepper motors...");
    
    leftMotor.begin();
    rightMotor.begin();
    liftMotor.begin();
    
    leftMotor.setSpeed(500);
    rightMotor.setSpeed(500);
    liftMotor.setSpeed(LIFT_SPEED);
    
    leftMotor.enable();
    rightMotor.enable();
    liftMotor.enable();
    
    ik.setCalibration(CAL_LEFT_OFFSET, CAL_RIGHT_OFFSET);
    robotHome();
    
    Serial.println("Robot initialized!");
}

void robotUpdate()
{
    leftMotor.update();
    rightMotor.update();
    liftMotor.update();
    
    long leftSteps = leftMotor.getPosition();
    long rightSteps = rightMotor.getPosition();
    
    currentAngles.left = ik.stepsToAngle(leftSteps, true);
    currentAngles.right = ik.stepsToAngle(rightSteps, false);
    currentPos = ik.calculatePosition(currentAngles.left, currentAngles.right);
    
    if (state == STATE_MOVING) {
        if (leftMotor.isAtTarget() && rightMotor.isAtTarget()) {
            state = STATE_IDLE;
            Serial.println("Movement complete");
        }
    }
}

void robotMoveTo(float x, float y)
{
    Angles angles;
    if (!ik.calculateAngles(x, y, angles)) {
        Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
        return;
    }
    
    long targetLeftSteps = ik.angleToSteps(angles.left, true);
    long targetRightSteps = ik.angleToSteps(angles.right, false);
    
    leftMotor.setTarget(targetLeftSteps);
    rightMotor.setTarget(targetRightSteps);
    
    state = STATE_MOVING;
    
    while (!leftMotor.isAtTarget() || !rightMotor.isAtTarget()) {
        robotUpdate();
        delay(1);
    }
    
    state = STATE_IDLE;
}

bool robotMoveToAsync(float x, float y)
{
    Angles angles;
    if (!ik.calculateAngles(x, y, angles)) {
        Serial.printf("Position (%.1f, %.1f) not reachable\n", x, y);
        return false;
    }
    
    leftMotor.setTarget(ik.angleToSteps(angles.left, true));
    rightMotor.setTarget(ik.angleToSteps(angles.right, false));
    
    state = STATE_MOVING;
    return true;
}

Position robotGetPosition() { return currentPos; }
Angles robotGetAngles() { return currentAngles; }
bool robotIsBusy() { return state != STATE_IDLE; }
bool robotIsPenUp() { return toolState == TOOL_RAISED; }

void robotPenUp()
{
    liftMotor.setTarget(LIFT_STEPS_UP);
    toolState = TOOL_RAISED;
    while (!liftMotor.isAtTarget()) { liftMotor.update(); delay(1); }
    delay(LIFT_WAIT_MS);
}

void robotPenDown()
{
    liftMotor.setTarget(LIFT_STEPS_DOWN);
    toolState = TOOL_LOWERED;
    while (!liftMotor.isAtTarget()) { liftMotor.update(); delay(1); }
    delay(LIFT_WAIT_MS);
}

void robotSetSpeed(float s)
{
    speed = constrain(s, MIN_SPEED, MAX_SPEED);
    uint32_t motorSpeed = constrain((uint32_t)(speed * 20), 100, 1000);
    leftMotor.setSpeed(motorSpeed);
    rightMotor.setSpeed(motorSpeed);
}

float robotGetSpeed() { return speed; }

void robotHome()
{
    Serial.println("Homing...");
    state = STATE_HOMING;
    robotMoveTo(HOMING_POSITION.x, HOMING_POSITION.y);
    state = STATE_IDLE;
    Serial.println("Homing complete");
}

void robotEstop()
{
    leftMotor.stop();
    rightMotor.stop();
    liftMotor.stop();
    state = STATE_IDLE;
    Serial.println("EMERGENCY STOP!");
}

void robotSetCalibration(long left, long right) { ik.setCalibration(left, right); }
void robotGetCalibration(long &left, long &right) { ik.getCalibration(left, right); }

void robotAssembly()
{
    Angles angles = {45.0, 45.0};
    leftMotor.setTarget(ik.angleToSteps(angles.left, true));
    rightMotor.setTarget(ik.angleToSteps(angles.right, false));
    while (!leftMotor.isAtTarget() || !rightMotor.isAtTarget()) {
        robotUpdate();
        delay(1);
    }
}

void setGCode(String code) { gcodeBuffer = code; }

void machineLoop()
{
    if (state != STATE_IDLE) return;
    if (gcodeBuffer.length() == 0) return;
    
    int lineEnd = gcodeBuffer.indexOf('\n');
    String line = (lineEnd == -1) ? gcodeBuffer : gcodeBuffer.substring(0, lineEnd);
    gcodeBuffer = (lineEnd == -1) ? "" : gcodeBuffer.substring(lineEnd + 1);
    
    line.trim();
    if (line.length() == 0) return;
    
    char buf[line.length() + 1];
    line.toCharArray(buf, sizeof(buf));
    
    char* token = strtok(buf, " ");
    if (!token) return;
    
    String cmd = token;
    std::map<String, float> params;
    
    while ((token = strtok(NULL, " ")) != NULL) {
        String param(token);
        if (param.length() > 1) {
            params[param.substring(0, 1)] = param.substring(1).toFloat();
        }
    }
    
    if (cmd == "G1" || cmd == "G0") {
        float x = params.count("X") ? params["X"] : currentPos.x;
        float y = params.count("Y") ? params["Y"] : currentPos.y;
        float f = params.count("F") ? params["F"] : speed;
        robotSetSpeed(f);
        robotMoveTo(x, y);
    }
    else if (cmd == "G28") {
        robotHome();
    }
    else if (cmd == "M3" || cmd == "M03") {
        robotPenDown();
    }
    else if (cmd == "M5" || cmd == "M05") {
        robotPenUp();
    }
    else if (cmd == "M999") {
        delay(100);
        ESP.restart();
    }
}

// ============================================================================
// WEB SERVER
// ============================================================================

void setupWebServer()
{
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
*{box-sizing:border-box}
body{font-family:Arial;margin:0;padding:15px;background:#1a1a2e;color:#fff}
h1{color:#00d4ff;text-align:center}
.card{background:#16213e;border-radius:10px;padding:15px;margin-bottom:15px}
.status{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.item{background:rgba(0,0,0,0.3);padding:10px;border-radius:8px}
.item label{font-size:12px;color:#888;display:block}
.item span{font-size:18px;font-weight:bold;color:#00d4ff}
input{width:100%;padding:12px;margin:5px 0;border:1px solid #333;border-radius:8px;background:#0f0f23;color:#fff}
button{width:100%;padding:12px;margin:5px 0;border:none;border-radius:8px;font-size:16px;font-weight:bold;cursor:pointer}
.btn-primary{background:#00d4ff;color:#000}
.btn-secondary{background:#333;color:#fff}
.btn-danger{background:#ff4757;color:#fff}
.btn-success{background:#2ed573;color:#000}
.row{display:flex;gap:10px}
.row>*{flex:1}
textarea{width:100%;height:80px;padding:10px;border-radius:8px;background:#0f0f23;color:#fff;font-family:monospace}
#log{background:#0a0a1a;padding:10px;height:80px;overflow-y:auto;border-radius:8px;font-family:monospace;font-size:12px}
.busy{color:#ffa502}
.idle{color:#2ed573}
</style>
</head>
<body>
<h1>🤖 SCARA Robot</h1>

<div class="card">
<h3>📊 Status</h3>
<div class="status">
<div class="item"><label>X</label><span id="posX">0.0</span></div>
<div class="item"><label>Y</label><span id="posY">0.0</span></div>
<div class="item"><label>Left Angle</label><span id="angL">0.0°</span></div>
<div class="item"><label>Right Angle</label><span id="angR">0.0°</span></div>
<div class="item"><label>Status</label><span id="status">Idle</span></div>
<div class="item"><label>Pen</label><span id="pen">Raised</span></div>
</div>
</div>

<div class="card">
<h3>📍 Move</h3>
<div class="row">
<input type="number" id="moveX" value="0">
<input type="number" id="moveY" value="100">
</div>
<button class="btn-primary" onclick="moveTo()">▶ Move</button>
<div class="row">
<button class="btn-secondary" onclick="home()">🏠 Home</button>
<button class="btn-secondary" onclick="assembly()">🔧 Assembly</button>
</div>
</div>

<div class="card">
<h3>✏️ Pen</h3>
<div class="row">
<button class="btn-success" onclick="penUp()">⬆ Up</button>
<button class="btn-primary" onclick="penDown()">⬇ Down</button>
</div>
</div>

<div class="card">
<h3>⚡ Speed</h3>
<input type="range" id="speedSlider" min="5" max="50" value="20" oninput="document.getElementById('speedVal').textContent=this.value">
<span id="speedVal">20</span> mm/s
<button class="btn-secondary" onclick="setSpeed()">Apply</button>
</div>

<div class="card">
<h3>📝 G-Code</h3>
<textarea id="gcode" placeholder="M3&#10;G1 X20 Y100 F20&#10;M5"></textarea>
<button class="btn-primary" onclick="sendGcode()">Send</button>
</div>

<div class="card">
<h3>🔧 System</h3>
<button class="btn-danger" onclick="estop()">⏹ E-Stop</button>
</div>

<div class="card">
<h3>📋 Log</h3>
<div id="log"></div>
</div>

<script>
let t1=setInterval(update,500);
function log(msg){const l=document.getElementById('log');l.innerHTML+='<div>'+new Date().toLocaleTimeString()+' '+msg+'</div>';l.scrollTop=l.scrollHeight}
async function update(){try{const r=await fetch('/status');const d=await r.json();document.getElementById('posX').textContent=d.x.toFixed(1);document.getElementById('posY').textContent=d.y.toFixed(1);document.getElementById('angL').textContent=d.leftAngle.toFixed(1)+'°';document.getElementById('angR').textContent=d.rightAngle.toFixed(1)+'°';const s=document.getElementById('status');s.textContent=d.busy?'Moving':'Idle';s.className=d.busy?'busy':'idle';document.getElementById('pen').textContent=d.penUp?'Raised':'Lowered'}catch(e){log('Error')}}
async function moveTo(){try{await fetch('/move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:parseFloat(document.getElementById('moveX').value),y:parseFloat(document.getElementById('moveY').value)})});log('Move: X='+document.getElementById('moveX').value+' Y='+document.getElementById('moveY').value)}catch(e){log('Move error')}}
async function penUp(){try{await fetch('/pen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({up:true})});log('Pen up')}catch(e){log('Pen error')}}
async function penDown(){try{await fetch('/pen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({down:true})});log('Pen down')}catch(e){log('Pen error')}}
async function setSpeed(){try{await fetch('/speed',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({speed:parseFloat(document.getElementById('speedSlider').value)})});log('Speed: '+document.getElementById('speedSlider').value)}catch(e){log('Speed error')}}
async function home(){try{await fetch('/home',{method:'POST'});log('Homing')}catch(e){log('Home error')}}
async function assembly(){try{await fetch('/assembly',{method:'POST'});log('Assembly')}catch(e){log('Assembly error')}}
async function estop(){if(!confirm('E-Stop?'))return;try{await fetch('/estop',{method:'POST'});log('E-STOP!')}catch(e){log('E-Stop error')}}
async function sendGcode(){const g=document.getElementById('gcode').value;if(!g.trim())return;try{await fetch('/gcode?gcode='+encodeURIComponent(g),{method:'POST'});log('G-code sent');document.getElementById('gcode').value=''}catch(e){log('G-code error')}}
log('Connected');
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
        Position pos = robotGetPosition();
        Angles ang = robotGetAngles();
        doc["x"] = pos.x;
        doc["y"] = pos.y;
        doc["leftAngle"] = ang.left;
        doc["rightAngle"] = ang.right;
        doc["busy"] = robotIsBusy();
        doc["penUp"] = robotIsPenUp();
        doc["speed"] = robotGetSpeed();
        serializeJson(doc, *r);
        req->send(r);
    });
    
    // Move
    server.on("/move", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                robotMoveToAsync(doc["x"] | 0, doc["y"] | 0);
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
                if (doc["up"].as<bool>()) robotPenUp();
                else if (doc["down"].as<bool>()) robotPenDown();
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
                robotSetSpeed(doc["speed"] | DEFAULT_SPEED);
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
            setGCode(gcode);
            req->send(200, "text/plain", "OK");
        } else req->send(400, "text/plain", "Missing");
    });
    
    // Home
    server.on("/home", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotHome();
        req->send(200, "text/plain", "OK");
    });
    
    // Assembly
    server.on("/assembly", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotAssembly();
        req->send(200, "text/plain", "OK");
    });
    
    // E-Stop
    server.on("/estop", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotEstop();
        req->send(200, "text/plain", "OK");
    });
    
    // CORS
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    
    server.begin();
    Serial.println("Web server started!");
}

// ============================================================================
// SETUP
// ============================================================================

void setup()
{
    Serial.begin(115200);
    Serial.println();
    Serial.println("===========================================");
    Serial.println("  ESP32-C3 SCARA Robot Controller v1.0");
    Serial.println("===========================================");
    
    robotBegin();
    
    Serial.println("Connecting to WiFi...");
    WiFiManager wm;
    wm.setConnectRetries(3);
    wm.setConnectTimeout(10);
    WiFi.setSleep(WIFI_PS_NONE);
    
    if (!wm.autoConnect(WIFI_AP_NAME)) {
        Serial.println("WiFi failed, starting AP...");
    }
    
    Serial.println();
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    
    if (MDNS.begin(LOCAL_DOMAIN)) {
        Serial.print("mDNS: http://");
        Serial.print(LOCAL_DOMAIN);
        Serial.println("/");
    }
    MDNS.addService("http", "tcp", 80);
    
    setupWebServer();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop()
{
    robotUpdate();
    machineLoop();
}