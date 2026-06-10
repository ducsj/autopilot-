// ============================================================================
// ESP32-C3 SCARA ROBOT CONTROLLER v1.0 - SINGLE FILE (NO SEPARATE .h)
// Hardware: ESP32-C3 SuperMini + 3x 28BYJ-48 + 3x ULN2003A
// ============================================================================

#include <Arduino.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <math.h>

// ============================================================================
// TYPES - DEFINED HERE (not in separate file)
// ============================================================================

struct Angles {
    float left;
    float right;
};

struct Position {
    float x;
    float y;
};

enum RobotState {
    STATE_IDLE,
    STATE_MOVING,
    STATE_HOMING,
    STATE_LIFTING,
    STATE_ERROR
};

enum ToolState {
    TOOL_RAISED,
    TOOL_LOWERED
};

// ============================================================================
// CONFIGURATION
// ============================================================================

const float D = 50.0;   // Shoulder distance (mm)
const float L1 = 70.0;  // Upper arm length (mm)
const float L2 = 100.0; // Lower arm length (mm)

const float STEPS_PER_DEGREE = (4096.0 * 64.0) / 360.0;

const float MIN_Y = 30.0, MAX_Y = 165.0;
const float MIN_X = -80.0, MAX_X = 80.0;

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

const int LIFT_STEPS_UP = 500;
const int LIFT_STEPS_DOWN = 0;
const int LIFT_SPEED = 300;
const int LIFT_WAIT_MS = 200;

const char* WIFI_AP_NAME = "SCARA-Robot";
const char* LOCAL_DOMAIN = "scara.local";

const uint8_t STEP_SEQ[8] = {
    0b0001, 0b0011, 0b0010, 0b0110,
    0b0100, 0b1100, 0b1000, 0b1001
};

const int MOTOR_MIN_SPEED = 100;
const int MOTOR_MAX_SPEED = 1000;
const int MOTOR_DEFAULT_SPEED = 500;

// ============================================================================
// STEPPER CLASS
// ============================================================================

class Stepper {
private:
    int _in1, _in2, _in3, _in4;
    uint32_t _speed;
    uint32_t _interval;
    uint32_t _lastStep;
    long _position;
    long _target;
    int _seqIndex;
    bool _enabled;

    void writeStep(int idx) {
        uint8_t p = STEP_SEQ[idx & 0x07];
        digitalWrite(_in1, (p & 0b0001) ? HIGH : LOW);
        digitalWrite(_in2, (p & 0b0010) ? HIGH : LOW);
        digitalWrite(_in3, (p & 0b0100) ? HIGH : LOW);
        digitalWrite(_in4, (p & 0b1000) ? HIGH : LOW);
    }

public:
    Stepper(int in1, int in2, int in3, int in4)
        : _in1(in1), _in2(in2), _in3(in3), _in4(in4)
        , _speed(500), _interval(2000), _lastStep(0)
        , _position(0), _target(0), _seqIndex(0), _enabled(false) {}

    void begin() {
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

    void setTarget(long steps) { _target = steps; }
    long getTarget() { return _target; }
    long getPosition() { return _position; }
    void setPosition(long pos) { _position = pos; _target = pos; }

    void setSpeed(uint32_t speed) {
        _speed = constrain(speed, (uint32_t)MOTOR_MIN_SPEED, (uint32_t)MOTOR_MAX_SPEED);
        _interval = 1000000 / _speed;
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

    bool update() {
        if (!_enabled) return false;
        if (_position == _target) return false;

        uint32_t now = micros();
        if (now - _lastStep >= _interval) {
            if (_position < _target) {
                _seqIndex = (_seqIndex + 1) & 0x07;
                _position++;
            } else {
                _seqIndex = (_seqIndex - 1) & 0x07;
                if (_seqIndex > 7) _seqIndex = 7;
                _position--;
            }
            writeStep(_seqIndex);
            _lastStep = now;
            return true;
        }
        return false;
    }

    bool isAtTarget() { return _position == _target; }
    void stop() { _target = _position; }
};

// ============================================================================
// IK CLASS
// ============================================================================

class IK {
private:
    float _d, _l1, _l2;
    long _calL, _calR;
    float _stepsPerDeg;

public:
    IK(float d, float l1, float l2) : _d(d), _l1(l1), _l2(l2), _calL(0), _calR(0) {
        _stepsPerDeg = STEPS_PER_DEGREE;
    }

    bool calculateAngles(float x, float y, Angles &a) {
        if (!isReachable(x, y)) return false;

        float hd = _d / 2.0;
        float dA = sqrt(pow(x + hd, 2) + pow(y, 2));
        float dB = sqrt(pow(x - hd, 2) + pow(y, 2));

        float cosA = (pow(_l1, 2) + pow(dA, 2) - pow(_l2, 2)) / (2.0f * _l1 * dA);
        cosA = constrain(cosA, -1.0f, 1.0f);
        float alphaA = acos(cosA);
        float phiA = atan2(y, x + hd);
        a.left = degrees(phiA - alphaA);

        float cosB = (pow(_l1, 2) + pow(dB, 2) - pow(_l2, 2)) / (2.0f * _l1 * dB);
        cosB = constrain(cosB, -1.0f, 1.0f);
        float alphaB = acos(cosB);
        float phiB = atan2(y, x - hd);
        a.right = degrees(phiB + alphaB);

        return true;
    }

    Position calculatePosition(float la, float ra) {
        Position p;
        float hd = _d / 2.0;

        float eAX = -hd + _l1 * cos(radians(la));
        float eAY = _l1 * sin(radians(la));
        float eBX = hd + _l1 * cos(radians(ra));
        float eBY = _l1 * sin(radians(ra));

        float mx = (eAX + eBX) / 2.0;
        float my = (eAY + eBY) / 2.0;

        float vx = eBX - eAX;
        float vy = eBY - eAY;
        float vl = sqrt(vx * vx + vy * vy);

        p.x = mx + _l2 * (-vy / vl);
        p.y = my + _l2 * (vx / vl);

        return p;
    }

    long angleToSteps(float a, bool isLeft) {
        if (isLeft) return (long)(a * _stepsPerDeg) + _calL;
        return (long)(a * _stepsPerDeg) + _calR;
    }

    float stepsToAngle(long s, bool isLeft) {
        if (isLeft) return ((float)(s - _calL)) / _stepsPerDeg;
        return ((float)(s - _calR)) / _stepsPerDeg;
    }

    bool isReachable(float x, float y) {
        float hd = _d / 2.0;
        if (y < 0) return false;

        float dA = sqrt(pow(x + hd, 2) + pow(y, 2));
        float dB = sqrt(pow(x - hd, 2) + pow(y, 2));

        float maxR = _l1 + _l2;
        float minR = abs(_l1 - _l2);

        if (dA > maxR || dA < minR) return false;
        if (dB > maxR || dB < minR) return false;

        return true;
    }

    void setCal(long l, long r) { _calL = l; _calR = r; }
    void getCal(long &l, long &r) { l = _calL; r = _calR; }
};

// ============================================================================
// GLOBAL OBJECTS
// ============================================================================

Stepper leftMotor(LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
Stepper rightMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
Stepper liftMotor(LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);
IK ik(D, L1, L2);

AsyncWebServer server(80);

// Robot State
Position curPos = {0, 0};
Angles curAngles = {0, 0};
ToolState toolState = TOOL_RAISED;
RobotState robotState = STATE_IDLE;
float robotSpeed = DEFAULT_SPEED;
String gcodeBuf = "";

// ============================================================================
// ROBOT FUNCTIONS
// ============================================================================

void robotBegin() {
    Serial.println("Initializing motors...");
    leftMotor.begin();
    rightMotor.begin();
    liftMotor.begin();

    leftMotor.setSpeed(MOTOR_DEFAULT_SPEED);
    rightMotor.setSpeed(MOTOR_DEFAULT_SPEED);
    liftMotor.setSpeed(LIFT_SPEED);

    leftMotor.enable();
    rightMotor.enable();
    liftMotor.enable();

    Serial.println("Motors ready!");
}

void robotUpdate() {
    leftMotor.update();
    rightMotor.update();
    liftMotor.update();

    curAngles.left = ik.stepsToAngle(leftMotor.getPosition(), true);
    curAngles.right = ik.stepsToAngle(rightMotor.getPosition(), false);
    curPos = ik.calculatePosition(curAngles.left, curAngles.right);

    if (robotState == STATE_MOVING) {
        if (leftMotor.isAtTarget() && rightMotor.isAtTarget()) {
            robotState = STATE_IDLE;
            Serial.println("Move done!");
        }
    }
}

void robotMoveTo(float x, float y) {
    Angles a;
    if (!ik.calculateAngles(x, y, a)) {
        Serial.printf("Not reachable: %.1f, %.1f\n", x, y);
        return;
    }

    leftMotor.setTarget(ik.angleToSteps(a.left, true));
    rightMotor.setTarget(ik.angleToSteps(a.right, false));
    robotState = STATE_MOVING;

    while (!leftMotor.isAtTarget() || !rightMotor.isAtTarget()) {
        robotUpdate();
        delay(1);
    }
    robotState = STATE_IDLE;
}

void robotMoveToAsync(float x, float y) {
    Angles a;
    if (!ik.calculateAngles(x, y, a)) return;

    leftMotor.setTarget(ik.angleToSteps(a.left, true));
    rightMotor.setTarget(ik.angleToSteps(a.right, false));
    robotState = STATE_MOVING;
}

void robotPenUp() {
    toolState = TOOL_RAISED;
    liftMotor.setTarget(LIFT_STEPS_UP);
    while (!liftMotor.isAtTarget()) { liftMotor.update(); delay(1); }
    delay(LIFT_WAIT_MS);
}

void robotPenDown() {
    toolState = TOOL_LOWERED;
    liftMotor.setTarget(LIFT_STEPS_DOWN);
    while (!liftMotor.isAtTarget()) { liftMotor.update(); delay(1); }
    delay(LIFT_WAIT_MS);
}

void robotSetSpeed(float s) {
    robotSpeed = constrain(s, MIN_SPEED, MAX_SPEED);
    uint32_t ms = constrain((uint32_t)(robotSpeed * 25), (uint32_t)MOTOR_MIN_SPEED, (uint32_t)MOTOR_MAX_SPEED);
    leftMotor.setSpeed(ms);
    rightMotor.setSpeed(ms);
}

void robotHome() {
    Serial.println("Homing...");
    robotState = STATE_HOMING;
    robotMoveTo(0, 100);
    robotState = STATE_IDLE;
    Serial.println("Homed!");
}

void robotEstop() {
    leftMotor.stop();
    rightMotor.stop();
    liftMotor.stop();
    robotState = STATE_IDLE;
    gcodeBuf = "";
    Serial.println("E-STOP!");
}

void robotAssembly() {
    robotMoveTo(0, 80);
}

void setGCode(String c) { gcodeBuf += c + "\n"; }

Position robotGetPos() { return curPos; }
Angles robotGetAngles() { return curAngles; }
bool robotIsBusy() { return robotState != STATE_IDLE; }
bool robotIsPenUp() { return toolState == TOOL_RAISED; }
float robotGetSpeed() { return robotSpeed; }
void robotGetCal(long &l, long &r) { ik.getCal(l, r); }
void robotSetCal(long l, long r) { ik.setCal(l, r); }

void machineLoop() {
    if (robotState != STATE_IDLE) return;
    if (gcodeBuf.length() == 0) return;

    int nl = gcodeBuf.indexOf('\n');
    if (nl == -1) nl = gcodeBuf.length();
    String line = gcodeBuf.substring(0, nl);
    gcodeBuf = gcodeBuf.substring(nl + 1);

    line.trim();
    if (line.length() == 0) return;

    if (line.startsWith(";")) return;

    char cmd = line.charAt(0);

    if (cmd == 'G') {
        int g = line.substring(1).toFloat();

        if (g == 0 || g == 1) {
            float x = curPos.x, y = curPos.y, f = robotSpeed;

            int sp = line.indexOf(' ');
            if (sp >= 0) {
                String p = line.substring(sp + 1);
                for (int i = 0; i < p.length(); i++) {
                    char c = p.charAt(i);
                    if (c == 'X') {
                        int ns = p.indexOf(' ', i + 1);
                        x = p.substring(i + 1, ns > 0 ? ns : p.length()).toFloat();
                    } else if (c == 'Y') {
                        int ns = p.indexOf(' ', i + 1);
                        y = p.substring(i + 1, ns > 0 ? ns : p.length()).toFloat();
                    } else if (c == 'F') {
                        int ns = p.indexOf(' ', i + 1);
                        f = p.substring(i + 1, ns > 0 ? ns : p.length()).toFloat();
                        robotSetSpeed(f);
                    }
                }
            }
            robotMoveTo(x, y);
        }
        else if (g == 28) {
            robotHome();
        }
    }
    else if (cmd == 'M') {
        int m = line.substring(1).toFloat();
        if (m == 3 || m == 03) robotPenDown();
        else if (m == 5 || m == 05) robotPenUp();
        else if (m == 999) {
            delay(100);
            ESP.restart();
        }
    }
}

// ============================================================================
// WEB SERVER
// ============================================================================

void setupWebServer() {
    Serial.println("Starting web server...");

    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");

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
h1{color:#00d4ff;text-align:center;margin-bottom:15px}
.card{background:#16213e;border-radius:12px;padding:15px;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.item{background:#0f0f23;padding:10px;border-radius:8px;text-align:center}
.item label{font-size:10px;color:#888;display:block}
.item span{font-size:14px;font-weight:bold;color:#00d4ff}
input{width:100%;padding:10px;margin:4px 0;border:1px solid #333;border-radius:6px;background:#0f0f23;color:#fff;font-size:14px}
button{width:100%;padding:12px;margin:4px 0;border:none;border-radius:6px;font-size:13px;font-weight:600;cursor:pointer}
.btn-pri{background:#00d4ff;color:#000}
.btn-sec{background:#333;color:#fff}
.btn-dan{background:#ff4757;color:#fff}
.btn-suc{background:#2ed573;color:#000}
.row{display:flex;gap:8px}
.row>*{flex:1}
textarea{width:100%;height:80px;padding:8px;border-radius:6px;background:#0f0f23;color:#fff;font-family:monospace}
#log{background:#0a0a1a;padding:8px;height:80px;overflow-y:auto;border-radius:6px;font:11px monospace}
.busy{color:#ffa502}
.idle{color:#2ed573}
canvas{width:100%;aspect-ratio:1;background:#0f0f23;border-radius:8px;display:block}
</style>
</head>
<body>
<h1>🤖 SCARA Robot</h1>

<div class="card">
<canvas id="c" width="280" height="280"></canvas>
<div class="grid" style="margin-top:10px">
<div class="item"><label>X</label><span id="cx">0.0</span></div>
<div class="item"><label>Y</label><span id="cy">100.0</span></div>
<div class="item"><label>State</label><span id="cs" class="idle">Idle</span></div>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">📊 Status</h3>
<div class="grid">
<div class="item"><label>Left°</label><span id="la">0.0°</span></div>
<div class="item"><label>Right°</label><span id="ra">0.0°</span></div>
<div class="item"><label>Pen</label><span id="ps">Up</span></div>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">🎯 Move</h3>
<div class="row">
<input type="number" id="mx" value="0" min="-80" max="80">
<input type="number" id="my" value="100" min="30" max="165">
</div>
<button class="btn-pri" onclick="move()">▶ Move</button>
<div class="row">
<button class="btn-sec" onclick="home()">🏠 Home</button>
<button class="btn-sec" onclick="asm()">🔧 Asm</button>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">✏️ Pen</h3>
<div class="row">
<button class="btn-suc" onclick="pen('up')">⬆ Up</button>
<button class="btn-pri" onclick="pen('down')">⬇ Down</button>
</div>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">⚡ Speed</h3>
<input type="range" id="sl" min="5" max="50" value="20" style="width:100%" oninput="document.getElementById('sv').textContent=this.value">
<div style="text-align:center;margin-top:8px"><span id="sv">20</span> mm/s</div>
<button class="btn-sec" onclick="speed()">Apply</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">📝 G-Code</h3>
<textarea id="gc" placeholder="M3&#10;G1 X20 Y100 F20&#10;M5"></textarea>
<button class="btn-pri" onclick="send()">▶ Send</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">🔧 System</h3>
<button class="btn-dan" onclick="estop()">⏹ E-Stop</button>
</div>

<div class="card">
<h3 style="color:#00d4ff;margin-bottom:10px">📋 Log</h3>
<div id="log"></div>
<button class="btn-sec" onclick="document.getElementById('log').innerHTML=''" style="margin-top:8px">Clear</button>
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
document.getElementById('ps').textContent=d.penUp?'Up':'Down';
draw(d.x,d.y);}catch(e){L('Error','e')}}
function draw(x,y){
const c=document.getElementById('c');const ctx=c.getContext('2d');
const w=280,h=280,s=w/200,cx=w/2,cy=h/2;
ctx.fillStyle='#0f0f23';ctx.fillRect(0,0,w,h);
ctx.strokeStyle='#222';for(let i=-80;i<=80;i+=20){ctx.beginPath();ctx.moveTo(cx+i*s,0);ctx.lineTo(cx+i*s,h);ctx.stroke()}
for(let i=0;i<=160;i+=20){ctx.beginPath();ctx.moveTo(0,cy-i*s);ctx.lineTo(w,cy-i*s);ctx.stroke()}
ctx.fillStyle='#00d4ff';ctx.beginPath();ctx.arc(cx-25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#7b68ee';ctx.beginPath();ctx.arc(cx+25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#2ed573';ctx.beginPath();ctx.arc(cx+x*s,cy-y*s,5,0,Math.PI*2);ctx.fill();}
async function move(){try{await fetch('/move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:parseFloat(document.getElementById('mx').value),y:parseFloat(document.getElementById('my').value)})});L('Moving to ('+document.getElementById('mx').value+', '+document.getElementById('my').value+')')}catch(e){L('Move error','e')}}
async function home(){try{await fetch('/home',{method:'POST'});L('Homing');document.getElementById('mx').value='0';document.getElementById('my').value='100'}catch(e){L('Home error','e')}}
async function asm(){try{await fetch('/assembly',{method:'POST'});L('Assembly')}catch(e){L('Asm error','e')}}
async function pen(s){try{await fetch('/pen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(s=='up'?{up:true}:{down:true})});L('Pen '+s)}catch(e){L('Pen error','e')}}
async function speed(){try{await fetch('/speed',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({speed:parseFloat(document.getElementById('sl').value)})});L('Speed: '+document.getElementById('sl').value+' mm/s')}catch(e){L('Speed error','e')}}
async function send(){const g=document.getElementById('gc').value;if(!g.trim())return;try{await fetch('/gcode?gcode='+encodeURIComponent(g),{method:'POST'});L('G-code sent');document.getElementById('gc').value=''}catch(e){L('G-code error','e')}}
async function estop(){if(!confirm('E-Stop?'))return;try{await fetch('/estop',{method:'POST'});L('E-STOP!','e')}catch(e){L('E-Stop error','e')}}
draw(0,100);L('Connected');
</script>
</body>
</html>
)=====";
        req->send(200, "text/html", html);
    });

    server.on("/status", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* r = req->beginResponseStream("application/json");
        JsonDocument doc;
        Position p = robotGetPos();
        Angles a = robotGetAngles();
        doc["x"] = p.x;
        doc["y"] = p.y;
        doc["leftAngle"] = a.left;
        doc["rightAngle"] = a.right;
        doc["busy"] = robotIsBusy();
        doc["penUp"] = robotIsPenUp();
        doc["speed"] = robotGetSpeed();
        serializeJson(doc, *r);
        req->send(r);
    });

    server.on("/move", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String b = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, b)) {
                robotMoveToAsync(doc["x"] | 0, doc["y"] | 0);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });

    server.on("/pen", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String b = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, b)) {
                if (doc["up"].as<bool>()) robotPenUp();
                else if (doc["down"].as<bool>()) robotPenDown();
                else { req->send(400, "text/plain", "Invalid"); return; }
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });

    server.on("/speed", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String b = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, b)) {
                robotSetSpeed(doc["speed"] | DEFAULT_SPEED);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid");
    });

    server.on("/gcode", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("gcode", true)) {
            String g = req->getParam("gcode", true)->value();
            g.replace("\\n", "\n");
            setGCode(g);
            req->send(200, "text/plain", "OK");
        } else req->send(400, "text/plain", "Missing");
    });

    server.on("/home", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotHome();
        req->send(200, "text/plain", "OK");
    });

    server.on("/assembly", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotAssembly();
        req->send(200, "text/plain", "OK");
    });

    server.on("/estop", HTTP_POST, [](AsyncWebServerRequest* req) {
        robotEstop();
        req->send(200, "text/plain", "OK");
    });

    server.onNotFound([](AsyncWebServerRequest* req) {
        req->send(404, "text/plain", "Not found");
    });

    server.begin();
    Serial.println("Web server started!");
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("===========================================");
    Serial.println("  ESP32-C3 SCARA Robot v1.0");
    Serial.println("===========================================");
    Serial.printf("D=%.1f L1=%.1f L2=%.1f\n", D, L1, L2);

    robotBegin();

    Serial.println("Connecting WiFi...");
    WiFi.setSleep(WIFI_PS_NONE);

    WiFiManager wm;
    wm.setConnectRetries(3);
    wm.setTimeout(15);

    if (!wm.autoConnect(WIFI_AP_NAME)) {
        Serial.println("WiFi failed, starting AP...");
    }

    Serial.println();
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());

    if (MDNS.begin(LOCAL_DOMAIN)) {
        Serial.printf("mDNS: http://%s/\n", LOCAL_DOMAIN);
        MDNS.addService("http", "tcp", 80);
    }

    setupWebServer();

    Serial.println("\n===========================================");
    Serial.println("SCARA Robot Ready!");
    Serial.println("===========================================");

    robotHome();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    robotUpdate();
    machineLoop();
}