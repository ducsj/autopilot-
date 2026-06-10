/**
 * main.cpp - ESP32-C3 SCARA Robot Controller
 * 
 * Main entry point and web server
 */

#include <Arduino.h>
#include <WiFiManager.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <Update.h>

#include "config.h"
#include "types.h"
#include "StepperMotor.h"
#include "InverseKinematics.h"
#include "RobotController.h"

// ============================================================================
// GLOBAL INSTANCES
// ============================================================================

// Stepper motors
StepperMotor leftMotor(LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
StepperMotor rightMotor(RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
StepperMotor liftMotor(LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);

// Inverse kinematics solver
InverseKinematics ik(D, L1, L2);

// Robot controller
RobotController robot;

// Web server
AsyncWebServer server(WEB_SERVER_PORT);

// WiFi Manager
WiFiManager wm;

// ============================================================================
// STATUS LED
// ============================================================================

unsigned long lastLedBlink = 0;
bool ledState = false;

void updateStatusLED()
{
    if (LED_BLINK_NONE == 0) {
        digitalWrite(LED_PIN, LOW);
        return;
    }
    
    unsigned long now = millis();
    if (now - lastLedBlink >= LED_BLINK_SLOW) {
        ledState = !ledState;
        digitalWrite(LED_PIN, ledState ? HIGH : LOW);
        lastLedBlink = now;
    }
}

// ============================================================================
// SERIAL DEBUG
// ============================================================================

void printBanner()
{
    Serial.println();
    Serial.println("===========================================");
    Serial.println("   ESP32-C3 SCARA Robot Controller");
    Serial.println("   Version 1.0");
    Serial.println("===========================================");
    Serial.println();
    Serial.printf("Robot Geometry:\n");
    Serial.printf("  Shoulder (D): %.1f mm\n", D);
    Serial.printf("  Upper Arm (L1): %.1f mm\n", L1);
    Serial.printf("  Lower Arm (L2): %.1f mm\n", L2);
    Serial.println();
    Serial.printf("Working Envelope:\n");
    Serial.printf("  X: %.1f to %.1f mm\n", MIN_X, MAX_X);
    Serial.printf("  Y: %.1f to %.1f mm\n", MIN_Y, MAX_Y);
    Serial.println();
    Serial.printf("Pin Configuration:\n");
    Serial.printf("  Left Motor:  %d, %d, %d, %d\n", LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
    Serial.printf("  Right Motor: %d, %d, %d, %d\n", RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
    Serial.printf("  Lift Motor:  %d, %d, %d, %d\n", LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);
    Serial.println();
    Serial.println("===========================================");
}

void printStatus()
{
    Position pos = robot.getPosition();
    Angles ang = robot.getAngles();
    
    Serial.printf("\n[STATUS]\n");
    Serial.printf("  Position: X=%.1f Y=%.1f\n", pos.x, pos.y);
    Serial.printf("  Angles: Left=%.1f° Right=%.1f°\n", ang.left, ang.right);
    Serial.printf("  Steps: Left=%ld Right=%ld\n", leftMotor.getPosition(), rightMotor.getPosition());
    Serial.printf("  State: %d\n", robot.getState());
    Serial.printf("  Pen: %s\n", robot.isPenUp() ? "Up" : "Down");
    Serial.printf("  Speed: %.1f mm/s\n", robot.getSpeed());
    Serial.printf("  Free Heap: %d bytes\n", ESP.getFreeHeap());
}

// ============================================================================
// WEB SERVER SETUP
// ============================================================================

void setupWebServer()
{
    Serial.println("Setting up web server...");
    
    // CORS headers
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");
    
    // =========================================================================
    // ROOT - Web UI
    // =========================================================================
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        // Serve embedded HTML
        const char html[] = R"=====(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SCARA Robot</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:Arial;margin:0;padding:15px;background:#1a1a2e;color:#fff}
h1{color:#00d4ff;text-align:center}
.card{background:#16213e;border-radius:12px;padding:20px;margin-bottom:15px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.item{background:#0f0f23;padding:12px;border-radius:8px;text-align:center}
.item label{font-size:11px;color:#888;display:block}
.item span{font-size:16px;font-weight:bold;color:#00d4ff}
input{width:100%;padding:12px;margin:5px 0;border:1px solid #333;border-radius:8px;background:#0f0f23;color:#fff}
button{width:100%;padding:14px;margin:5px 0;border:none;border-radius:8px;font-size:14px;font-weight:600;cursor:pointer}
.btn-pri{background:#00d4ff;color:#000}
.btn-sec{background:#333;color:#fff}
.btn-dan{background:#ff4757;color:#fff}
.btn-suc{background:#2ed573;color:#000}
.row{display:flex;gap:10px}
.row>*{flex:1}
textarea{width:100%;height:100px;padding:10px;border-radius:8px;background:#0f0f23;color:#fff;font-family:monospace}
canvas{width:100%;aspect-ratio:1;background:#0f0f23;border-radius:8px}
#log{background:#0a0a1a;padding:10px;height:100px;overflow-y:auto;border-radius:8px;font:12px monospace}
.busy{color:#ffa502}
.idle{color:#2ed573}
</style>
</head>
<body>
<h1>🤖 SCARA Robot</h1>

<div class="card">
<h3>📍 Position</h3>
<canvas id="c"></canvas>
<div class="grid" style="margin-top:10px">
<div class="item"><label>X</label><span id="cx">0.0</span></div>
<div class="item"><label>Y</label><span id="cy">100</span></div>
<div class="item"><label>State</label><span id="cs">Idle</span></div>
</div>
</div>

<div class="card">
<h3>📊 Status</h3>
<div class="grid">
<div class="item"><label>Left°</label><span id="la">0.0°</span></div>
<div class="item"><label>Right°</label><span id="ra">0.0°</span></div>
<div class="item"><label>Left St</label><span id="ls">0</span></div>
<div class="item"><label>Right St</label><span id="rs">0</span></div>
<div class="item"><label>Pen</label><span id="ps">Up</span></div>
<div class="item"><label>mm/s</label><span id="sp">20</span></div>
</div>
</div>

<div class="card">
<h3>🎯 Move</h3>
<div class="row">
<input type="number" id="mx" value="0" placeholder="X">
<input type="number" id="my" value="100" placeholder="Y">
</div>
<button class="btn-pri" onclick="move()">▶ Move</button>
<div class="row">
<button class="btn-sec" onclick="home()">🏠 Home</button>
<button class="btn-sec" onclick="asm()">🔧 Asm</button>
</div>
</div>

<div class="card">
<h3>✏️ Pen</h3>
<div class="row">
<button class="btn-suc" onclick="pen('up')">⬆ Up</button>
<button class="btn-pri" onclick="pen('down')">⬇ Down</button>
</div>
</div>

<div class="card">
<h3>⚡ Speed</h3>
<input type="range" id="sl" min="5" max="50" value="20" oninput="document.getElementById('sv').textContent=this.value">
<span id="sv">20</span> mm/s
<button class="btn-sec" onclick="speed()">Apply</button>
</div>

<div class="card">
<h3>📝 G-Code</h3>
<textarea id="gc" placeholder="M3&#10;G1 X20 Y100 F20&#10;M5"></textarea>
<button class="btn-pri" onclick="send()">Send</button>
</div>

<div class="card">
<h3>🔧 System</h3>
<div class="row">
<input type="number" id="cl" placeholder="L" value="0">
<input type="number" id="cr" placeholder="R" value="0">
</div>
<button class="btn-sec" onclick="cal()">Save Cal</button>
<button class="btn-dan" onclick="estop()">⏹ E-Stop</button>
</div>

<div class="card">
<h3>📋 Log</h3>
<div id="log"></div>
<button class="btn-sec" onclick="document.getElementById('log').innerHTML=''">Clear</button>
</div>

<script>
let t=setInterval(upd,500);
function L(m,t='i'){const l=document.getElementById('log');l.innerHTML+='<div><span style="color:#888">'+new Date().toLocaleTimeString()+'</span> <span style="color:'+(t=='e'?'#ff4757':t=='s'?'#2ed573':'#fff')+'">'+m+'</span></div>';l.scrollTop=l.scrollHeight}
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
draw(d.x,d.y);}catch(e){L('Error','e')}}
function draw(x,y){
const c=document.getElementById('c');const ctx=c.getContext('2d');
c.width=c.offsetWidth;c.height=c.offsetHeight;
const w=c.width,h=c.height,s=Math.min(w,h)/200,cx=w/2,cy=h/2;
ctx.fillStyle='#0f0f23';ctx.fillRect(0,0,w,h);
ctx.strokeStyle='#222';for(let i=-80;i<=80;i+=20){ctx.beginPath();ctx.moveTo(cx+i*s,0);ctx.lineTo(cx+i*s,h);ctx.stroke()}
for(let i=0;i<=160;i+=20){ctx.beginPath();ctx.moveTo(0,cy-i*s);ctx.lineTo(w,cy-i*s);ctx.stroke()}
ctx.fillStyle='#00d4ff';ctx.beginPath();ctx.arc(cx-25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#7b68ee';ctx.beginPath();ctx.arc(cx+25*s,cy,5,0,Math.PI*2);ctx.fill();
ctx.fillStyle='#2ed573';ctx.beginPath();ctx.arc(cx+x*s,cy-y*s,5,0,Math.PI*2);ctx.fill();}
async function move(){try{await fetch('/move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:parseFloat(document.getElementById('mx').value),y:parseFloat(document.getElementById('my').value)})});L('Move: '+document.getElementById('mx').value+','+document.getElementById('my').value)}catch(e){L('Move error','e')}}
async function home(){try{await fetch('/home',{method:'POST'});L('Homing');document.getElementById('mx').value='0';document.getElementById('my').value='100'}catch(e){L('Home error','e')}}
async function asm(){try{await fetch('/assembly',{method:'POST'});L('Assembly')}catch(e){L('Asm error','e')}}
async function pen(s){try{await fetch('/pen',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(s=='up'?{up:true}:{down:true})});L('Pen '+s)}catch(e){L('Pen error','e')}}
async function speed(){try{await fetch('/speed',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({speed:parseFloat(document.getElementById('sl').value)})});L('Speed: '+document.getElementById('sl').value)}catch(e){L('Speed error','e')}}
async function send(){const g=document.getElementById('gc').value;if(!g.trim())return;try{await fetch('/gcode?gcode='+encodeURIComponent(g),{method:'POST'});L('G-code sent');document.getElementById('gc').value=''}catch(e){L('G-code error','e')}}
async function cal(){try{await fetch('/cal',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({left:parseInt(document.getElementById('cl').value),right:parseInt(document.getElementById('cr').value)})});L('Cal saved')}catch(e){L('Cal error','e')}}
async function estop(){if(!confirm('E-Stop?'))return;try{await fetch('/estop',{method:'POST'});L('E-STOP!','e')}catch(e){L('E-Stop error','e')}}
draw(0,100);L('Connected');
</script>
</body>
</html>
)=====";
        req->send(200, "text/html", html);
    });
    
    // =========================================================================
    // STATUS
    // =========================================================================
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* response = req->beginResponseStream("application/json");
        JsonDocument doc;
        
        Position pos = robot.getPosition();
        Angles ang = robot.getAngles();
        
        doc["x"] = pos.x;
        doc["y"] = pos.y;
        doc["leftAngle"] = ang.left;
        doc["rightAngle"] = ang.right;
        doc["leftSteps"] = leftMotor.getPosition();
        doc["rightSteps"] = rightMotor.getPosition();
        doc["busy"] = robot.isBusy();
        doc["penUp"] = robot.isPenUp();
        doc["speed"] = robot.getSpeed();
        
        serializeJson(doc, *response);
        req->send(response);
    });
    
    // =========================================================================
    // MOVE
    // =========================================================================
    server.on("/move", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                float x = doc["x"] | 0;
                float y = doc["y"] | 0;
                robot.moveTo(x, y);
                req->send(200, "text/plain", "OK");
                return;
            }
        }
        req->send(400, "text/plain", "Invalid request");
    });
    
    // =========================================================================
    // PEN
    // =========================================================================
    server.on("/pen", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("body", true)) {
            String body = req->getParam("body", true)->value();
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                if (doc["up"].as<bool>()) {
                    robot.penUp();
                    req->send(200, "text/plain", "Pen raised");
                } else if (doc["down"].as<bool>()) {
                    robot.penDown();
                    req->send(200, "text/plain", "Pen lowered");
                } else {
                    req->send(400, "text/plain", "Invalid");
                }
                return;
            }
        }
        req->send(400, "text/plain", "Invalid request");
    });
    
    // =========================================================================
    // SPEED
    // =========================================================================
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
        req->send(400, "text/plain", "Invalid request");
    });
    
    // =========================================================================
    // G-CODE
    // =========================================================================
    server.on("/gcode", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("gcode", true)) {
            String gcode = req->getParam("gcode", true)->value();
            gcode.replace("\\n", "\n");
            gcode.replace("\\r", "\r");
            robot.processGCode(gcode);
            req->send(200, "text/plain", "OK");
        } else {
            req->send(400, "text/plain", "Missing gcode parameter");
        }
    });
    
    // =========================================================================
    // HOME
    // =========================================================================
    server.on("/home", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.home();
        req->send(200, "text/plain", "OK");
    });
    
    // =========================================================================
    // ASSEMBLY
    // =========================================================================
    server.on("/assembly", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.assembly();
        req->send(200, "text/plain", "OK");
    });
    
    // =========================================================================
    // E-STOP
    // =========================================================================
    server.on("/estop", HTTP_POST, [](AsyncWebServerRequest* req) {
        robot.emergencyStop();
        req->send(200, "text/plain", "EMERGENCY STOP");
    });
    
    // =========================================================================
    // CALIBRATION
    // =========================================================================
    server.on("/cal", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* response = req->beginResponseStream("application/json");
        JsonDocument doc;
        long l, r;
        robot.getCalibration(l, r);
        doc["left"] = l;
        doc["right"] = r;
        serializeJson(doc, *response);
        req->send(response);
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
        req->send(400, "text/plain", "Invalid request");
    });
    
    // =========================================================================
    // RESTART
    // =========================================================================
    server.on("/restart", HTTP_POST, [](AsyncWebServerRequest* req) {
        req->send(200, "text/plain", "Restarting...");
        delay(500);
        ESP.restart();
    });
    
    // =========================================================================
    // INFO
    // =========================================================================
    server.on("/info", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* response = req->beginResponseStream("application/json");
        JsonDocument doc;
        doc["version"] = "1.0";
        doc["board"] = "ESP32-C3";
        doc["motors"] = "3x 28BYJ-48";
        doc["uptime"] = millis();
        doc["freeHeap"] = ESP.getFreeHeap();
        doc["wifi"] = WiFi.SSID();
        doc["rssi"] = WiFi.RSSI();
        serializeJson(doc, *response);
        req->send(response);
    });
    
    // =========================================================================
    // 404
    // =========================================================================
    server.onNotFound([](AsyncWebServerRequest* req) {
        req->send(404, "text/plain", "Not found");
    });
    
    // Handle OPTIONS for CORS
    server.on("/move", HTTP_OPTIONS, [](AsyncWebServerRequest* req) {
        req->send(200);
    });
    server.on("/pen", HTTP_OPTIONS, [](AsyncWebServerRequest* req) {
        req->send(200);
    });
    server.on("/speed", HTTP_OPTIONS, [](AsyncWebServerRequest* req) {
        req->send(200);
    });
    server.on("/cal", HTTP_OPTIONS, [](AsyncWebServerRequest* req) {
        req->send(200);
    });
    server.on("/gcode", HTTP_OPTIONS, [](AsyncWebServerRequest* req) {
        req->send(200);
    });
    
    server.begin();
    Serial.println("Web server started on port 80");
}

// ============================================================================
// SETUP
// ============================================================================

void setup()
{
    // Serial
    Serial.begin(SERIAL_BAUD);
    delay(100);
    
    // Print banner
    printBanner();
    
    // Status LED
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    
    // Initialize motors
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
    
    // Initialize robot
    robot.begin(leftMotor, rightMotor, liftMotor, ik);
    
    // WiFi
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
    
    // mDNS
    if (MDNS.begin(LOCAL_DOMAIN)) {
        Serial.print("mDNS: http://");
        Serial.print(LOCAL_DOMAIN);
        Serial.println("/");
        MDNS.addService("http", "tcp", 80);
    }
    
    // Web server
    setupWebServer();
    
    Serial.println("\n===========================================");
    Serial.println("SCARA Robot Ready!");
    Serial.println("===========================================");
    
    // Home robot
    robot.home();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop()
{
    // Update robot
    robot.update();
    
    // Update status LED
    updateStatusLED();
    
    // Debug output (every 5 seconds)
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 5000) {
        // printStatus(); // Uncomment for serial debug
        lastDebug = millis();
    }
}