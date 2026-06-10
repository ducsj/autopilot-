# ESP32-C3 SCARA Robot Controller v1.0

**Complete firmware for 5-bar parallel SCARA robot**

![SCARA Robot](https://img.shields.io/badge/ESP32-C3-SuperMini-blue)
![Stepper Motors](https://img.shields.io/badge/Motors-3x%2028BYJ--48-green)
![No Extra Hardware](https://img.shields.io/badge/Hardware-None%20Required-yellow)

---

## 🤖 Robot Overview

```
         (Pen Point P)
               ●
              / \
             /   \
        L2 /       \ L2  (100mm)
           /         \
      [Elbow A]   [Elbow B]
           \         /
            \       /
           L1 \     / L1  (70mm)
              |     |
     [Motor A]       [Motor B]
              ======
           shoulder = 50mm
```

### Robot Geometry

| Parameter | Value | Description |
|-----------|-------|-------------|
| D (Shoulder) | 50mm | Distance between motors |
| L1 (Upper Arm) | 70mm | Motor to elbow |
| L2 (Lower Arm) | 100mm | Elbow to pen |

### Working Envelope

- **X:** -80 to +80 mm
- **Y:** 30 to 165 mm
- **Home:** (0, 100) mm

---

## 🛠️ Hardware Required

### Components
- **1x** ESP32-C3 SuperMini
- **3x** 28BYJ-48 stepper motors
- **3x** ULN2003A driver boards
- **5V 3A power supply** (recommended)

### ⚠️ No extra hardware required!
- No limit switches
- No AS5600 encoders
- No additional sensors

---

## 🔌 Wiring Diagram

```
ESP32-C3 SuperMini
┌─────────────────────────────────────────┐
│                                         │
│   GPIO 0 ──────────────────► ULN2003 #1 (Left Motor)
│   GPIO 1 ──────────────────►    IN1
│   GPIO 2 ──────────────────►    IN2
│   GPIO 3 ──────────────────►    IN3
│                               └─►    IN4
│                                         │
│   GPIO 4 ──────────────────► ULN2003 #2 (Right Motor)
│   GPIO 5 ──────────────────►    IN1
│   GPIO 6 ──────────────────►    IN2
│   GPIO 7 ──────────────────►    IN3
│                               └─►    IN4
│                                         │
│   GPIO 8 ──────────────────► ULN2003 #3 (Lift Motor)
│   GPIO 9 ──────────────────►    IN1
│   GPIO 10 ─────────────────►    IN2
│   GPIO 18 ─────────────────►    IN3
│                               └─►    IN4
│                                         │
│   5V  ─────────────────────► All ULN2003 VCC
│   5V  ─────────────────────► All 28BYJ-48 (Red wire)
│   GND ─────────────────────► All ULN2003 GND
│   GND ─────────────────────► All 28BYJ-48 (Black wire)
│                                         │
└─────────────────────────────────────────┘
```

### Pin Assignment

| ESP32-C3 | ULN2003 | Motor |
|----------|---------|-------|
| GPIO 0 | IN1 | Left |
| GPIO 1 | IN2 | Left |
| GPIO 2 | IN3 | Left |
| GPIO 3 | IN4 | Left |
| GPIO 4 | IN1 | Right |
| GPIO 5 | IN2 | Right |
| GPIO 6 | IN3 | Right |
| GPIO 7 | IN4 | Right |
| GPIO 8 | IN1 | Lift |
| GPIO 9 | IN2 | Lift |
| GPIO 10 | IN3 | Lift |
| GPIO 18 | IN4 | Lift |
| 5V | VCC | All |
| GND | GND | All |

---

## 📦 Installation

### Option 1: PlatformIO (Recommended)

```bash
# Clone the project
git clone https://github.com/ducsj/autopilot-.git esp32-scara-robot
cd esp32-scara-robot

# Install dependencies
pio pkg install

# Build
pio run

# Upload
pio run --target upload

# Monitor
pio device monitor
```

### Option 2: Arduino IDE

1. **Install ESP32 Board Support**
   - File → Preferences → Additional URLs
   - Add: `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
   - Tools → Board → Board Manager → Install "ESP32"

2. **Install Libraries**
   - WiFiManager (by tzapu)
   - ArduinoJson (by Benoit Blanchon)
   - ESPAsyncWebServer (manual install)

3. **Manual Library Install**
   ```bash
   cd ~/Arduino/libraries
   git clone https://github.com/me-no-dev/ESPAsyncWebServer.git
   git clone https://github.com/me-no-dev/AsyncTCP.git
   ```

4. **Open Sketch**
   - Copy `Arduino-IDE/esp32_scara_robot/` to your Arduino sketches folder
   - Open `esp32_scara_robot.ino`

5. **Configure Board**
   - Tools → Board → ESP32C3 Dev Module
   - Tools → USB CDC On Boot → Enabled
   - Tools → CPU Frequency → 160MHz

6. **Upload**

---

## 🌐 WiFi Connection

### Auto-Connect (Default)
1. Robot automatically connects to saved WiFi
2. If no saved WiFi, creates AP "SCARA-Robot"

### Connect to AP
1. Connect phone/computer to WiFi "SCARA-Robot"
2. Open browser to 192.168.4.1
3. Configure your home WiFi

### Access
- **IP Address:** Check Serial Monitor
- **mDNS:** http://scara.local/

---

## 🎮 Web Interface

Open browser to ESP32's IP address:

### Features
- 📍 Real-time robot visualization
- 🎯 Position control (X, Y input)
- ✏️ Pen up/down control
- ⚡ Speed slider (5-50 mm/s)
- 📝 G-code terminal
- 🔧 Calibration offsets
- ⏹️ Emergency stop

---

## 📡 API Endpoints

| Endpoint | Method | Description | Example |
|----------|--------|-------------|---------|
| `/` | GET | Web UI | - |
| `/status` | GET | Robot status | `{"x":0,"y":100,"busy":false}` |
| `/move` | POST | Move to position | `{"x":20,"y":100}` |
| `/pen` | POST | Pen control | `{"up":true}` or `{"down":true}` |
| `/speed` | POST | Set speed | `{"speed":20}` |
| `/gcode` | POST | Send G-code | `?gcode=G1 X20 Y100 F20` |
| `/home` | POST | Return home | - |
| `/assembly` | POST | Assembly position | - |
| `/estop` | POST | Emergency stop | - |
| `/cal` | GET/POST | Calibration | `{"left":0,"right":0}` |
| `/restart` | POST | Restart controller | - |
| `/info` | GET | System info | - |

### curl Examples

```bash
# Get status
curl http://192.168.1.100/status

# Move to position
curl -X POST http://192.168.1.100/move \
  -H "Content-Type: application/json" \
  -d '{"x": 20, "y": 100}'

# Pen down
curl -X POST http://192.168.1.100/pen \
  -H "Content-Type: application/json" \
  -d '{"down": true}'

# Home
curl -X POST http://192.168.1.100/home

# E-Stop
curl -X POST http://192.168.1.100/estop
```

---

## 📝 G-Code Commands

| Command | Description |
|---------|-------------|
| `G1 X Y F` | Linear move to (X, Y) at speed F |
| `G0 X Y` | Rapid move to (X, Y) |
| `G28` | Home all axes |
| `M3` or `M03` | Pen down (spindle on) |
| `M5` or `M05` | Pen up (spindle off) |
| `M999` | Restart controller |

### Example G-Code

```
; Draw a square
M3        ; Pen down
G1 X20 Y100 F20   ; Move to corner 1
G1 X20 Y150 F20   ; Move to corner 2
G1 X-20 Y150 F20  ; Move to corner 3
G1 X-20 Y100 F20  ; Move to corner 4
M5        ; Pen up
```

---

## 🔧 Calibration

### Step 1: Assembly
1. Upload firmware
2. Click "Assembly" button to move arms to easy position
3. Attach arms to motors

### Step 2: Initial Test
1. Home robot
2. Move to center position (0, 100)
3. Verify pen is at correct position

### Step 3: Adjust Offsets
1. If pen is off, adjust calibration:
   - Left offset: shifts left motor
   - Right offset: shifts right motor
2. Save calibration

### Calibration API
```bash
# Get current calibration
curl http://192.168.1.100/cal

# Set calibration
curl -X POST http://192.168.1.100/cal \
  -H "Content-Type: application/json" \
  -d '{"left": 100, "right": -50}'
```

---

## 🐛 Troubleshooting

### Robot not moving?
- Check power supply (5V, 2A+)
- Verify all wire connections
- Check Serial Monitor for errors

### Can't connect to WiFi?
1. Press and hold BOOT
2. Press RST
3. Release BOOT
4. Robot creates AP "SCARA-Robot"

### Web UI not loading?
- Check IP in Serial Monitor
- Try different browser
- Check firewall settings

### Motors getting hot?
- Normal for 28BYJ-48
- Reduce speed if too hot

---

## 📁 Project Structure

```
esp32-scara-robot/
├── src/
│   └── main.cpp              # Main + Web UI
├── lib/
│   ├── StepperMotor/         # Stepper motor driver
│   ├── InverseKinematics/    # 5-bar SCARA IK
│   └── RobotController/      # Robot control logic
├── include/
│   ├── config.h             # Configuration + pins
│   └── types.h              # Data structures
├── web/
│   ├── src/index.html       # Web UI source
│   ├── css/styles.css       # Styles
│   └── js/app.js            # JavaScript
├── Arduino-IDE/
│   └── esp32_scara_robot/   # Arduino IDE sketch
├── platformio.ini           # PlatformIO config
├── prebuild.py              # Web UI build script
└── README.md                # This file
```

---

## 📜 License

MIT License - See LICENSE file

---

## 🙏 Credits

- Based on [ESP32-Drawing-Robot](https://github.com/MatixYo/ESP32-Drawing-Robot) by MatixYo
- Modified for stepper motors (28BYJ-48) instead of servos
- No extra hardware required

---

**Version:** 1.0.0  
**Last Updated:** 2024