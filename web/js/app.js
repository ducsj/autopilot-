/**
 * SCARA Robot Web Interface - Main JavaScript
 * ESP32-C3 SCARA Robot Controller
 */

// =====================================================================
// CONFIGURATION
// =====================================================================

const CONFIG = {
    apiBase: '',
    updateInterval: 500,
    animationDuration: 300
};

// =====================================================================
// STATE
// =====================================================================

const state = {
    connected: false,
    busy: false,
    position: { x: 0, y: 100 },
    angles: { left: 0, right: 0 },
    steps: { left: 0, right: 0 },
    penUp: true,
    speed: 20,
    state: 'idle'
};

// =====================================================================
// API FUNCTIONS
// =====================================================================

const api = {
    async get(endpoint) {
        try {
            const response = await fetch(CONFIG.apiBase + endpoint);
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            return await response.json();
        } catch (error) {
            console.error(`GET ${endpoint}:`, error);
            state.connected = false;
            updateConnectionStatus();
            return null;
        }
    },
    
    async post(endpoint, data = {}) {
        try {
            const response = await fetch(CONFIG.apiBase + endpoint, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(data)
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            return await response.text();
        } catch (error) {
            console.error(`POST ${endpoint}:`, error);
            state.connected = false;
            updateConnectionStatus();
            return null;
        }
    }
};

// =====================================================================
// LOGGING
// =====================================================================

const log = {
    container: null,
    
    init() {
        this.container = document.getElementById('logContainer');
    },
    
    add(message, type = 'info') {
        if (!this.container) return;
        
        const entry = document.createElement('div');
        entry.className = 'log-entry';
        
        const time = new Date().toLocaleTimeString();
        const typeClass = `log-${type}`;
        
        entry.innerHTML = `
            <span class="log-time">${time}</span>
            <span class="${typeClass}">${message}</span>
        `;
        
        this.container.appendChild(entry);
        this.container.scrollTop = this.container.scrollHeight;
        
        // Also log to console
        console.log(`[${type}] ${message}`);
    },
    
    clear() {
        if (!this.container) return;
        this.container.innerHTML = '';
        this.add('Log cleared', 'info');
    }
};

// =====================================================================
// UPDATE STATUS
// =====================================================================

async function updateStatus() {
    const data = await api.get('/status');
    if (!data) return;
    
    state.connected = true;
    state.busy = data.busy;
    state.position = { x: data.x, y: data.y };
    state.angles = { left: data.leftAngle, right: data.rightAngle };
    state.steps = { left: data.leftSteps, right: data.rightSteps };
    state.penUp = data.penUp;
    state.speed = data.speed;
    state.state = data.busy ? 'moving' : 'idle';
    
    updateConnectionStatus();
    updateUI();
    updateCanvas();
}

function updateConnectionStatus() {
    const indicator = document.getElementById('connectionStatus');
    if (indicator) {
        indicator.className = state.connected 
            ? 'connection-status connected' 
            : 'connection-status';
    }
}

function updateUI() {
    // Update coordinates
    if (document.getElementById('coordX')) {
        document.getElementById('coordX').textContent = state.position.x.toFixed(1);
    }
    if (document.getElementById('coordY')) {
        document.getElementById('coordY').textContent = state.position.y.toFixed(1);
    }
    
    // Update state
    const stateEl = document.getElementById('coordState');
    if (stateEl) {
        stateEl.textContent = state.busy ? 'Moving' : 'Idle';
        stateEl.className = state.busy ? 'busy' : 'idle';
    }
    
    // Update angles
    if (document.getElementById('leftAngle')) {
        document.getElementById('leftAngle').textContent = state.angles.left.toFixed(1) + '°';
    }
    if (document.getElementById('rightAngle')) {
        document.getElementById('rightAngle').textContent = state.angles.right.toFixed(1) + '°';
    }
    
    // Update steps
    if (document.getElementById('leftSteps')) {
        document.getElementById('leftSteps').textContent = state.steps.left;
    }
    if (document.getElementById('rightSteps')) {
        document.getElementById('rightSteps').textContent = state.steps.right;
    }
    
    // Update pen state
    if (document.getElementById('penState')) {
        document.getElementById('penState').textContent = state.penUp ? 'Raised' : 'Lowered';
    }
    
    // Update speed
    if (document.getElementById('currentSpeed')) {
        document.getElementById('currentSpeed').textContent = state.speed;
    }
    
    // Update progress bar
    const progress = document.getElementById('progressFill');
    if (progress) {
        progress.style.width = state.busy ? '50%' : '0%';
    }
    
    // Update move button
    const moveBtn = document.getElementById('moveBtnText');
    if (moveBtn) {
        moveBtn.textContent = state.busy ? '⏳ Moving...' : '▶ Move to Position';
    }
}

function updateCanvas() {
    drawRobot(state.position.x, state.position.y);
}

// =====================================================================
// ROBOT CONTROLS
// =====================================================================

async function moveTo() {
    if (state.busy) {
        log.add('Robot is already moving!', 'warning');
        return;
    }
    
    const x = parseFloat(document.getElementById('moveX')?.value || 0);
    const y = parseFloat(document.getElementById('moveY')?.value || 100);
    
    log.add(`Moving to X=${x}, Y=${y}...`, 'info');
    
    const result = await api.post('/move', { x, y });
    if (result === 'OK') {
        log.add(`Started movement to (${x}, ${y})`, 'success');
    }
}

async function home() {
    log.add('Homing robot...', 'info');
    
    const result = await api.post('/home', {});
    if (result === 'OK') {
        document.getElementById('moveX').value = '0';
        document.getElementById('moveY').value = '100';
        log.add('Homing complete', 'success');
    }
}

async function assembly() {
    log.add('Moving to assembly position...', 'info');
    
    const result = await api.post('/assembly', {});
    if (result === 'OK') {
        log.add('Assembly position reached', 'success');
    }
}

async function penUp() {
    log.add('Raising pen...', 'info');
    
    const result = await api.post('/pen', { up: true });
    if (result === 'OK') {
        log.add('Pen raised', 'success');
    }
}

async function penDown() {
    log.add('Lowering pen...', 'info');
    
    const result = await api.post('/pen', { down: true });
    if (result === 'OK') {
        log.add('Pen lowered', 'success');
    }
}

async function setSpeed() {
    const speed = parseInt(document.getElementById('speedSlider')?.value || 20);
    
    log.add(`Setting speed to ${speed} mm/s...`, 'info');
    
    const result = await api.post('/speed', { speed });
    if (result === 'OK') {
        log.add(`Speed set to ${speed} mm/s`, 'success');
    }
}

async function sendGcode() {
    const gcode = document.getElementById('gcodeInput')?.value.trim();
    if (!gcode) {
        log.add('Please enter G-code', 'warning');
        return;
    }
    
    log.add(`Sending G-code: ${gcode.substring(0, 50)}...`, 'info');
    
    const result = await api.post('/gcode', { gcode });
    if (result === 'OK') {
        document.getElementById('gcodeInput').value = '';
        log.add('G-code sent', 'success');
    }
}

async function saveCalibration() {
    const left = parseInt(document.getElementById('calLeft')?.value || 0);
    const right = parseInt(document.getElementById('calRight')?.value || 0);
    
    log.add(`Saving calibration: L=${left}, R=${right}...`, 'info');
    
    const result = await api.post('/calibration', { left, right });
    if (result === 'OK') {
        log.add('Calibration saved', 'success');
    }
}

async function resetCalibration() {
    document.getElementById('calLeft').value = '0';
    document.getElementById('calRight').value = '0';
    await saveCalibration();
}

async function estop() {
    if (!confirm('EMERGENCY STOP?\nThis will immediately stop all motors.')) {
        return;
    }
    
    log.add('EMERGENCY STOP!', 'error');
    
    await api.post('/estop', {});
    state.busy = false;
    updateUI();
}

async function restart() {
    if (!confirm('Restart the robot controller?')) {
        return;
    }
    
    log.add('Restarting...', 'warning');
    await api.post('/restart', {});
}

// =====================================================================
// CANVAS DRAWING
// =====================================================================

let canvasCtx = null;
let canvasSize = { w: 0, h: 0 };

function initCanvas() {
    const canvas = document.getElementById('robotCanvas');
    if (!canvas) return;
    
    canvasCtx = canvas.getContext('2d');
    resizeCanvas();
    
    window.addEventListener('resize', resizeCanvas);
}

function resizeCanvas() {
    const canvas = document.getElementById('robotCanvas');
    if (!canvas) return;
    
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    
    canvas.width = rect.width * dpr;
    canvas.height = rect.height * dpr;
    
    canvasSize = {
        w: rect.width,
        h: rect.height
    };
    
    canvasCtx.scale(dpr, dpr);
    
    updateCanvas();
}

function drawRobot(x, y) {
    if (!canvasCtx) return;
    
    const ctx = canvasCtx;
    const w = canvasSize.w;
    const h = canvasSize.h;
    
    // Clear
    ctx.fillStyle = '#0f0f23';
    ctx.fillRect(0, 0, w, h);
    
    // Draw grid
    drawGrid(ctx, w, h);
    
    // Calculate scale (200mm = canvas width)
    const scale = Math.min(w, h) / 200;
    const cx = w / 2;
    const cy = h / 2;
    
    // Motor positions
    const halfD = 25 * scale; // 50mm shoulder / 2
    const leftMotorX = cx - halfD;
    const rightMotorX = cx + halfD;
    const motorY = cy;
    
    // Pen position
    const penX = cx + x * scale;
    const penY = cy - y * scale;
    
    // Draw motors
    ctx.fillStyle = '#00d4ff';
    ctx.beginPath();
    ctx.arc(leftMotorX, motorY, 6, 0, Math.PI * 2);
    ctx.fill();
    
    ctx.fillStyle = '#7b68ee';
    ctx.beginPath();
    ctx.arc(rightMotorX, motorY, 6, 0, Math.PI * 2);
    ctx.fill();
    
    // Draw arms (simplified)
    ctx.strokeStyle = '#555';
    ctx.lineWidth = 3;
    ctx.lineCap = 'round';
    
    ctx.beginPath();
    ctx.moveTo(leftMotorX, motorY);
    ctx.lineTo(penX - 10, penY);
    ctx.stroke();
    
    ctx.beginPath();
    ctx.moveTo(rightMotorX, motorY);
    ctx.lineTo(penX + 10, penY);
    ctx.stroke();
    
    // Draw pen
    ctx.fillStyle = '#2ed573';
    ctx.beginPath();
    ctx.arc(penX, penY, 5, 0, Math.PI * 2);
    ctx.fill();
    
    // Draw pen line
    ctx.strokeStyle = '#2ed573';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(penX, penY);
    ctx.lineTo(penX, penY + 15);
    ctx.stroke();
    
    // Draw coordinates text
    ctx.fillStyle = '#888';
    ctx.font = '10px monospace';
    ctx.fillText(`X: ${x.toFixed(1)}mm`, 10, 20);
    ctx.fillText(`Y: ${y.toFixed(1)}mm`, 10, 35);
}

function drawGrid(ctx, w, h) {
    ctx.strokeStyle = '#222';
    ctx.lineWidth = 0.5;
    
    // Vertical lines
    for (let i = -80; i <= 80; i += 20) {
        const px = w / 2 + i * (Math.min(w, h) / 200);
        ctx.beginPath();
        ctx.moveTo(px, 0);
        ctx.lineTo(px, h);
        ctx.stroke();
    }
    
    // Horizontal lines
    for (let i = 0; i <= 160; i += 20) {
        const py = h / 2 - i * (Math.min(w, h) / 200);
        ctx.beginPath();
        ctx.moveTo(0, py);
        ctx.lineTo(w, py);
        ctx.stroke();
    }
}

// =====================================================================
// INITIALIZATION
// =====================================================================

function init() {
    log.init();
    initCanvas();
    
    // Start update loop
    updateStatus();
    setInterval(updateStatus, CONFIG.updateInterval);
    
    // Event listeners for speed slider
    const speedSlider = document.getElementById('speedSlider');
    const speedValue = document.getElementById('speedValue');
    if (speedSlider && speedValue) {
        speedSlider.addEventListener('input', function() {
            speedValue.textContent = this.value;
        });
    }
    
    // Initial canvas draw
    drawRobot(0, 100);
    
    log.add('Web interface initialized', 'success');
}

// Start when DOM is ready
if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
} else {
    init();
}