// ============================================================================
// ESP32-C3 SCARA ROBOT - MINIMAL DEBUG VERSION v2
// ============================================================================
// This version has MINIMAL features to test if ESP32-C3 is working
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>

// ============================================================================
// CONFIG - SIMPLE PINS
// ============================================================================

#define LEFT_IN1  0
#define LEFT_IN2  1
#define LEFT_IN3  2
#define LEFT_IN4  3

#define RIGHT_IN1 4
#define RIGHT_IN2 5
#define RIGHT_IN3 6
#define RIGHT_IN4 7

#define LIFT_IN1  8
#define LIFT_IN2  9
#define LIFT_IN3  10
#define LIFT_IN4  18

// Robot Geometry
const float D = 50.0;
const float L1 = 70.0;
const float L2 = 100.0;

const float STEPS_PER_DEGREE = (4096.0 * 64.0) / 360.0;

// Step sequence
const uint8_t STEP_SEQ[8] = {
    0b0001, 0b0011, 0b0010, 0b0110,
    0b0100, 0b1100, 0b1000, 0b1001
};

// ============================================================================
// STEPPER MOTOR
// ============================================================================

struct StepperMotor {
    int in1, in2, in3, in4;
    long position = 0;
    long target = 0;
    int seqIndex = 0;
    bool enabled = false;
    uint32_t speed = 500;
    uint32_t lastStep = 0;
    uint32_t interval = 2000;
};

StepperMotor leftMotor, rightMotor, liftMotor;

// ============================================================================
// FUNCTIONS
// ============================================================================

void writeStep(StepperMotor* m, int idx) {
    uint8_t p = STEP_SEQ[idx & 0x07];
    digitalWrite(m->in1, (p & 0b0001) ? HIGH : LOW);
    digitalWrite(m->in2, (p & 0b0010) ? HIGH : LOW);
    digitalWrite(m->in3, (p & 0b0100) ? HIGH : LOW);
    digitalWrite(m->in4, (p & 0b1000) ? HIGH : LOW);
}

void initMotor(StepperMotor* m, int in1, int in2, int in3, int in4) {
    m->in1 = in1;
    m->in2 = in2;
    m->in3 = in3;
    m->in4 = in4;
    
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    pinMode(in3, OUTPUT);
    pinMode(in4, OUTPUT);
    
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    digitalWrite(in3, LOW);
    digitalWrite(in4, LOW);
    
    m->enabled = true;
}

void stepMotor(StepperMotor* m, bool direction) {
    if (!m->enabled) return;
    
    if (direction) {
        m->seqIndex = (m->seqIndex + 1) & 0x07;
        m->position++;
    } else {
        m->seqIndex = (m->seqIndex - 1) & 0x07;
        m->position--;
    }
    
    writeStep(m, m->seqIndex);
}

void updateMotors() {
    uint32_t now = micros();
    
    if (now - leftMotor.lastStep >= leftMotor.interval && leftMotor.position != leftMotor.target) {
        stepMotor(&leftMotor, leftMotor.position < leftMotor.target);
        leftMotor.lastStep = now;
    }
    
    if (now - rightMotor.lastStep >= rightMotor.interval && rightMotor.position != rightMotor.target) {
        stepMotor(&rightMotor, rightMotor.position < rightMotor.target);
        rightMotor.lastStep = now;
    }
}

void moveToAngle(float leftAngle, float rightAngle) {
    leftMotor.target = (long)(leftAngle * STEPS_PER_DEGREE);
    rightMotor.target = (long)(rightAngle * STEPS_PER_DEGREE);
    
    while (leftMotor.position != leftMotor.target || rightMotor.position != rightMotor.target) {
        updateMotors();
        delayMicroseconds(100);
    }
}

void allMotorsOff() {
    digitalWrite(leftMotor.in1, LOW);
    digitalWrite(leftMotor.in2, LOW);
    digitalWrite(leftMotor.in3, LOW);
    digitalWrite(leftMotor.in4, LOW);
    
    digitalWrite(rightMotor.in1, LOW);
    digitalWrite(rightMotor.in2, LOW);
    digitalWrite(rightMotor.in3, LOW);
    digitalWrite(rightMotor.in4, LOW);
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    delay(1000);
    
    Serial.begin(115200);
    delay(500);
    
    Serial.println();
    Serial.println("===========================================");
    Serial.println("  ESP32-C3 SCARA ROBOT - DEBUG v2");
    Serial.println("===========================================");
    
    Serial.print("Chip: ");
    Serial.println(ESP.getChipModel());
    Serial.print("Free Heap: ");
    Serial.println(ESP.getFreeHeap());
    
    Serial.println();
    Serial.println("Initializing motors...");
    
    initMotor(&leftMotor, LEFT_IN1, LEFT_IN2, LEFT_IN3, LEFT_IN4);
    initMotor(&rightMotor, RIGHT_IN1, RIGHT_IN2, RIGHT_IN3, RIGHT_IN4);
    initMotor(&liftMotor, LIFT_IN1, LIFT_IN2, LIFT_IN3, LIFT_IN4);
    
    Serial.println("Motors initialized");
    Serial.println();
    Serial.println("Testing motors...");
    
    // Test left
    Serial.print("Testing LEFT motor... ");
    for (int i = 0; i < 100; i++) {
        stepMotor(&leftMotor, true);
        delay(2);
    }
    Serial.println("OK");
    
    // Test right
    Serial.print("Testing RIGHT motor... ");
    for (int i = 0; i < 100; i++) {
        stepMotor(&rightMotor, true);
        delay(2);
    }
    Serial.println("OK");
    
    Serial.println();
    Serial.println("All motors tested!");
    Serial.println();
    Serial.println("Starting WiFi...");
    
    // Create AP
    WiFi.softAP("SCARA-Robot");
    
    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());
    
    Serial.println();
    Serial.println("===========================================");
    Serial.println("  SCARA Robot Ready!");
    Serial.println("===========================================");
}

void loop() {
    updateMotors();
    
    // Status every 5 seconds
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 5000) {
        Serial.printf("L=%ld R=%ld | Heap=%d\n", 
            leftMotor.position, 
            rightMotor.position,
            ESP.getFreeHeap()
        );
        lastPrint = millis();
    }
    
    // Blink LED
    digitalWrite(LED_BUILTIN, (millis() / 1000) % 2 ? HIGH : LOW);
}