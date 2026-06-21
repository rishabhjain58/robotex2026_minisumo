#include <Wire.h>
#include <VL53L0X.h>

// ==========================================
// PIN DEFINITIONS 
// ==========================================

// --- TB6612FNG Motor Driver Pins ---
#define STBY_PIN 27
#define PWMA_PIN 13 // Left Motor Speed
#define AIN1_PIN 14 // Left Motor Direction 1
#define AIN2_PIN 12 // Left Motor Direction 2
#define PWMB_PIN 33 // Right Motor Speed
#define BIN1_PIN 26 // Right Motor Direction 1
#define BIN2_PIN 25 // Right Motor Direction 2

// --- QTR-8A Line Sensor Pins (Analog) ---
#define QTR_LEFT_PIN 34
#define QTR_RIGHT_PIN 35

// --- DIP Switch Pins ---
#define DIP1_PIN 5
#define DIP2_PIN 18
#define DIP3_PIN 19

// ==========================================
// THRESHOLDS & SETTINGS
// ==========================================

// ToF Multiplexer Channels (0 to 7)
#define MUX_FRONT_LEFT 4
#define MUX_FRONT_RIGHT 5
#define MUX_SIDE_LEFT 6
#define MUX_SIDE_RIGHT 7

// Attack Distances (in millimeters)
#define FRONT_RANGE_MM 650 // 65 cm
#define SIDE_RANGE_MM 200  // 20 cm

// Line Sensor Threshold (ESP32 ADC is 12-bit: 0 to 4095)
#define WHITE_LINE_THRESHOLD 1500 

#define MOTOR_SPEED_FAST 255
#define MOTOR_SPEED_SEARCH 150

// ==========================================
// OBJECTS
// ==========================================

VL53L0X tofFrontLeft;
VL53L0X tofFrontRight;
VL53L0X tofSideLeft;
VL53L0X tofSideRight;

// ==========================================
// MULTIPLEXER HELPER FUNCTION
// ==========================================
void tcaSelect(uint8_t i) {
  if (i > 7) return;
  Wire.beginTransmission(0x70); 
  Wire.write(1 << i);
  Wire.endTransmission();
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  Wire.begin(); 
  
  // Give the multiplexer and sensors 100ms to power up and stabilize
  delay(100); 

  // Motor Pins Setup
  pinMode(STBY_PIN, OUTPUT);
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(PWMB_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);
  digitalWrite(STBY_PIN, HIGH); // Enable motor driver

  // DIP Switch Setup 
  pinMode(DIP1_PIN, INPUT_PULLUP);
  pinMode(DIP2_PIN, INPUT_PULLUP);
  pinMode(DIP3_PIN, INPUT_PULLUP);

  // Initialize ToF Sensors through MUX
  tcaSelect(MUX_FRONT_LEFT);
  tofFrontLeft.setTimeout(500);
  if(!tofFrontLeft.init()) { 
    Serial.println("Failed to boot Front Left ToF"); 
  } else {
    tofFrontLeft.setMeasurementTimingBudget(20000); 
  }
  
  tcaSelect(MUX_FRONT_RIGHT);
  tofFrontRight.setTimeout(500);
  if(!tofFrontRight.init()) { 
    Serial.println("Failed to boot Front Right ToF"); 
  } else {
    tofFrontRight.setMeasurementTimingBudget(20000);
  }
  
  tcaSelect(MUX_SIDE_LEFT);
  tofSideLeft.setTimeout(500);
  if(!tofSideLeft.init()) { 
    Serial.println("Failed to boot Side Left ToF"); 
  } else {
    tofSideLeft.setMeasurementTimingBudget(20000);
  }
  
  tcaSelect(MUX_SIDE_RIGHT);
  tofSideRight.setTimeout(500);
  if(!tofSideRight.init()) { 
    Serial.println("Failed to boot Side Right ToF"); 
  } else {
    tofSideRight.setMeasurementTimingBudget(20000);
  }

  // MANDATORY 5-SECOND DELAY 
  Serial.println("POWER ON - Waiting 5 seconds...");
  delay(5000);
  Serial.println("MATCH START!");
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  // 1. Check DIP Switch 1
  if (digitalRead(DIP1_PIN) == HIGH) {
    stopMotors(); 
    return;
  }

  // 2. Read Line Sensors 
  int lineLeft = analogRead(QTR_LEFT_PIN);
  int lineRight = analogRead(QTR_RIGHT_PIN);

  if (lineLeft < WHITE_LINE_THRESHOLD || lineRight < WHITE_LINE_THRESHOLD) {
    evadeBorder(lineLeft, lineRight);
    return; 
  }

  // 3. Read ToF Sensors 
  tcaSelect(MUX_FRONT_LEFT);
  uint16_t distFL = tofFrontLeft.readRangeSingleMillimeters();
  if (tofFrontLeft.timeoutOccurred()) { distFL = 8190; }
  
  tcaSelect(MUX_FRONT_RIGHT);
  uint16_t distFR = tofFrontRight.readRangeSingleMillimeters();
  if (tofFrontRight.timeoutOccurred()) { distFR = 8190; }
  
  tcaSelect(MUX_SIDE_LEFT);
  uint16_t distSL = tofSideLeft.readRangeSingleMillimeters();
  if (tofSideLeft.timeoutOccurred()) { distSL = 8190; }
  
  tcaSelect(MUX_SIDE_RIGHT);
  uint16_t distSR = tofSideRight.readRangeSingleMillimeters();
  if (tofSideRight.timeoutOccurred()) { distSR = 8190; }

  // 4. Attack/Targeting Logic
  if (distFL <= FRONT_RANGE_MM || distFR <= FRONT_RANGE_MM) {
    driveForward(MOTOR_SPEED_FAST);
  } 
  else if (distSL <= SIDE_RANGE_MM) {
    spinLeft(MOTOR_SPEED_FAST);
  }
  else if (distSR <= SIDE_RANGE_MM) {
    spinRight(MOTOR_SPEED_FAST);
  }
  else {
    spinRight(MOTOR_SPEED_SEARCH); 
  }
}

// ==========================================
// MOVEMENT FUNCTIONS
// ==========================================

void evadeBorder(int leftVal, int rightVal) {
  driveBackward(MOTOR_SPEED_FAST);
  delay(300); 

  if (leftVal < WHITE_LINE_THRESHOLD && rightVal >= WHITE_LINE_THRESHOLD) {
    spinRight(MOTOR_SPEED_FAST);
  } else if (rightVal < WHITE_LINE_THRESHOLD && leftVal >= WHITE_LINE_THRESHOLD) {
    spinLeft(MOTOR_SPEED_FAST);
  } else {
    spinRight(MOTOR_SPEED_FAST); 
  }
  delay(400); 
}

void driveForward(int speed) {
  digitalWrite(AIN1_PIN, HIGH); digitalWrite(AIN2_PIN, LOW);
  digitalWrite(BIN1_PIN, HIGH); digitalWrite(BIN2_PIN, LOW);
  analogWrite(PWMA_PIN, speed); analogWrite(PWMB_PIN, speed);
}

void driveBackward(int speed) {
  digitalWrite(AIN1_PIN, LOW); digitalWrite(AIN2_PIN, HIGH);
  digitalWrite(BIN1_PIN, LOW); digitalWrite(BIN2_PIN, HIGH);
  analogWrite(PWMA_PIN, speed); analogWrite(PWMB_PIN, speed);
}

void spinLeft(int speed) {
  digitalWrite(AIN1_PIN, LOW); digitalWrite(AIN2_PIN, HIGH); 
  digitalWrite(BIN1_PIN, HIGH); digitalWrite(BIN2_PIN, LOW); 
  analogWrite(PWMA_PIN, speed); analogWrite(PWMB_PIN, speed);
}

void spinRight(int speed) {
  digitalWrite(AIN1_PIN, HIGH); digitalWrite(AIN2_PIN, LOW); 
  digitalWrite(BIN1_PIN, LOW); digitalWrite(BIN2_PIN, HIGH); 
  analogWrite(PWMA_PIN, speed); analogWrite(PWMB_PIN, speed);
}

void stopMotors() {
  digitalWrite(AIN1_PIN, LOW); digitalWrite(AIN2_PIN, LOW);
  digitalWrite(BIN1_PIN, LOW); digitalWrite(BIN2_PIN, LOW);
  analogWrite(PWMA_PIN, 0); analogWrite(PWMB_PIN, 0);
}
