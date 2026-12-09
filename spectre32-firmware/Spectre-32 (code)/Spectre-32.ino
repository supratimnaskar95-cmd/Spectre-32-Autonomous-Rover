#include <ESP32Servo.h>

// ===== TB6612FNG MOTOR DRIVER PINS =====
#define PWMA 33
#define AIN1 26
#define AIN2 27
#define BIN1 14
#define BIN2 25
#define PWMB 32

// ===== HC-SR04 PINS =====
#define TRIG_PIN 13
#define ECHO_PIN 18

// ===== SG90 SERVO =====
#define SERVO_PIN 23
Servo scanServo;

extern bool mpuAvailable;
extern float currentHeading;
bool readTiltAngles(float &roll, float &pitch);

const float ROLL_LIMIT = 25.0f;
const float PITCH_LIMIT = 30.0f;
const float SAFE_TILT_ANGLE = 10.0f;
const int RECOVERY_SPEED = 100;
extern unsigned long lastHeadingTime;
extern unsigned long lastHeadingCheckTime;

float getGyroZ();
void updateHeading();
void initMPU6050();

void initGPS();
void feedGPS();
bool isGoalReached();
void updateGPSNavigation(float frontDist);
void addWorldHeading(float deltaDeg);
void initWebControl();
void handleWebControl();
bool isAutoMode();
bool isAIOnlyMode();
int getSelectedSpeed();
void runAIOnlyStep(float frontDist);



// ===== SPEED SETTINGS =====
const int LOW_SPEED    = 110;
const int MEDIUM_SPEED = 160;
const int MAX_SPEED    = 200;
const int TURN_SPEED   = 160;

const float TRIM_FACTOR = 1.05f;

// ===== DISTANCE SETTINGS =====
const float STOP_DISTANCE  = 18.0f;
const float SLOW_DISTANCE  = 32.0f;
const float CENTER_CLEAR_DISTANCE = 40.0f;
const float SIDE_CLEAR_DISTANCE = 90.0f;

// ===== SERVO ANGLES =====
const int CENTER_ANGLE = 90;
const int LEFT_ANGLE   = 150;
const int RIGHT_ANGLE  = 30;

// ===== BACKUP TURN TIMES =====
const unsigned long TURN_90_MS  = 630;
const unsigned long TURN_180_MS = 1070;

// ===== NO-ECHO SAFETY =====
int noEchoStreak = 0;
int noEchoMoveCount = 0;

const int NO_ECHO_CONFIRM = 3;
const int MAX_OPEN_PULSES = 10;
const int OPEN_FIELD_SPEED = 100;

// ===== STUCK TRACKER =====
float stuckRefDistance = -1.0f;
unsigned long stuckStartTime = 0;

int currentSpeed = MEDIUM_SPEED;

// =================================================
// MOTOR CONTROL
// =================================================

void setMotorA(int speedValue, bool forward) {
  digitalWrite(AIN1, forward ? HIGH : LOW);
  digitalWrite(AIN2, forward ? LOW : HIGH);
  analogWrite(PWMA, constrain(speedValue, 0, 255));
}

void setMotorB(int speedValue, bool forward) {
  digitalWrite(BIN1, forward ? HIGH : LOW);
  digitalWrite(BIN2, forward ? LOW : HIGH);
  analogWrite(PWMB, constrain(speedValue, 0, 255));
}

void stopCar() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void forwardCar(int speedValue) {
  int rightSpeed = constrain((int)(speedValue * TRIM_FACTOR + 0.5f), 0, 255);
  setMotorA(rightSpeed, true);
  setMotorB(speedValue, true);
}

void backwardCar(int speedValue) {
  int rightSpeed = constrain((int)(speedValue * TRIM_FACTOR + 0.5f), 0, 255);
  setMotorA(rightSpeed, false);
  setMotorB(speedValue, false);
}

void turnRight(int speedValue) {
  setMotorA(speedValue, false);
  setMotorB(speedValue, true);
}

void turnLeft(int speedValue) {
  setMotorA(speedValue, true);
  setMotorB(speedValue, false);
}

// =================================================
// ULTRASONIC SENSOR
// =================================================

float singlePing() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (duration == 0) return -1.0f;

  float dist = (duration * 0.0343f) / 2.0f;
  if (dist < 2.0f || dist > 350.0f) return -1.0f;
  return dist;
}

float stableDistanceCM() {
  float readings[5];
  int count = 0;

  for (int i = 0; i < 5; i++) {
    float d = singlePing();
    if (d > 0.0f) {
      readings[count++] = d;
    }
    delay(25);
  }

  if (count < 3) return -1.0f;

  for (int i = 0; i < count - 1; i++) {
    for (int j = i + 1; j < count; j++) {
      if (readings[i] > readings[j]) {
        float temp = readings[i];
        readings[i] = readings[j];
        readings[j] = temp;
      }
    }
  }

  return readings[count / 2];
}

// =================================================
// SERVO & SCANNING
// =================================================


float lookAt(int angle) {
  scanServo.write(angle);
  delay(300);  // Servo-কে ঘোরার সময় দাও
  return stableDistanceCM();
}

float lookForward() {
  return lookAt(CENTER_ANGLE);
}

// Servo দিয়ে সামনে, ডানে ও বাঁয়ে রাস্তা স্ক্যান

float scanSurroundings() {
  stopCar();

  Serial.println("Servo: CENTER");
  lookAt(CENTER_ANGLE);

  Serial.println("Servo: RIGHT");
  lookAt(RIGHT_ANGLE);

  Serial.println("Servo: LEFT");
  lookAt(LEFT_ANGLE);

  Serial.println("Servo: CENTER");
  return lookAt(CENTER_ANGLE);
}



// =================================================
// SMART TURNS (GYRO / BACKUP)
// =================================================

bool pivotTurnRightSmart(float targetAngle, unsigned long backupTime) {
  stopCar();
  delay(100);

  if (mpuAvailable) {
    float turnedAngle = 0.0f;
    unsigned long lastTime = micros();
    unsigned long startTime = millis();

    turnRight(TURN_SPEED);

    while (turnedAngle < targetAngle - 2.5f) {
      unsigned long now = micros();
      float dt = (now - lastTime) / 1000000.0f;
      lastTime = now;

      float gz = getGyroZ();
      if (!mpuAvailable) {
        stopCar();
        return false;
      }

      turnedAngle += fabsf(gz) * dt;

      if (millis() - startTime > 3500) {
        stopCar();
        return false;
      }
      delay(2);
    }
  } else {
    turnRight(TURN_SPEED);
    delay(backupTime);
  }

  stopCar();
  delay(200);
   
  addWorldHeading(targetAngle);
  currentHeading = 0.0f;
  lastHeadingTime = micros();
  return true;
}

bool pivotTurnLeftSmart(float targetAngle, unsigned long backupTime) {
  stopCar();
  delay(100);

  if (mpuAvailable) {
    float turnedAngle = 0.0f;
    unsigned long lastTime = micros();
    unsigned long startTime = millis();

    turnLeft(TURN_SPEED);

    while (turnedAngle < targetAngle - 2.5f) {
      unsigned long now = micros();
      float dt = (now - lastTime) / 1000000.0f;
      lastTime = now;

      float gz = getGyroZ();
      if (!mpuAvailable) {
        stopCar();
        return false;
      }

      turnedAngle += fabsf(gz) * dt;

      if (millis() - startTime > 4000) {
        stopCar();
        return false;
      }
      delay(2);
    }
  } else {
    turnLeft(TURN_SPEED);
    delay(backupTime);
  }

  stopCar();
  delay(200);
   
  addWorldHeading(-targetAngle);
  currentHeading = 0.0f;
  lastHeadingTime = micros();
  return true;
}

// 10 degreee left right correction //


 /*const float HEADING_LIMIT = 15.0f;
const float HEADING_TARGET_RANGE = 2.5f;
const int CORRECTION_SPEED = 100;
const int CORRECTION_PULSE_MS = 150;

void correctHeadingIfNeeded() {
  if (!mpuAvailable) return;

  if (currentHeading > HEADING_TARGET_RANGE) {
    Serial.println("Heading drift RIGHT: correcting LEFT");
    turnLeft(CORRECTION_SPEED);
    delay(CORRECTION_PULSE_MS);
    stopCar();
  }
  else if (currentHeading < -HEADING_TARGET_RANGE) {
    Serial.println("Heading drift LEFT: correcting RIGHT");
    turnRight(CORRECTION_SPEED);
    delay(CORRECTION_PULSE_MS);
    stopCar();
  }
}  */
 
 // Roll 25   and   Pitch 30 // 

 bool isTilted() {
  int bad = 0;

  for (int i = 0; i < 5; i++) {
    float r, p;

    if (!readTiltAngles(r, p)) {
      return false;
    }

    if (fabsf(r) >= ROLL_LIMIT ||
        fabsf(p) >= PITCH_LIMIT) {
      bad++;
    }    

    delay(5);
  }

  return bad >= 4;
}

 
bool recoverFromTilt() {
  stopCar();
  Serial.println("TILT DANGER!");

  unsigned long start = millis();

  // Continuously reverse and check Roll/Pitch for 5 seconds
  while (millis() - start < 5000UL) {
    float roll, pitch;

    if (!readTiltAngles(roll, pitch)) {
      stopCar();
      Serial.println("MPU6050 ERROR!");
      return false;
    }

    // Both angles must be below 10 degrees
    if (fabsf(roll) < SAFE_TILT_ANGLE &&
        fabsf(pitch) < SAFE_TILT_ANGLE) {
      stopCar();
      delay(200);

      if (!pivotTurnRightSmart(90.0f, TURN_90_MS)) {
        stopCar();
        return false;
      }

      currentSpeed = 110;
      forwardCar(currentSpeed);
      return true;
    }

    // Keep reversing without stopping between movements
    backwardCar(100);
    delay(10);
  }

  // 5 seconds elapsed without reaching the safe angle
  stopCar();
  Serial.println("Fallback: LEFT 180");

  if (!pivotTurnLeftSmart(180.0f, TURN_180_MS)) {
    stopCar();
    return false;
  }
  

  currentSpeed = 110;
  forwardCar(currentSpeed);
  return true;
}


// =================================================
// OBSTACLE AVOIDANCE (আপনার নতুন নিয়ম অনুযায়ী আপডেট করা)
// =================================================

void avoidObstacle() {
  stopCar();
  delay(150);

  // ১. সামনে বাধা পেলে কিছুটা পেছনে আসা (৪০০ মিলিছেকেন্ড)
  backwardCar(MEDIUM_SPEED);
  delay(300);
  stopCar();
  delay(150);

  // সামনে বাধা পেলে ডান ও বাঁ দিক স্ক্যান
Serial.println("Scanning surroundings...");

float centerDist = lookAt(CENTER_ANGLE);
float rightDist  = lookAt(RIGHT_ANGLE);
float leftDist   = lookAt(LEFT_ANGLE);

Serial.printf("Center: %.1f cm | Right: %.1f cm | Left: %.1f cm\n",
              centerDist, rightDist, leftDist);

scanServo.write(CENTER_ANGLE);
delay(100);


  // ===== NEW: SELECT MOST CLEAR DIRECTION =====

  // Invalid readings are treated as zero
  if (centerDist < 0) centerDist = 0;
  if (rightDist < 0) rightDist = 0;
  if (leftDist < 0) leftDist = 0;

  // ===== CENTER PRIORITY DIRECTION SELECTION =====

bool pathSelected = false;

if (centerDist >= CENTER_CLEAR_DISTANCE) {

  Serial.println("CENTER - 40cm clear. Moving straight");
  forwardCar(currentSpeed);
  pathSelected = true;

}

else if (rightDist >= SIDE_CLEAR_DISTANCE) {

  Serial.println("RIGHT - 60cm clear. Turning 60 degrees");

  if (!pivotTurnRightSmart(60.0f, 420UL)) {
    stopCar();
    return;
  }

  pathSelected = true;

}

else if (leftDist >= SIDE_CLEAR_DISTANCE) {

  Serial.println("LEFT - 60cm clear. Turning 60 degrees");

  if (!pivotTurnLeftSmart(60.0f, 420UL)) {
    stopCar();
    return;
  }

  pathSelected = true;

}

if (pathSelected) {

  currentHeading = 0.0f;
  lastHeadingTime = micros();
  lastHeadingCheckTime = millis();
  stuckStartTime = millis();
  stuckRefDistance = -1.0f;

  return;
}

Serial.println("No direction has required clearance.");
Serial.println("Continuing original fallback logic.");


 // new logic end

  // ধাপ ১: ডান দিকে ৯০° ঘোরা
  Serial.println("Action: Turning 90 deg RIGHT...");
  if (!pivotTurnRightSmart(90.0, TURN_90_MS)) {
    stopCar();
    return;
  }
  delay(150);

  // ঘোরার পর সামনের রাস্তা কমপক্ষে ৪০ সেমি ফাঁকা আছে কি না মাপা
  float frontDist = scanSurroundings();
  Serial.print("Front distance after Right turn: ");
  Serial.print(frontDist);
  Serial.println(" cm");

  if (frontDist >= CENTER_CLEAR_DISTANCE) {
    Serial.println("Path clear (>= 40cm) on the RIGHT! Advancing.");
    currentHeading = 0.0;
    lastHeadingTime = micros();
    lastHeadingCheckTime = millis();
    stuckStartTime = millis();
    stuckRefDistance = frontDist;
    return;
  }

  // ধাপ ২: ডানে ৪০ সেমি ফাঁকা না পেলে সোজা ১৮০° বাঁয়ে উল্টে যাওয়া
  Serial.println("Right blocked (< 40cm)! Flipping 180 deg LEFT...");
  if (!pivotTurnLeftSmart(180.0, TURN_180_MS)) {
    stopCar();
    return;
  }
  delay(150);

  scanSurroundings();
  frontDist = lookForward();
  Serial.print("Front distance after 180 deg Left flip: ");
  Serial.print(frontDist);
  Serial.println(" cm");

   if (frontDist >= CENTER_CLEAR_DISTANCE) {
    Serial.println("Path clear (>= 40cm) after 180 flip! Advancing.");
    currentHeading = 0.0;
    lastHeadingTime = micros();
    lastHeadingCheckTime = millis();
    stuckStartTime = millis();
    stuckRefDistance = frontDist;
    return;
  }

  // ধাপ ৩: সেখানেও ৪০ সেমি না পেলে আরও ৯০° বাঁয়ে ঘুরে চেক করা
  Serial.println("Still blocked! Turning another 90 deg LEFT...");
  if (!pivotTurnLeftSmart(90.0, TURN_90_MS)) {
    stopCar();
    return;
  }
  delay(150);
  frontDist = scanSurroundings();
  Serial.print("Front distance after final Left turn: ");
  Serial.print(frontDist);
  Serial.println(" cm");

  if (frontDist >= CENTER_CLEAR_DISTANCE) {
    Serial.println("Path clear (>= 40cm)! Escaping dead end.");
    currentHeading = 0.0;
    lastHeadingTime = micros();
    lastHeadingCheckTime = millis();
    stuckStartTime = millis();
    stuckRefDistance = frontDist;
    return;
  }

  // চারপাশেই ৪০ সেমি বা তার বেশি ফাঁকা জায়গা না পেলে গাড়ি নিরাপদভাবে থেমে যাবে
  Serial.println("WARNING: No path has >= 40cm clearance! Safe Stop.");
  stopCar();
}

// =================================================
// NO-ECHO HANDLING
// =================================================


void handleNoEcho() {
  noEchoStreak++;

  Serial.print("No Echo streak: ");
  Serial.println(noEchoStreak);

  if (noEchoStreak < 2) {
    stopCar();
    delay(60);
    return;
  }

  Serial.println("No Echo: Assume open road");
  forwardCar(MEDIUM_SPEED);
}


// =================================================
// SETUP
// =================================================

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2400);
  scanServo.write(CENTER_ANGLE);

  stopCar();
 
 initMPU6050();
 initGPS();
 initWebControl();
  stuckStartTime = millis();

  Serial.println("=== Spectre-32 Rover Ready to Deploy! ===");
  delay(1000);
}


// =================================================
// MAIN LOOP
// =================================================

void loop() {
  
  feedGPS();
  handleWebControl();
if (!isAutoMode()) {
  delay(10);
  return;
}
if (isGoalReached()) {
  stopCar();
  delay(1000);
  return;
}

  

  float roll, pitch;

// ===== ROLL / PITCH TILT CHECK =====
if (mpuAvailable && isTilted()) {
  if (!recoverFromTilt()) {
    stopCar();
    delay(2000);
  }
  return;
}
  
  float distance = lookForward();

  Serial.print("Front distance: ");
  if (distance < 0.0f) {
    Serial.println("NO ECHO");
    handleNoEcho();
    return;
  }
  if (isAIOnlyMode()) {
  runAIOnlyStep(distance);
  if (isGoalReached()) return;
  forwardCar(getSelectedSpeed());
  delay(30);
  return;
}


  Serial.print(distance);
  Serial.println(" cm");

  noEchoStreak = 0;
  noEchoMoveCount = 0;

  // Stuck Detection
  if (stuckRefDistance >= 0.0f && fabsf(distance - stuckRefDistance) <= 3.0f) {
    if (millis() - stuckStartTime >= 3000) {
      Serial.println("Possible stuck condition detected.");
      stuckStartTime = millis();
      stuckRefDistance = distance;
      avoidObstacle();
      return;
    }
  } else {
    stuckRefDistance = distance;
    stuckStartTime = millis();
  }

  // Obstacle Check
  if (distance <= STOP_DISTANCE) {
    avoidObstacle();
    return;
  }

  // Speed Control
  if (distance <= SLOW_DISTANCE) {
    currentSpeed = LOW_SPEED;
  } else if (distance <= 50.0f) {
    currentSpeed = MEDIUM_SPEED;
  } else {
    currentSpeed = MAX_SPEED;
  }
  
 /* updateHeading();

if (mpuAvailable && fabsf(currentHeading) >= HEADING_LIMIT) {         
  correctHeadingIfNeeded();

  while (mpuAvailable &&
         fabsf(currentHeading) > 2.5f) {
    updateHeading();
    correctHeadingIfNeeded();
    delay(30);
  }

  stopCar(); 
} else {  */
  
 
 updateHeading();
 updateGPSNavigation(distance);
if (isGoalReached()) return;
forwardCar(min(currentSpeed, getSelectedSpeed()));
delay(30);
}

