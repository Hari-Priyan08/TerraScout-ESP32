#include <ESP32Servo.h>

// ===== MOTOR PINS =====
#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14
#define ENA 32
#define ENB 33

// ===== FRONT HC-SR04 =====
#define TRIG_PIN 5
#define ECHO_PIN 18

// ===== SG90 =====
#define SERVO_PIN 23

// ===== SETTINGS =====
const int MOTOR_SPEED = 180;
const float OBSTACLE_CM = 25.0;

const int SERVO_CENTER = 90;
const int SERVO_RIGHT  = 30;
const int SERVO_LEFT   = 150;

const unsigned long TURN_TIME = 550;
const unsigned long REVERSE_TIME = 500;

// Dedicated motor PWM channels.
// ESP32 has channels 0-7 in group 0 and 8-15 in group 1.
const int RIGHT_PWM_CHANNEL = 0;
const int LEFT_PWM_CHANNEL  = 8;
const int PWM_FREQ = 1000;
const int PWM_BITS = 8;

Servo scanner;

enum State {
  DRIVE,
  SCAN_RIGHT,
  SCAN_LEFT,
  DECIDE,
  TURN,
  REVERSE_ESCAPE
};

State state = DRIVE;

float frontDistance = -1;
float rightDistance = -1;
float leftDistance = -1;

int turnDirection = 0; // +1 right, -1 left
unsigned long stateTime = 0;

// ------------------------------------------------------------
// ULTRASONIC
// ------------------------------------------------------------

float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) return -1;

  float cm = duration * 0.0343f / 2.0f;

  if (cm < 2 || cm > 400) return -1;

  return cm;
}

// ------------------------------------------------------------
// MOTOR PWM
// ------------------------------------------------------------

void setSpeed(int speedValue) {
  speedValue = constrain(speedValue, 0, 255);
  ledcWrite(ENA, speedValue);
  ledcWrite(ENB, speedValue);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  setSpeed(0);
  Serial.println("STOP");
}

// Confirmed forward polarity:
// Right side = LOW/HIGH
// Left side  = LOW/HIGH
void forward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  setSpeed(MOTOR_SPEED);
  Serial.println("FORWARD");
}

void reverseMotors() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  setSpeed(MOTOR_SPEED);
  Serial.println("REVERSE");
}

void turnRight() {
  // Right side reverse, left side forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  setSpeed(MOTOR_SPEED);
  Serial.println("TURN RIGHT");
}

void turnLeft() {
  // Right side forward, left side reverse
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  setSpeed(MOTOR_SPEED);
  Serial.println("TURN LEFT");
}

// ------------------------------------------------------------
// SERVO
// ------------------------------------------------------------

void centerServo() {
  scanner.write(SERVO_CENTER);
  delay(300);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("===== 4 MOTOR AUTO ROVER TEST =====");

  // Motor direction pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Motor enable pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Separate PWM channels for right/left enables.
  bool r = ledcAttachChannel(
    ENA, PWM_FREQ, PWM_BITS, RIGHT_PWM_CHANNEL
  );

  bool l = ledcAttachChannel(
    ENB, PWM_FREQ, PWM_BITS, LEFT_PWM_CHANNEL
  );

  Serial.print("Right PWM: ");
  Serial.println(r ? "OK" : "FAILED");

  Serial.print("Left PWM : ");
  Serial.println(l ? "OK" : "FAILED");

  stopMotors();

  // HC-SR04
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Servo
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  scanner.setPeriodHertz(50);

  int servoResult = scanner.attach(SERVO_PIN, 500, 2400);

  Serial.print("Servo GPIO 23: ");
  Serial.println(servoResult ? "ATTACHED" : "FAILED");

  // Servo test
  scanner.write(SERVO_CENTER);
  delay(700);

  scanner.write(SERVO_RIGHT);
  delay(700);

  scanner.write(SERVO_LEFT);
  delay(700);

  scanner.write(SERVO_CENTER);
  delay(700);

  Serial.println("Servo test complete.");

  // Initial sensor reading
  frontDistance = readDistanceCM();

  Serial.print("Initial front distance: ");
  if (frontDistance < 0)
    Serial.println("ERROR");
  else {
    Serial.print(frontDistance);
    Serial.println(" cm");
  }

  delay(1000);

  Serial.println("===== AUTO MODE START =====");
  state = DRIVE;
  stateTime = millis();
}

void loop() {

  switch (state) {

    // --------------------------------------------------------
    // DRIVE STRAIGHT
    // --------------------------------------------------------
    case DRIVE:

      centerServo();

      frontDistance = readDistanceCM();

      if (frontDistance < 0) {
        Serial.println("FRONT SENSOR ERROR -> STOP");
        stopMotors();
        delay(100);
        break;
      }

      Serial.print("Front: ");
      Serial.print(frontDistance);
      Serial.println(" cm");

      if (frontDistance > OBSTACLE_CM) {
        forward();
      }
      else {
        Serial.println("OBSTACLE DETECTED");
        stopMotors();
        delay(250);

        state = SCAN_RIGHT;
      }

      break;

    // --------------------------------------------------------
    // SCAN RIGHT
    // --------------------------------------------------------
    case SCAN_RIGHT:

      Serial.println("Scanning RIGHT...");
      scanner.write(SERVO_RIGHT);
      delay(500);

      rightDistance = readDistanceCM();

      Serial.print("Right: ");
      Serial.println(rightDistance);

      state = SCAN_LEFT;
      break;

    // --------------------------------------------------------
    // SCAN LEFT
    // --------------------------------------------------------
    case SCAN_LEFT:

      Serial.println("Scanning LEFT...");
      scanner.write(SERVO_LEFT);
      delay(500);

      leftDistance = readDistanceCM();

      Serial.print("Left: ");
      Serial.println(leftDistance);

      state = DECIDE;
      break;

    // --------------------------------------------------------
    // CHOOSE CLEARER SIDE
    // --------------------------------------------------------
    case DECIDE: {

      scanner.write(SERVO_CENTER);
      delay(300);

      float right = rightDistance < 0 ? 0 : rightDistance;
      float left  = leftDistance < 0 ? 0 : leftDistance;

      Serial.print("RIGHT = ");
      Serial.println(right);

      Serial.print("LEFT = ");
      Serial.println(left);

      if (right > OBSTACLE_CM || left > OBSTACLE_CM) {

        if (right >= left) {
          Serial.println("Decision: RIGHT");
          turnDirection = 1;
        }
        else {
          Serial.println("Decision: LEFT");
          turnDirection = -1;
        }

        state = TURN;
        stateTime = millis();
      }
      else {
        Serial.println("BOTH SIDES BLOCKED -> REVERSE");
        state = REVERSE_ESCAPE;
        stateTime = millis();
      }

      break;
    }

    // --------------------------------------------------------
    // TURN
    // --------------------------------------------------------
    case TURN:

      if (turnDirection == 1)
        turnRight();
      else
        turnLeft();

      if (millis() - stateTime >= TURN_TIME) {
        stopMotors();
        scanner.write(SERVO_CENTER);
        delay(300);

        state = DRIVE;
      }

      break;

    // --------------------------------------------------------
    // BOTH SIDES BLOCKED
    // --------------------------------------------------------
    case REVERSE_ESCAPE:

      // This version has no rear sensor, so reverse only
      // for a short fixed time.
      reverseMotors();

      if (millis() - stateTime >= REVERSE_TIME) {
        stopMotors();
        scanner.write(SERVO_CENTER);
        delay(300);

        state = SCAN_RIGHT;
      }

      break;
  }

  delay(20);
}
