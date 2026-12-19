/*
  ============================================================
  ESP32 + L298N 4-MOTOR TEST
  ============================================================

  NO ENA / ENB CONTROL
  --------------------
  Leave the L298N ENA and ENB jumpers INSTALLED.

  This test only checks the four direction pins.

  MOTOR PINS
    IN1 = GPIO25
    IN2 = GPIO26
    IN3 = GPIO27
    IN4 = GPIO14

  Expected wiring:
    Right-side motors -> OUT1 / OUT2
    Left-side motors  -> OUT3 / OUT4

  TEST SEQUENCE
    1. STOP
    2. FORWARD
    3. STOP
    4. REVERSE
    5. STOP
    6. TURN RIGHT
    7. STOP
    8. TURN LEFT
    9. Repeat

  IMPORTANT:
    Lift the rover off the ground for this test.
    Do NOT connect ENA/ENB to ESP32.
    Keep the ENA/ENB jumpers on the L298N.
  ============================================================
*/

#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  Serial.println("STOP");
}

void forward() {
  // RIGHT SIDE: forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // LEFT SIDE: forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  Serial.println("FORWARD");
}

void reverseMotors() {
  // RIGHT SIDE: reverse
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // LEFT SIDE: reverse
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  Serial.println("REVERSE");
}

void turnRight() {
  // RIGHT SIDE: reverse
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // LEFT SIDE: forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  Serial.println("TURN RIGHT");
}

void turnLeft() {
  // RIGHT SIDE: forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // LEFT SIDE: reverse
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  Serial.println("TURN LEFT");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  Serial.println();
  Serial.println("================================");
  Serial.println("     4 MOTOR L298N TEST");
  Serial.println("================================");
  Serial.println("ENA/ENB are NOT controlled by ESP32.");
  Serial.println("Keep ENA and ENB jumpers installed.");
  Serial.println();
}

void loop() {

  // ----------------------------------------------------------
  // 1. FORWARD
  // ----------------------------------------------------------

  Serial.println();
  Serial.println(">>> FORWARD - 3 seconds");

  forward();
  delay(3000);

  stopMotors();
  delay(1500);

  // ----------------------------------------------------------
  // 2. REVERSE
  // ----------------------------------------------------------

  Serial.println();
  Serial.println(">>> REVERSE - 3 seconds");

  reverseMotors();
  delay(3000);

  stopMotors();
  delay(1500);

  // ----------------------------------------------------------
  // 3. TURN RIGHT
  // ----------------------------------------------------------

  Serial.println();
  Serial.println(">>> TURN RIGHT - 2 seconds");

  turnRight();
  delay(2000);

  stopMotors();
  delay(1500);

  // ----------------------------------------------------------
  // 4. TURN LEFT
  // ----------------------------------------------------------

  Serial.println();
  Serial.println(">>> TURN LEFT - 2 seconds");

  turnLeft();
  delay(2000);

  stopMotors();
  delay(2500);

  Serial.println();
  Serial.println("===== TEST CYCLE COMPLETE =====");
}
