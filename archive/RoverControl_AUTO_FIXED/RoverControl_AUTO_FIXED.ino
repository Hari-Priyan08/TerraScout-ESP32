/*
  ============================================================
  ROVER CONTROL - COMPLETE ESP32 FIRMWARE
  ============================================================
  Board: ESP32-WROOM-32 / ESP32 Dev Module

  FEATURES
  - Wi-Fi SoftAP dashboard
  - Manual driving with touch buttons + keyboard
  - Automatic obstacle avoidance
  - Rear safety / reverse-assist mode
  - Emergency-stop latch
  - Front HC-SR04 on SG90 servo
  - Rear VL53L0X
  - DHT11 temperature + humidity
  - BMP280 temperature + pressure
  - Live dashboard telemetry
  - Simple live dead-reckoning path display
  - Front/rear safety interlocks

  WIFI
  SSID: RoverControl
  PASS: see local secrets.h
  URL : http://192.168.4.1/

  PIN MAP
  Motors:
    IN1 25   IN2 26   IN3 27   IN4 14
    ENA 32   ENB 33

  Front ultrasonic:
    TRIG 5
    ECHO 18
    ECHO MUST BE LEVEL-SHIFTED/DIVIDED TO <=3.3V

  Servo:
    SIGNAL 19

  I2C:
    SDA 21
    SCL 22

  DHT11:
    DATA 4

  NOTE:
  - L298N ENA/ENB jumpers must be removed when using PWM speed control.
  - All grounds must be common.
  - DHT11 does NOT measure pressure; BMP280 provides pressure.
  ============================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <ESP32Servo.h>

// ============================================================
// WIFI
// ============================================================

const char* AP_SSID = "RoverControl";
#include "secrets.h"
const char* AP_PASS = ROVER_AP_PASSWORD;

IPAddress AP_IP(192, 168, 4, 1);
IPAddress AP_GW(192, 168, 4, 1);
IPAddress AP_MASK(255, 255, 255, 0);

WebServer server(80);

// ============================================================
// PIN DEFINITIONS
// ============================================================

// L298N
#define PIN_IN1 25
#define PIN_IN2 26
#define PIN_IN3 27
#define PIN_IN4 14
#define PIN_ENA 32
#define PIN_ENB 33

// HC-SR04
#define TRIG_PIN 5
#define ECHO_PIN 18

// I2C
#define SDA_PIN 21
#define SCL_PIN 22

// DHT11
#define DHT_PIN 4
#define DHT_TYPE DHT11

// Servo
#define SERVO_PIN 19

// ============================================================
// SERVO POSITIONS
// ============================================================

#define SERVO_CENTER 90
#define SERVO_RIGHT  30
#define SERVO_LEFT   150

// ============================================================
// SAFETY LIMITS
// ============================================================

const float FRONT_OBSTACLE_CM = 20.0;
const float REAR_TRIGGER_CM   = 20.0;
const float REAR_SAFE_CM      = 35.0;

// ============================================================
// MOTOR SETTINGS
// ============================================================

const int DEFAULT_SPEED = 180;
const int MIN_SPEED = 90;
const int MAX_SPEED = 255;

// Dedicated LEDC channels for L298N enable pins.
// Keeping these explicit prevents the motor PWM from competing
// with ESP32Servo's PWM allocation.
const uint8_t MOTOR_PWM_CH_RIGHT = 4;
const uint8_t MOTOR_PWM_CH_LEFT  = 5;
const uint32_t MOTOR_PWM_FREQ = 1000;
const uint8_t MOTOR_PWM_BITS = 8;

// Physical polarity confirmed by the rover wiring:
// Forward = IN1 LOW, IN2 HIGH, IN3 LOW, IN4 HIGH
// Reverse = IN1 HIGH, IN2 LOW, IN3 HIGH, IN4 LOW

// ============================================================
// SENSOR OBJECTS
// ============================================================

Adafruit_VL53L0X vl53;
Adafruit_BMP280 bmp;
DHT dht(DHT_PIN, DHT_TYPE);
Servo scanServo;

// ============================================================
// SENSOR STATUS / VALUES
// ============================================================

bool vl53OK = false;
bool bmpOK = false;

float frontDistance = -1.0;
float rearDistance = -1.0;

float dhtTemperature = NAN;
float humidity = NAN;

float bmpTemperature = NAN;
float pressureHpa = NAN;

// ============================================================
// STATE
// ============================================================

enum RoverMode {
  MODE_MANUAL,
  MODE_AUTO,
  MODE_REAR_SAFETY
};

RoverMode currentMode = MODE_MANUAL;

enum Motion {
  MOTION_STOP,
  MOTION_FORWARD,
  MOTION_REVERSE,
  MOTION_LEFT,
  MOTION_RIGHT
};

Motion currentMotion = MOTION_STOP;

bool emergencyStop = true;
int motorSpeed = DEFAULT_SPEED;

String statusText = "E-STOP ACTIVE";
String safetyText = "Waiting for reset";

// ============================================================
// TIMERS
// ============================================================

unsigned long lastFrontRead = 0;
unsigned long lastRearRead = 0;
unsigned long lastEnvironmentRead = 0;
unsigned long lastAutoStep = 0;
unsigned long lastTelemetry = 0;
unsigned long lastMotionCommand = 0;
unsigned long lastMapUpdate = 0;

// ============================================================
// AUTO MODE STATE
// ============================================================

enum AutoState {
  AUTO_FORWARD,
  AUTO_SCAN_RIGHT,
  AUTO_SCAN_LEFT,
  AUTO_TURN,
  AUTO_REVERSE_ESCAPE
};

AutoState autoState = AUTO_FORWARD;

float scanRightDistance = -1;
float scanLeftDistance = -1;

int autoTurnDirection = 0; // -1 = left, +1 = right
unsigned long autoTurnUntil = 0;

// ============================================================
// DEAD-RECKONING MAP
// ============================================================

float roverX = 0.0;
float roverY = 0.0;
float roverHeading = 0.0;

// estimated movement constants
const float ESTIMATED_SPEED_CM_PER_SEC = 25.0;
const float ESTIMATED_TURN_TIME_SEC = 0.60;

// ============================================================
// FORWARD DECLARATIONS
// ============================================================

void stopMotors(const String& reason = "Stopped");
void moveForward();
void moveReverse();
void turnLeft();
void turnRight();
void setMode(RoverMode mode);
void readAllSensors();
void autoControl();
void rearSafetyControl();
void updateDeadReckoning();
String modeName();
String motionName();
String jsonFloat(float value, int digits = 1);

// ============================================================
// MOTOR CONTROL
// ============================================================

void applyMotorPWM(int speedValue) {
  speedValue = constrain(speedValue, 0, 255);

  // GPIO32 = right L298N enable, GPIO33 = left L298N enable.
  // Explicit LEDC channels keep both motors independent and
  // avoid channel allocation conflicts with the servo.
  ledcWrite(PIN_ENA, speedValue);
  ledcWrite(PIN_ENB, speedValue);
}

void stopMotors(const String& reason) {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);

  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);

  currentMotion = MOTION_STOP;
  statusText = reason;
}

bool frontBlocksForward() {
  return frontDistance > 0 && frontDistance <= FRONT_OBSTACLE_CM;
}

bool rearBlocksReverse() {
  return rearDistance > 0 && rearDistance <= REAR_TRIGGER_CM;
}

void moveForward() {
  if (emergencyStop) {
    stopMotors("E-STOP ACTIVE");
    return;
  }

  if (frontBlocksForward()) {
    stopMotors("FRONT OBSTACLE");
    safetyText = "Forward blocked at <= 20 cm";
    return;
  }

  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, HIGH);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, HIGH);

  applyMotorPWM(motorSpeed);
  currentMotion = MOTION_FORWARD;
  statusText = "Moving Forward";
  safetyText = "Clear";
  lastMotionCommand = millis();
}

void moveReverse() {
  if (emergencyStop) {
    stopMotors("E-STOP ACTIVE");
    return;
  }

  if (rearBlocksReverse()) {
    stopMotors("REAR OBSTACLE");
    safetyText = "Reverse blocked at <= 20 cm";
    return;
  }

  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, HIGH);
  digitalWrite(PIN_IN4, LOW);

  applyMotorPWM(motorSpeed);
  currentMotion = MOTION_REVERSE;
  statusText = "Moving Reverse";
  safetyText = "Clear";
  lastMotionCommand = millis();
}

void turnLeft() {
  if (emergencyStop) {
    stopMotors("E-STOP ACTIVE");
    return;
  }

  // Right forward, left reverse
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, HIGH);
  digitalWrite(PIN_IN3, HIGH);
  digitalWrite(PIN_IN4, LOW);

  applyMotorPWM(motorSpeed);
  currentMotion = MOTION_LEFT;
  statusText = "Turning Left";
  safetyText = "Turning";
  lastMotionCommand = millis();
}

void turnRight() {
  if (emergencyStop) {
    stopMotors("E-STOP ACTIVE");
    return;
  }

  // Right reverse, left forward
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, HIGH);

  applyMotorPWM(motorSpeed);
  currentMotion = MOTION_RIGHT;
  statusText = "Turning Right";
  safetyText = "Turning";
  lastMotionCommand = millis();
}

// ============================================================
// SENSOR READ FUNCTIONS
// ============================================================

float readUltrasonic() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);

  if (duration == 0) return -1.0;

  float distance = duration * 0.0343 / 2.0;

  if (distance < 2.0 || distance > 400.0) return -1.0;

  return distance;
}

float readVL53() {
  if (!vl53OK) return -1.0;

  VL53L0X_RangingMeasurementData_t measure;
  vl53.rangingTest(&measure, false);

  if (measure.RangeStatus == 4) {
    return -1.0;
  }

  return measure.RangeMilliMeter / 10.0;
}

void readAllSensors() {
  unsigned long now = millis();

  // Front ultrasonic
  if (now - lastFrontRead >= 120) {
    lastFrontRead = now;

    // In AUTO mode the servo is controlled by the AUTO state machine.
    // Do not recenter it here while it is scanning right/left.
    if (currentMode != MODE_AUTO) {
      scanServo.write(SERVO_CENTER);
      delay(4);
      frontDistance = readUltrasonic();
    }
    else if (autoState == AUTO_FORWARD) {
      scanServo.write(SERVO_CENTER);
      delay(4);
      frontDistance = readUltrasonic();
    }
  }

  // Rear ToF
  if (now - lastRearRead >= 150) {
    lastRearRead = now;
    rearDistance = readVL53();
  }

  // DHT/BMP
  if (now - lastEnvironmentRead >= 2500) {
    lastEnvironmentRead = now;

    float t = dht.readTemperature();
    float h = dht.readHumidity();

    if (!isnan(t)) dhtTemperature = t;
    if (!isnan(h)) humidity = h;

    if (bmpOK) {
      float bt = bmp.readTemperature();
      float pp = bmp.readPressure() / 100.0;

      if (!isnan(bt)) bmpTemperature = bt;
      if (!isnan(pp)) pressureHpa = pp;
    }
  }
}

// ============================================================
// MODE CONTROL
// ============================================================

String modeName() {
  switch (currentMode) {
    case MODE_MANUAL: return "MANUAL";
    case MODE_AUTO: return "AUTO";
    case MODE_REAR_SAFETY: return "REAR SAFETY";
  }
  return "UNKNOWN";
}

String motionName() {
  switch (currentMotion) {
    case MOTION_FORWARD: return "FORWARD";
    case MOTION_REVERSE: return "REVERSE";
    case MOTION_LEFT: return "LEFT";
    case MOTION_RIGHT: return "RIGHT";
    default: return "STOP";
  }
}

void setMode(RoverMode mode) {
  currentMode = mode;

  autoState = AUTO_FORWARD;
  scanRightDistance = -1;
  scanLeftDistance = -1;
  autoTurnUntil = 0;

  scanServo.write(SERVO_CENTER);

  // Changing modes always stops first.
  stopMotors("Mode changed - stopped");

  if (mode == MODE_MANUAL) {
    statusText = emergencyStop ? "E-STOP ACTIVE" : "Manual Ready";
  }
  else if (mode == MODE_AUTO) {
    statusText = emergencyStop ? "E-STOP ACTIVE" : "Auto Ready";
  }
  else {
    statusText = emergencyStop ? "E-STOP ACTIVE" : "Rear Safety Ready";
  }
}

void releaseEmergencyStop() {
  emergencyStop = false;
  stopMotors("Safety reset - stopped");
  safetyText = "E-stop cleared";
}

void triggerEmergencyStop() {
  emergencyStop = true;
  scanServo.write(SERVO_CENTER);
  stopMotors("EMERGENCY STOP");
  safetyText = "Emergency stop latched";
}

// ============================================================
// AUTO MODE
// ============================================================

void autoControl() {
  if (currentMode != MODE_AUTO || emergencyStop) return;

  unsigned long now = millis();

  // If we are turning, keep turning until turn time expires.
  if (autoState == AUTO_TURN) {
    if (now < autoTurnUntil) {
      if (autoTurnDirection < 0) turnLeft();
      else turnRight();
      return;
    }

    stopMotors("Auto turn complete");
    scanServo.write(SERVO_CENTER);
    autoState = AUTO_FORWARD;
    lastAutoStep = now;
    return;
  }

  // Normal forward travel.
  if (autoState == AUTO_FORWARD) {
    scanServo.write(SERVO_CENTER);

    if (frontDistance < 0) {
      stopMotors("AUTO: FRONT SENSOR ERROR");
      safetyText = "Front sensor unavailable";
      return;
    }

    if (frontDistance > FRONT_OBSTACLE_CM) {
      moveForward();
      return;
    }

    // Obstacle found.
    stopMotors("AUTO: obstacle detected");
    safetyText = "Scanning for escape direction";
    autoState = AUTO_SCAN_RIGHT;
    lastAutoStep = now;
    scanServo.write(SERVO_RIGHT);
    return;
  }

  // Wait briefly after servo movement, then measure right.
  if (autoState == AUTO_SCAN_RIGHT) {
    if (now - lastAutoStep < 300) return;

    scanRightDistance = readUltrasonic();
    scanServo.write(SERVO_LEFT);
    lastAutoStep = now;
    autoState = AUTO_SCAN_LEFT;
    return;
  }

  // Measure left and decide.
  if (autoState == AUTO_SCAN_LEFT) {
    if (now - lastAutoStep < 300) return;

    scanLeftDistance = readUltrasonic();
    scanServo.write(SERVO_CENTER);

    float rightValue = scanRightDistance < 0 ? 0 : scanRightDistance;
    float leftValue = scanLeftDistance < 0 ? 0 : scanLeftDistance;

    if (rightValue > FRONT_OBSTACLE_CM || leftValue > FRONT_OBSTACLE_CM) {
      if (rightValue >= leftValue) {
        autoTurnDirection = 1;
        statusText = "AUTO: turning right";
      } else {
        autoTurnDirection = -1;
        statusText = "AUTO: turning left";
      }

      autoTurnUntil = now + (unsigned long)(ESTIMATED_TURN_TIME_SEC * 1000.0);
      autoState = AUTO_TURN;
      return;
    }

    // Both directions blocked. Try a short reverse only if rear is safe.
    if (rearDistance > REAR_SAFE_CM) {
      autoState = AUTO_REVERSE_ESCAPE;
      lastAutoStep = now;
      moveReverse();
      return;
    }

    stopMotors("AUTO: trapped");
    safetyText = "Front and rear blocked";
    return;
  }

  if (autoState == AUTO_REVERSE_ESCAPE) {
    if (rearDistance > REAR_SAFE_CM && now - lastAutoStep < 700) {
      moveReverse();
      return;
    }

    stopMotors("AUTO: reverse escape complete");
    scanServo.write(SERVO_CENTER);
    autoState = AUTO_FORWARD;
  }
}

// ============================================================
// REAR SAFETY MODE
// ============================================================

void rearSafetyControl() {
  if (currentMode != MODE_REAR_SAFETY || emergencyStop) return;

  if (rearDistance < 0) {
    stopMotors("REAR SAFETY: SENSOR ERROR");
    safetyText = "Rear sensor unavailable";
    return;
  }

  // Close object behind -> move forward, but front sensor has priority.
  if (rearDistance <= REAR_TRIGGER_CM) {

    if (frontBlocksForward()) {
      stopMotors("FRONT OBSTACLE - ESCAPE BLOCKED");
      safetyText = "Rear hazard detected, but front is blocked";
      return;
    }

    moveForward();
    statusText = "REAR SAFETY: moving forward";
    safetyText = "Rear distance <= 20 cm";
    return;
  }

  // Between 20 and 35 cm: continue moving forward only while
  // front is clear, otherwise stop.
  if (rearDistance <= REAR_SAFE_CM) {
    if (frontBlocksForward()) {
      stopMotors("FRONT OBSTACLE");
      return;
    }

    moveForward();
    statusText = "REAR SAFETY: clearing";
    safetyText = "Rear distance 20-35 cm";
    return;
  }

  stopMotors("REAR SAFETY: area clear");
  safetyText = "Rear distance > 35 cm";
}

// ============================================================
// DEAD RECKONING
// ============================================================

void updateDeadReckoning() {
  unsigned long now = millis();

  if (now - lastMapUpdate < 250) return;
  lastMapUpdate = now;

  static unsigned long previousMapTime = 0;
  if (previousMapTime == 0) {
    previousMapTime = now;
    return;
  }

  float dt = (now - previousMapTime) / 1000.0;
  previousMapTime = now;

  if (currentMotion == MOTION_FORWARD) {
    float d = ESTIMATED_SPEED_CM_PER_SEC * dt;
    float rad = roverHeading * PI / 180.0;
    roverX += cos(rad) * d;
    roverY += sin(rad) * d;
  }
  else if (currentMotion == MOTION_REVERSE) {
    float d = ESTIMATED_SPEED_CM_PER_SEC * dt;
    float rad = roverHeading * PI / 180.0;
    roverX -= cos(rad) * d;
    roverY -= sin(rad) * d;
  }
  else if (currentMotion == MOTION_LEFT) {
    roverHeading -= 18.0 * dt;
  }
  else if (currentMotion == MOTION_RIGHT) {
    roverHeading += 18.0 * dt;
  }

  while (roverHeading >= 360) roverHeading -= 360;
  while (roverHeading < 0) roverHeading += 360;
}

// ============================================================
// JSON HELPERS
// ============================================================

String jsonFloat(float value, int digits) {
  if (isnan(value) || value < 0) return "null";
  return String(value, digits);
}

String buildStatusJSON() {
  String j = "{";

  j += "\"mode\":\"" + modeName() + "\",";
  j += "\"motion\":\"" + motionName() + "\",";
  j += "\"speed\":" + String(motorSpeed) + ",";
  j += "\"estop\":" + String(emergencyStop ? "true" : "false") + ",";

  j += "\"front\":" + jsonFloat(frontDistance, 1) + ",";
  j += "\"rear\":" + jsonFloat(rearDistance, 1) + ",";

  j += "\"dhtTemp\":" + jsonFloat(dhtTemperature, 1) + ",";
  j += "\"humidity\":" + jsonFloat(humidity, 1) + ",";
  j += "\"bmpTemp\":" + jsonFloat(bmpTemperature, 1) + ",";
  j += "\"pressure\":" + jsonFloat(pressureHpa, 1) + ",";

  j += "\"servo\":" + String(scanServo.read()) + ",";

  j += "\"vl53OK\":" + String(vl53OK ? "true" : "false") + ",";
  j += "\"bmpOK\":" + String(bmpOK ? "true" : "false") + ",";

  j += "\"wifiClients\":" + String(WiFi.softAPgetStationNum()) + ",";
  j += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";

  j += "\"status\":\"" + statusText + "\",";
  j += "\"safety\":\"" + safetyText + "\",";

  j += "\"x\":" + String(roverX, 1) + ",";
  j += "\"y\":" + String(roverY, 1) + ",";
  j += "\"heading\":" + String(roverHeading, 1);

  j += "}";

  return j;
}

// ============================================================
// WEB PAGE
// ============================================================

const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>RoverControl</title>

<style>
:root{
  --bg:#071018;
  --panel:#0e1a25;
  --panel2:#132332;
  --line:#263b4d;
  --text:#eaf3f9;
  --muted:#8ea5b7;
  --green:#31d07c;
  --red:#ff5364;
  --yellow:#ffc857;
  --blue:#4da3ff;
}

*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}

body{
  margin:0;
  background:linear-gradient(135deg,#061018,#0b1520 50%,#071018);
  color:var(--text);
  font-family:system-ui,-apple-system,Segoe UI,Roboto,Arial,sans-serif;
}

header{
  padding:18px 18px 12px;
  border-bottom:1px solid var(--line);
  position:sticky;
  top:0;
  z-index:5;
  background:rgba(7,16,24,.94);
  backdrop-filter:blur(12px);
}

.titleRow{
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:12px;
}

h1{
  font-size:22px;
  margin:0;
  letter-spacing:.5px;
}

.sub{
  color:var(--muted);
  font-size:12px;
  margin-top:3px;
}

.badge{
  padding:7px 10px;
  border-radius:999px;
  font-size:11px;
  font-weight:800;
  border:1px solid var(--line);
  white-space:nowrap;
}

.online{color:var(--green);border-color:#1c7048;background:#0b2419}
.offline{color:var(--red);border-color:#73303a;background:#280e13}

main{
  width:min(1100px,100%);
  margin:auto;
  padding:14px;
}

.grid{
  display:grid;
  grid-template-columns:repeat(4,1fr);
  gap:10px;
}

.card{
  background:linear-gradient(160deg,var(--panel),#0b1620);
  border:1px solid var(--line);
  border-radius:15px;
  padding:13px;
  box-shadow:0 8px 25px rgba(0,0,0,.16);
}

.label{
  color:var(--muted);
  font-size:11px;
  text-transform:uppercase;
  letter-spacing:1px;
}

.value{
  font-size:25px;
  font-weight:800;
  margin-top:5px;
}

.unit{
  color:var(--muted);
  font-size:12px;
  font-weight:500;
}

.good{color:var(--green)}
.warn{color:var(--yellow)}
.bad{color:var(--red)}

.sectionTitle{
  margin:18px 2px 9px;
  color:#dce9f2;
  font-size:13px;
  font-weight:800;
  text-transform:uppercase;
  letter-spacing:1px;
}

.modes{
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:9px;
}

button{
  border:1px solid var(--line);
  background:var(--panel2);
  color:var(--text);
  border-radius:12px;
  min-height:46px;
  font-size:13px;
  font-weight:800;
  cursor:pointer;
  touch-action:manipulation;
}

button:active{transform:scale(.98)}

.modeActive{
  border-color:var(--blue);
  background:#102c47;
  color:#8bc7ff;
}

.estop{
  width:100%;
  margin-top:10px;
  min-height:58px;
  background:#4a1119;
  border-color:#a62d3c;
  color:#ff9ca7;
  font-size:17px;
}

.reset{
  width:100%;
  margin-top:8px;
  min-height:48px;
  background:#0d3322;
  border-color:#257a50;
  color:#75e8a8;
}

.controls{
  display:grid;
  grid-template-columns:1fr 1fr 1fr;
  grid-template-rows:62px 62px 62px;
  gap:8px;
  max-width:410px;
  margin:0 auto;
}

.ctrl{
  font-size:24px;
  min-height:0;
  user-select:none;
}

.ctrl.stop{
  background:#251b1e;
  color:#ffb0b8;
}

.speedBox{
  margin-top:12px;
}

input[type=range]{
  width:100%;
  accent-color:var(--blue);
}

.sliderRow{
  display:flex;
  justify-content:space-between;
  color:var(--muted);
  font-size:12px;
}

.statusBox{
  margin-top:10px;
  padding:12px;
  border-radius:12px;
  background:#08141e;
  border:1px solid var(--line);
}

.statusMain{
  font-size:15px;
  font-weight:800;
}

.statusSub{
  color:var(--muted);
  font-size:12px;
  margin-top:4px;
}

.mapWrap{
  overflow:hidden;
}

canvas{
  width:100%;
  height:260px;
  display:block;
  background:#061018;
  border:1px solid var(--line);
  border-radius:12px;
}

.smallGrid{
  display:grid;
  grid-template-columns:repeat(2,1fr);
  gap:8px;
  margin-top:8px;
}

.info{
  padding:10px;
  border-radius:10px;
  background:#0a1722;
  border:1px solid var(--line);
}

.info b{font-size:13px}
.info span{display:block;color:var(--muted);font-size:11px;margin-top:2px}

.conn{
  margin-top:10px;
  color:var(--muted);
  font-size:11px;
  line-height:1.5;
}

@media(max-width:750px){
  .grid{grid-template-columns:repeat(2,1fr)}
}

@media(max-width:420px){
  main{padding:10px}
  .grid{gap:7px}
  .card{padding:11px}
  .value{font-size:21px}
}
</style>
</head>

<body>

<header>
  <div class="titleRow">
    <div>
      <h1>ROVER CONTROL</h1>
      <div class="sub">ESP32 • live telemetry • safety control</div>
    </div>
    <div id="connection" class="badge offline">CONNECTING</div>
  </div>
</header>

<main>

  <div class="grid">

    <div class="card">
      <div class="label">Front</div>
      <div class="value" id="front">--</div>
      <div class="unit">HC-SR04 · cm</div>
    </div>

    <div class="card">
      <div class="label">Rear</div>
      <div class="value" id="rear">--</div>
      <div class="unit">VL53L0X · cm</div>
    </div>

    <div class="card">
      <div class="label">Temperature</div>
      <div class="value" id="temp">--</div>
      <div class="unit">DHT11 · °C</div>
    </div>

    <div class="card">
      <div class="label">Humidity</div>
      <div class="value" id="humidity">--</div>
      <div class="unit">DHT11 · %</div>
    </div>

    <div class="card">
      <div class="label">Pressure</div>
      <div class="value" id="pressure">--</div>
      <div class="unit">BMP280 · hPa</div>
    </div>

    <div class="card">
      <div class="label">BMP Temp</div>
      <div class="value" id="bmpTemp">--</div>
      <div class="unit">BMP280 · °C</div>
    </div>

    <div class="card">
      <div class="label">Servo</div>
      <div class="value" id="servo">90</div>
      <div class="unit">degrees</div>
    </div>

    <div class="card">
      <div class="label">Wi-Fi clients</div>
      <div class="value" id="clients">0</div>
      <div class="unit">connected devices</div>
    </div>

  </div>

  <div class="sectionTitle">Operating mode</div>

  <div class="modes">
    <button id="mManual" onclick="setMode('manual')">MANUAL</button>
    <button id="mAuto" onclick="setMode('auto')">AUTO</button>
    <button id="mRear" onclick="setMode('rear')">REAR SAFETY</button>
  </div>

  <button class="estop" onclick="estop()">⛔ EMERGENCY STOP</button>
  <button class="reset" onclick="resetStop()">✓ RESET SAFETY STOP</button>

  <div class="sectionTitle">Manual drive</div>

  <div class="controls">

    <div></div>
    <button class="ctrl" id="up" data-move="forward">▲</button>
    <div></div>

    <button class="ctrl" id="left" data-move="left">◀</button>
    <button class="ctrl stop" onclick="stopRover()">■</button>
    <button class="ctrl" id="right" data-move="right">▶</button>

    <div></div>
    <button class="ctrl" id="down" data-move="reverse">▼</button>
    <div></div>

  </div>

  <div class="card speedBox">
    <div class="label">Motor speed</div>
    <div class="sliderRow">
      <span>Slow</span>
      <b id="speedLabel">180</b>
      <span>Fast</span>
    </div>
    <input id="speed" type="range" min="90" max="255" value="180"
           oninput="setSpeed(this.value)">
  </div>

  <div class="statusBox">
    <div class="statusMain" id="status">Waiting...</div>
    <div class="statusSub" id="safety">Safety status...</div>
  </div>

  <div class="sectionTitle">Estimated path</div>

  <div class="card mapWrap">
    <canvas id="map"></canvas>

    <div class="smallGrid">
      <div class="info">
        <b id="pos">X 0.0 · Y 0.0</b>
        <span>estimated position · cm</span>
      </div>
      <div class="info">
        <b id="heading">0°</b>
        <span>estimated heading</span>
      </div>
    </div>
  </div>

  <div class="conn">
    Dashboard: <b>192.168.4.1</b><br>
    Controls are disabled by the ESP32 safety logic when a hazard is detected.
    The map is dead-reckoning only; it is not a GPS/SLAM map.
  </div>

</main>

<script>
let mapHistory = [];
let last = null;
let moveTimer = null;

function api(url){
  return fetch(url, {cache:'no-store'}).catch(()=>null);
}

function setMode(mode){
  api('/mode?set=' + mode);
}

function estop(){
  api('/estop');
}

function resetStop(){
  api('/reset');
}

function stopRover(){
  api('/move?dir=stop');
}

function setSpeed(v){
  document.getElementById('speedLabel').textContent = v;
  api('/speed?v=' + v);
}

function sendMove(dir){
  api('/move?dir=' + dir);
}

function bindHold(id, dir){
  const b = document.getElementById(id);

  const start = (e)=>{
    e.preventDefault();
    sendMove(dir);
    clearInterval(moveTimer);
    moveTimer = setInterval(()=>sendMove(dir), 350);
  };

  const end = (e)=>{
    if(e) e.preventDefault();
    clearInterval(moveTimer);
    moveTimer = null;
    sendMove('stop');
  };

  b.addEventListener('pointerdown', start);
  b.addEventListener('pointerup', end);
  b.addEventListener('pointercancel', end);
  b.addEventListener('pointerleave', end);
}

bindHold('up','forward');
bindHold('down','reverse');
bindHold('left','left');
bindHold('right','right');

document.addEventListener('keydown', e=>{
  if(e.repeat) return;

  const k=e.key.toLowerCase();

  if(k==='w' || e.key==='ArrowUp') sendMove('forward');
  else if(k==='s' || e.key==='ArrowDown') sendMove('reverse');
  else if(k==='a' || e.key==='ArrowLeft') sendMove('left');
  else if(k==='d' || e.key==='ArrowRight') sendMove('right');
  else if(k===' ') stopRover();
});

document.addEventListener('keyup', e=>{
  const k=e.key.toLowerCase();

  if(['w','s','a','d'].includes(k) ||
     ['ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.key)){
    stopRover();
  }
});

function val(v, suffix=''){
  if(v===null || v===undefined) return '--';
  return Number(v).toFixed(1)+suffix;
}

function updateMap(x,y,heading){
  if(x===null || y===null) return;

  if(!last || Math.hypot(x-last.x,y-last.y) > 0.5){
    mapHistory.push({x,y});
    if(mapHistory.length > 600) mapHistory.shift();
  }

  last={x,y};

  const c=document.getElementById('map');
  const rect=c.getBoundingClientRect();
  const dpr=window.devicePixelRatio||1;

  c.width=rect.width*dpr;
  c.height=rect.height*dpr;

  const ctx=c.getContext('2d');
  ctx.setTransform(dpr,0,0,dpr,0,0);

  const w=rect.width, h=rect.height;

  ctx.clearRect(0,0,w,h);

  // grid
  ctx.strokeStyle='#172a38';
  ctx.lineWidth=1;

  for(let xg=0;xg<w;xg+=25){
    ctx.beginPath();
    ctx.moveTo(xg,0);
    ctx.lineTo(xg,h);
    ctx.stroke();
  }

  for(let yg=0;yg<h;yg+=25){
    ctx.beginPath();
    ctx.moveTo(0,yg);
    ctx.lineTo(w,yg);
    ctx.stroke();
  }

  if(mapHistory.length>1){
    const scale=2.0;
    const cx=w/2;
    const cy=h/2;

    ctx.strokeStyle='#4da3ff';
    ctx.lineWidth=2;
    ctx.beginPath();

    mapHistory.forEach((p,i)=>{
      const px=cx+(p.x-x)*scale;
      const py=cy-(p.y-y)*scale;

      if(i===0) ctx.moveTo(px,py);
      else ctx.lineTo(px,py);
    });

    ctx.stroke();
  }

  // rover
  const rx=w/2;
  const ry=h/2;

  ctx.save();
  ctx.translate(rx,ry);
  ctx.rotate(-heading*Math.PI/180);

  ctx.fillStyle='#31d07c';
  ctx.beginPath();
  ctx.moveTo(15,0);
  ctx.lineTo(-10,-9);
  ctx.lineTo(-6,0);
  ctx.lineTo(-10,9);
  ctx.closePath();
  ctx.fill();

  ctx.restore();
}

async function poll(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const d=await r.json();

    document.getElementById('connection').textContent='ONLINE';
    document.getElementById('connection').className='badge online';

    document.getElementById('front').textContent=val(d.front);
    document.getElementById('rear').textContent=val(d.rear);
    document.getElementById('temp').textContent=val(d.dhtTemp);
    document.getElementById('humidity').textContent=val(d.humidity);
    document.getElementById('pressure').textContent=val(d.pressure);
    document.getElementById('bmpTemp').textContent=val(d.bmpTemp);
    document.getElementById('servo').textContent=d.servo ?? '--';
    document.getElementById('clients').textContent=d.wifiClients ?? '0';

    document.getElementById('status').textContent=
      d.mode + ' · ' + d.motion + ' · ' + d.status;

    document.getElementById('safety').textContent=
      (d.estop ? '⛔ E-STOP LATCHED · ' : '✓ SAFETY READY · ') + d.safety;

    document.getElementById('speed').value=d.speed;
    document.getElementById('speedLabel').textContent=d.speed;

    ['mManual','mAuto','mRear'].forEach(id=>
      document.getElementById(id).classList.remove('modeActive'));

    if(d.mode==='MANUAL') document.getElementById('mManual').classList.add('modeActive');
    if(d.mode==='AUTO') document.getElementById('mAuto').classList.add('modeActive');
    if(d.mode==='REAR SAFETY') document.getElementById('mRear').classList.add('modeActive');

    document.getElementById('pos').textContent=
      'X ' + Number(d.x).toFixed(1) + ' · Y ' + Number(d.y).toFixed(1);

    document.getElementById('heading').textContent=
      Number(d.heading).toFixed(0) + '°';

    updateMap(Number(d.x),Number(d.y),Number(d.heading));

  }catch(e){
    document.getElementById('connection').textContent='OFFLINE';
    document.getElementById('connection').className='badge offline';
  }
}

setInterval(poll, 350);
poll();
</script>

</body>
</html>
)HTML";

// ============================================================
// WEB ROUTES
// ============================================================

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  server.send(200, "application/json", buildStatusJSON());
}

void handleMode() {
  if (!server.hasArg("set")) {
    server.send(400, "text/plain", "Missing mode");
    return;
  }

  String m = server.arg("set");

  if (m == "manual") setMode(MODE_MANUAL);
  else if (m == "auto") setMode(MODE_AUTO);
  else if (m == "rear") setMode(MODE_REAR_SAFETY);
  else {
    server.send(400, "text/plain", "Invalid mode");
    return;
  }

  server.send(200, "text/plain", "OK");
}

void handleEmergencyStop() {
  triggerEmergencyStop();
  server.send(200, "text/plain", "E-STOP");
}

void handleResetStop() {
  releaseEmergencyStop();
  server.send(200, "text/plain", "RESET");
}

void handleSpeed() {
  if (!server.hasArg("v")) {
    server.send(400, "text/plain", "Missing speed");
    return;
  }

  motorSpeed = constrain(server.arg("v").toInt(), MIN_SPEED, MAX_SPEED);

  // Re-apply if already moving.
  if (!emergencyStop) {
    if (currentMotion == MOTION_FORWARD) moveForward();
    else if (currentMotion == MOTION_REVERSE) moveReverse();
    else if (currentMotion == MOTION_LEFT) turnLeft();
    else if (currentMotion == MOTION_RIGHT) turnRight();
  }

  server.send(200, "text/plain", "OK");
}

void handleMove() {
  if (!server.hasArg("dir")) {
    server.send(400, "text/plain", "Missing direction");
    return;
  }

  String dir = server.arg("dir");

  // Manual drive commands are intentionally limited to manual mode.
  if (currentMode != MODE_MANUAL) {
    server.send(409, "text/plain", "Switch to MANUAL mode first");
    return;
  }

  if (dir == "forward") moveForward();
  else if (dir == "reverse") moveReverse();
  else if (dir == "left") turnLeft();
  else if (dir == "right") turnRight();
  else if (dir == "stop") stopMotors("Manual stop");
  else {
    server.send(400, "text/plain", "Invalid direction");
    return;
  }

  server.send(200, "text/plain", "OK");
}

// ============================================================
// WIFI / WEB SERVER
// ============================================================

void startWiFi() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);

  bool ok = WiFi.softAP(
    AP_SSID,
    AP_PASS,
    6,     // channel
    0,     // visible SSID
    4      // max clients
  );

  Serial.println();
  Serial.println("==============================================");
  Serial.println("              ROVER WIFI");
  Serial.println("==============================================");

  if (ok) {
    Serial.println("AP STARTED");
    Serial.print("SSID : ");
    Serial.println(AP_SSID);

    Serial.print("IP   : ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("AP START FAILED!");
  }

  Serial.println("Dashboard: http://192.168.4.1/");
}

void startServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/move", HTTP_GET, handleMove);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/estop", HTTP_GET, handleEmergencyStop);
  server.on("/reset", HTTP_GET, handleResetStop);

  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });

  server.begin();

  Serial.println("HTTP server started.");
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("        ROVER CONTROL BOOTING");
  Serial.println("==============================================");

  // ----------------------------------------------------------
  // MOTOR GPIO
  // ----------------------------------------------------------

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);

  // Explicit, independent PWM channels for the two L298N enable pins.
  if (!ledcAttachChannel(PIN_ENA, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, MOTOR_PWM_CH_RIGHT)) {
    Serial.println("[MOTOR PWM] ENA attach FAILED!");
  }
  if (!ledcAttachChannel(PIN_ENB, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, MOTOR_PWM_CH_LEFT)) {
    Serial.println("[MOTOR PWM] ENB attach FAILED!");
  }

  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);

  stopMotors("Boot");

  // ----------------------------------------------------------
  // ULTRASONIC
  // ----------------------------------------------------------

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // ----------------------------------------------------------
  // I2C
  // ----------------------------------------------------------

  Wire.begin(SDA_PIN, SCL_PIN);

  // ----------------------------------------------------------
  // VL53L0X
  // ----------------------------------------------------------

  Serial.println("[VL53L0X]");

  if (vl53.begin()) {
    vl53OK = true;
    Serial.println("  FOUND at 0x29");
  } else {
    vl53OK = false;
    Serial.println("  NOT FOUND");
  }

  // ----------------------------------------------------------
  // BMP280
  // ----------------------------------------------------------

  Serial.println("[BMP280]");

  if (bmp.begin(0x76)) {
    bmpOK = true;
    Serial.println("  FOUND at 0x76");
  }
  else if (bmp.begin(0x77)) {
    bmpOK = true;
    Serial.println("  FOUND at 0x77");
  }
  else {
    bmpOK = false;
    Serial.println("  NOT FOUND");
  }

  // ----------------------------------------------------------
  // DHT11
  // ----------------------------------------------------------

  Serial.println("[DHT11]");
  dht.begin();
  Serial.println("  DATA GPIO 4");

  // ----------------------------------------------------------
  // SERVO
  // ----------------------------------------------------------

  Serial.println("[SG90]");

  scanServo.setPeriodHertz(50);
  int servoChannel = scanServo.attach(SERVO_PIN, 500, 2400);

  if (servoChannel) {
    Serial.print("  ATTACHED, channel = ");
    Serial.println(servoChannel);

    // Startup sweep proves the servo signal path before AUTO begins.
    scanServo.write(SERVO_CENTER);
    delay(500);
    scanServo.write(SERVO_RIGHT);
    delay(700);
    scanServo.write(SERVO_LEFT);
    delay(700);
    scanServo.write(SERVO_CENTER);
    delay(500);
  } else {
    Serial.println("  ATTACH FAILED!");
  }

  Serial.println("  SIGNAL GPIO 19");

  // ----------------------------------------------------------
  // WIFI
  // ----------------------------------------------------------

  startWiFi();
  startServer();

  // ----------------------------------------------------------
  // INITIAL STATE
  // ----------------------------------------------------------

  // Start in AUTO mode by default.
  // AUTO still obeys the front/rear sensor safety checks.
  currentMode = MODE_AUTO;
  emergencyStop = false;
  statusText = "AUTO STARTING";
  safetyText = "Automatic mode enabled";
  autoState = AUTO_FORWARD;

  // Give sensors a moment after boot before the rover can move.
  delay(1000);
  readAllSensors();
  scanServo.write(SERVO_CENTER);
  delay(150);
  frontDistance = readUltrasonic();
  rearDistance = readVL53();

  Serial.println();
  Serial.println("==============================================");
  Serial.println("          ROVER CONTROL READY");
  Serial.println("==============================================");
  Serial.println("Connect to Wi-Fi: RoverControl");
  Serial.println("Open: http://192.168.4.1/");
  Serial.println();
}

// ============================================================
// LOOP
// ============================================================

void loop() {

  server.handleClient();

  readAllSensors();

  if (currentMode == MODE_AUTO) {
    autoControl();
  }
  else if (currentMode == MODE_REAR_SAFETY) {
    rearSafetyControl();
  }

  updateDeadReckoning();

  // If manual drive command is stale for too long, stop.
  // This protects against a browser disconnect while holding a button.
  if (currentMode == MODE_MANUAL &&
      currentMotion != MOTION_STOP &&
      millis() - lastMotionCommand > 900) {

    stopMotors("Manual command timeout");
  }

  delay(2);
}
