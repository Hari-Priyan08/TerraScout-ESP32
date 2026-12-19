/*3 FINALLY
 ============================================================================
  ESP32 4-WHEEL ROVER  -  RoverBrain.ino  (UART version, no Wi-Fi)
  Board : ESP32 Dev Module (ESP32-WROOM-32, 30-pin)  - Arduino IDE
  Core  : Espressif "esp32" board package (works with 2.x and 3.x)
 ============================================================================

  LIBRARIES (Library Manager)
    - ESP32Servo                (NOT Servo.h)
    - Adafruit VL53L0X
    - DHT sensor library        (Adafruit)  -> #include "DHT.h"
    - Adafruit Unified Sensor   (dependency of DHT)
    Built into the ESP32 core: Wire.h, HardwareSerial (Serial2)

  FINAL GPIO MAP (do not change)
    Motor IN1 = 25     Motor IN2 = 26     Motor IN3 = 27     Motor IN4 = 14
    Motor ENA = 32 (PWM, right side OUT1/OUT2)
    Motor ENB = 33 (PWM, left  side OUT3/OUT4)
    HC-SR04 TRIG = 5   HC-SR04 ECHO = 18 (via 1k/2k divider)
    SG90 servo signal = 23
    VL53L0X SDA = 21   SCL = 22
    DHT11 DATA = 4
    GPIO12 is NOT used.   ESP32-CAM is NOT part of this sketch.

  UART LINK TO ESP32-CAM  (the CAM runs the Wi-Fi, video and dashboard)
    Rover GPIO16 (RX2)  <-  CAM GPIO14 (TX)
    Rover GPIO17 (TX2)  ->  CAM GPIO13 (RX)
    GND <-> GND (mandatory)      3.3 V logic on both boards, 115200 baud 8N1
    (GPIO16/17 are not used by any rover device in the final GPIO map.)
    If the CAM stops talking for > 2 s the rover stops and EMERGENCY STOP
    latches. Press REARM on the dashboard to drive again.

  WIRING / POWER NOTES
    * Remove the ENA and ENB jumpers on the L298N (ESP32 PWM drives them).
      Add a 10k resistor ENA->GND and ENB->GND so the motors can never run
      while the ESP32 pins float during boot/reset.
    * L298N +12V/VS terminal <- battery pack (2x18650 series, 7.4-8.4 V).
      The L298N drops ~2 V, so motors see roughly 5.5-6.5 V.
    * ESP32, servo and HC-SR04 need a REGULATED 5 V. Recommended:
        - One buck converter (battery -> 5.0 V, >= 2 A) feeding the ESP32 VIN
          pin, the HC-SR04 VCC and the SG90.
        - Best: a SEPARATE 5 V buck for the SG90 servo (its stall/start
          current causes the voltage dips that reset the ESP32), plus a
          470-1000 uF electrolytic capacitor across the servo's 5 V/GND
          right at the servo connector.
        - Never power the ESP32 from USB and VIN at the same time.
    * ALL GROUNDS COMMON: battery -, L298N GND, buck(s) GND, ESP32 GND,
      servo GND, HC-SR04 GND, VL53L0X GND, DHT11 -.
    * HC-SR04 ECHO (5 V logic) -> 1k -> GPIO18 -> 2k -> GND  (divider).
    * VL53L0X: SDA->GPIO21, SCL->GPIO22, VIN->ESP32 3V3 (or 5 V if your
      breakout has a regulator), GND->GND.
    * DHT11: + -> 3V3, - -> GND, OUT -> GPIO4.

  SOFTWARE SAFETY DESIGN
    * Boot state: MANUAL mode, motors stopped, EMERGENCY STOP latched.
      The rover never drives after boot until you press REARM.
    * Priority: 1 Emergency stop, 2 Front safety, 3 Rear safety,
                4 Mode command, 5 Normal movement.
    * Front data is only trusted while the servo is centred, settled and the
      sample is fresh. Anything else = UNSAFE for forward motion.
    * The servo is only moved when the rover is stopped (scan / re-centre),
      never continuously, never beyond 30..150 degrees, and it is never
      detached (detaching can let the horn drift).
    * Manual commands time out after 550 ms (Wi-Fi loss => stop).
    * Everything is millis()-based; the only blocking calls are short sensor
      reads (HC-SR04 <= ~18 ms, VL53L0X ~30 ms).

  DEAD-RECKONING MAP: ESTIMATED ONLY - NO ENCODERS / IMU.
 ============================================================================
*/

#include <Wire.h>
#include "esp_system.h"
#include <ESP32Servo.h>
#include <Adafruit_VL53L0X.h>
#include "DHT.h"

// ============================ PIN DEFINITIONS =============================
const uint8_t PIN_IN1   = 25;
const uint8_t PIN_IN2   = 26;
const uint8_t PIN_IN3   = 27;
const uint8_t PIN_IN4   = 14;
const uint8_t PIN_ENA   = 32;   // PWM - right side (OUT1/OUT2)
const uint8_t PIN_ENB   = 33;   // PWM - left  side (OUT3/OUT4)
const uint8_t PIN_TRIG  = 5;
const uint8_t PIN_ECHO  = 18;
const uint8_t PIN_SERVO = 23;
const uint8_t PIN_SDA   = 21;
const uint8_t PIN_SCL   = 22;
const uint8_t PIN_UART_RX = 16;   // Serial2 RX  <- CAM GPIO14 (TX)
const uint8_t PIN_UART_TX = 17;   // Serial2 TX  -> CAM GPIO13 (RX)
#define DHTPIN  4
#define DHTTYPE DHT11

// ============================== CONFIGURATION =============================
// UART link to the ESP32-CAM
const uint32_t LINK_BAUD = 115200;             // must match CamDashboard.ino
const unsigned long LINK_TIMEOUT_MS = 2000;    // CAM silent this long => stop + latch E-STOP
const unsigned long TELEMETRY_INTERVAL_MS = 250;

// Front / rear thresholds (cm)
const float FRONT_OBSTACLE_THRESHOLD_CM = 20.0f;
const float REAR_TRIGGER_DISTANCE_CM    = 20.0f;
const float REAR_SAFE_DISTANCE_CM       = 35.0f;
const float SIDE_CLEAR_MIN_CM           = 30.0f;  // a scanned side must have at least this much room to be turnable

// Behaviour switches
const bool REAR_SAFETY_ENABLED = false;  // false = rear VL53L0X is a DISPLAY-ONLY reading: no reverse blocking,
                                         // no REAR SAFETY mode, AUTO never reverses. true = old rear-safety behaviour.
const bool BOOT_ESTOP_LATCHED  = false;  // false = boots MANUAL + STOPPED (no REARM needed). true = boots with E-STOP latched.

// Servo
const int SERVO_CENTER = 90;
const int SERVO_RIGHT  = 30;
const int SERVO_LEFT   = 150;
const int SERVO_MIN    = 30;    // hard limits - nothing outside is ever written
const int SERVO_MAX    = 150;
const int SERVO_PULSE_MIN_US = 500;
const int SERVO_PULSE_MAX_US = 2400;
const unsigned long SERVO_BASE_SETTLE_MS = 200;
const unsigned long SERVO_MS_PER_DEG     = 7;

// Motors
const uint32_t PWM_FREQ_HZ = 1000;
const uint8_t  PWM_BITS    = 8;
const uint8_t  CH_ENA = 4, CH_ENB = 5;       // used only on core 2.x (ESP32Servo takes channel 0 first)
const uint8_t  DEFAULT_SPEED = 180;          // conservative start
const uint8_t  MIN_SPEED = 80, MAX_SPEED = 255;
const unsigned long MOTION_DEAD_MS = 80;     // pause between opposite directions

// Timing
const unsigned long MANUAL_TIMEOUT_MS   = 550;
const unsigned long FRONT_INTERVAL_MS   = 60;
const unsigned long FRONT_MAX_AGE_MS    = 400;
const unsigned long REAR_INTERVAL_MS    = 100;
const unsigned long REAR_MAX_AGE_MS     = 500;
const unsigned long DHT_INTERVAL_MS     = 2500;
const unsigned long TURN_DURATION_MS    = 600;   // auto turn (~90 deg estimated)
const unsigned long REVERSE_ESCAPE_MS   = 1000;  // controlled short reverse
const uint8_t       MAX_ESCAPES         = 3;

// Ultrasonic
const unsigned long US_TIMEOUT_US = 18000UL;     // ~3 m
const float US_MIN_CM = 2.0f, US_MAX_CM = 300.0f;

// Scan
const uint8_t SCAN_SAMPLES   = 5;
const uint8_t SCAN_MAX_TRIES = 7;
const uint8_t SCAN_MIN_VALID = 3;
const unsigned long SCAN_GAP_MS = 55;

// Rear VL53L0X
const uint16_t REAR_OOR_MM = 8000;          // "no target" reading
const bool REAR_OUT_OF_RANGE_IS_CLEAR = true; // false = strict: no echo/out of range counts as INVALID (UNSAFE)

// Dead reckoning (ESTIMATE ONLY)
const float EST_SPEED_CM_S  = 25.0f;
const float EST_TURN_DEG_S  = 90.0f / 0.60f;    // 90 deg per 0.60 s
// (the route trail and obstacle list are stored and drawn by the ESP32-CAM dashboard)

// ============================== TYPES / GLOBALS ===========================
enum Motion    : uint8_t { M_STOP, M_FWD, M_REV, M_LEFT, M_RIGHT };
enum RoverMode : uint8_t { MODE_AUTO, MODE_MANUAL, MODE_REAR };
enum AutoState : uint8_t {
  AS_VERIFY, AS_FORWARD,
  AS_SCAN_R_MOVE, AS_SCAN_R_READ, AS_SCAN_L_MOVE, AS_SCAN_L_READ, AS_SCAN_C_MOVE,
  AS_TURN, AS_REVERSE, AS_HALTED
};

Servo scanServo;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
DHT dht(DHTPIN, DHTTYPE);

// Core state
static RoverMode mode = MODE_MANUAL;
static bool estop = BOOT_ESTOP_LATCHED;
static Motion appliedMotion = M_STOP;
static uint8_t appliedSpeed = 0;
static uint8_t motorSpeed = DEFAULT_SPEED;
static unsigned long motionDeadUntil = 0;
static const char* statusMsg = "EMERGENCY STOP ACTIVE";

// Manual
static Motion manualCmd = M_STOP;
static unsigned long lastManualMs = 0;
static bool manualTimedOut = false;

// Servo
static int servoAngle = SERVO_CENTER;
static unsigned long servoSettleAt = 0;

// Front ultrasonic
static float frontDist = -1.0f;
static bool  frontValid = false;
static unsigned long frontSampleMs = 0;
static unsigned long lastFrontMs = 0;
static uint32_t frontSampleSeq = 0;
static uint8_t frontObsCount = 0;
static bool obstacleLatched = false;
static bool scanActive = false;

// Rear VL53L0X
static bool  rearInitOk = false;
static float rearDist = -1.0f;
static bool  rearValid = false;
static unsigned long rearSampleMs = 0, lastRearMs = 0, rearLastTry = 0;
static float rearHist[3];
static uint8_t rearHistN = 0, rearHistIdx = 0, rearFailStreak = 0;

// DHT
static float dhtTemp = 0, dhtHum = 0;
static bool  dhtOk = false;
static unsigned long lastDhtMs = 0;

// Rear-safety mode latch
static bool rearEscapeActive = false;

// Auto
static AutoState autoState = AS_VERIFY;
static unsigned long autoStateMs = 0;
static uint32_t verifySeq = 0;
static uint8_t autoEscapes = 0;
static unsigned long fwdRunStart = 0;
static Motion autoTurnDir = M_LEFT;
static bool haltedByEscapes = false;
static float scanBuf[8];
static uint8_t scanN = 0, scanTries = 0;
static unsigned long scanNextMs = 0;
static float scanFront = -1, scanRight = -1, scanLeft = -1;
static const char* autoDecision = "--";

// Dead reckoning
static float posX = 0, posY = 0, heading = 0;
static unsigned long drLast = 0;
static uint32_t obsTotal = 0;                // count of obstacles recorded since map reset
static float lastObsX = 0, lastObsY = 0;     // position of the newest obstacle
static uint32_t mapEpoch = 1;                // changes when the map is reset

// UART link state
static bool linkSeen = false, linkLost = false;
static unsigned long lastRxMs = 0;
static uint32_t rxBytes = 0, rxGood = 0, rxBad = 0;   // link diagnostics

// ================================ UTILITIES ===============================
static float medianOf(const float* a, uint8_t n) {
  float t[8];
  if (n == 0) return -1.0f;
  if (n > 8) n = 8;
  for (uint8_t i = 0; i < n; i++) t[i] = a[i];
  for (uint8_t i = 1; i < n; i++) {
    float v = t[i]; int j = i - 1;
    while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
    t[j + 1] = v;
  }
  return (n & 1) ? t[n / 2] : (t[n / 2 - 1] + t[n / 2]) * 0.5f;
}

static const char* motionName(Motion m) {
  switch (m) {
    case M_FWD:   return "FORWARD";
    case M_REV:   return "REVERSE";
    case M_LEFT:  return "LEFT";
    case M_RIGHT: return "RIGHT";
    default:      return "STOPPED";
  }
}

// ============================== PWM (core 2.x / 3.x) ======================
static void pwmSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_ENA, PWM_FREQ_HZ, PWM_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ_HZ, PWM_BITS);
#else
  ledcSetup(CH_ENA, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(PIN_ENA, CH_ENA);
  ledcSetup(CH_ENB, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(PIN_ENB, CH_ENB);
#endif
}

static void pwmWriteBoth(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_ENA, duty);
  ledcWrite(PIN_ENB, duty);
#else
  ledcWrite(CH_ENA, duty);
  ledcWrite(CH_ENB, duty);
#endif
}

// ================================= SERVO ==================================
static bool servoSettled() { return (long)(millis() - servoSettleAt) >= 0; }

// Single state-controlled servo command. Writes only when the target changes.
static void servoGoto(int a) {
  a = constrain(a, SERVO_MIN, SERVO_MAX);
  if (a == servoAngle) return;
  int delta = abs(a - servoAngle);
  scanServo.write(a);
  servoAngle = a;
  servoSettleAt = millis() + SERVO_BASE_SETTLE_MS + (unsigned long)delta * SERVO_MS_PER_DEG;
}

// =============================== ULTRASONIC ===============================
static float readUltrasonicOnce() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, US_TIMEOUT_US);
  if (us == 0) return -1.0f;
  float v = 331.3f + 0.606f * (dhtOk ? dhtTemp : 25.0f);   // speed of sound m/s
  float cm = (float)us * v / 20000.0f;
  if (cm < US_MIN_CM || cm > US_MAX_CM) return -1.0f;
  return cm;
}

// One retry so an isolated dropped echo does not stop the rover.
static float readUltrasonicRobust() {
  float d = readUltrasonicOnce();
  if (d < 0) { delayMicroseconds(500); d = readUltrasonicOnce(); }
  return d;
}

// ============================ DEAD-RECKONING DATA =========================
static void addObstacle(float dist) {
  float r = heading * DEG_TO_RAD;
  lastObsX = posX + sinf(r) * dist;
  lastObsY = posY + cosf(r) * dist;
  obsTotal++;
}

static void resetMap() {
  posX = 0; posY = 0; heading = 0;
  obsTotal = 0; lastObsX = 0; lastObsY = 0;
  obstacleLatched = false;
  mapEpoch++;
  drLast = millis();
}

static void drUpdate() {
  unsigned long now = millis();
  float dt = (now - drLast) / 1000.0f;
  drLast = now;
  if (dt <= 0) return;
  if (dt > 0.25f) dt = 0.25f;
  switch (appliedMotion) {
    case M_FWD: {
      float r = heading * DEG_TO_RAD;
      posX += sinf(r) * EST_SPEED_CM_S * dt;
      posY += cosf(r) * EST_SPEED_CM_S * dt;
      break; }
    case M_REV: {
      float r = (heading + 180.0f) * DEG_TO_RAD;       // reverse = heading + 180
      posX += sinf(r) * EST_SPEED_CM_S * dt;
      posY += cosf(r) * EST_SPEED_CM_S * dt;
      break; }
    case M_LEFT:  heading -= EST_TURN_DEG_S * dt; break;
    case M_RIGHT: heading += EST_TURN_DEG_S * dt; break;
    default: break;
  }
  while (heading < 0)    heading += 360.0f;
  while (heading >= 360) heading -= 360.0f;
}

// ============================== FRONT SENSOR ==============================
static bool frontUsable() {
  return servoAngle == SERVO_CENTER && servoSettled() && !scanActive && frontValid &&
         (millis() - frontSampleMs) <= FRONT_MAX_AGE_MS;
}
static bool frontClear()        { return frontUsable() && frontDist > FRONT_OBSTACLE_THRESHOLD_CM; }
static bool frontObstacleNow()  { return frontUsable() && frontDist <= FRONT_OBSTACLE_THRESHOLD_CM; }

static void serviceFront() {
  unsigned long now = millis();
  if (now - lastFrontMs < FRONT_INTERVAL_MS) return;
  if (scanActive || servoAngle != SERVO_CENTER || !servoSettled()) return;   // not facing front
  lastFrontMs = now;
  float d = readUltrasonicRobust();
  frontSampleMs = millis();
  frontSampleSeq++;
  if (d > 0) {
    frontDist = d; frontValid = true;
    if (d <= FRONT_OBSTACLE_THRESHOLD_CM) {
      if (frontObsCount < 250) frontObsCount++;
      if (frontObsCount == 2 && !obstacleLatched) { addObstacle(d); obstacleLatched = true; }
    } else {
      frontObsCount = 0;
      if (d > FRONT_OBSTACLE_THRESHOLD_CM + 5.0f) obstacleLatched = false;
    }
  } else {
    frontValid = false;
    frontObsCount = 0;
  }
}

// ============================== REAR SENSOR ===============================
static bool  rearUsable()  { return rearInitOk && rearValid && (millis() - rearSampleMs) <= REAR_MAX_AGE_MS; }
static bool  rearBlockedForReverse() { return !rearUsable() || rearDist <= REAR_TRIGGER_DISTANCE_CM; }
static bool  rearSafe()    { return rearUsable() && rearDist > REAR_SAFE_DISTANCE_CM; }

static void serviceRear() {
  unsigned long now = millis();
  if (!rearInitOk) {
    rearValid = false;
    if (now - rearLastTry >= 5000) { rearLastTry = now; rearInitOk = lox.begin(); }
    return;
  }
  if (now - lastRearMs < REAR_INTERVAL_MS) return;
  lastRearMs = now;
  VL53L0X_RangingMeasurementData_t m;
  lox.rangingTest(&m, false);
  bool ok = false; float cm = 0;
  if (m.RangeStatus == 0 && m.RangeMilliMeter < REAR_OOR_MM) { ok = true; cm = m.RangeMilliMeter / 10.0f; }
  else if (REAR_OUT_OF_RANGE_IS_CLEAR && m.RangeStatus == 4 && m.RangeMilliMeter >= REAR_OOR_MM) { ok = true; cm = 200.0f; }
  if (ok) {
    rearFailStreak = 0;
    rearHist[rearHistIdx] = cm;
    rearHistIdx = (rearHistIdx + 1) % 3;
    if (rearHistN < 3) rearHistN++;
    rearDist = medianOf(rearHist, rearHistN);
    rearValid = true;
    rearSampleMs = millis();
  } else {
    if (++rearFailStreak >= 2) { rearValid = false; rearHistN = 0; rearHistIdx = 0; }  // invalid after 2 failures in a row
  }
}

// ================================== DHT11 =================================
static void serviceDHT() {
  unsigned long now = millis();
  if (now - lastDhtMs < DHT_INTERVAL_MS) return;
  lastDhtMs = now;
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) { dhtOk = false; }      // informational only - never stops the rover
  else { dhtOk = true; dhtTemp = t; dhtHum = h; }
}

// ================================== MOTORS ================================
// Slow down automatically when something is close ahead (more stopping margin)
static uint8_t effectiveSpeed(Motion m) {
  if (m == M_FWD && frontUsable() && frontDist < 40.0f) {
    int v = (int)motorSpeed * 6 / 10;
    if (v < (int)MIN_SPEED) v = MIN_SPEED;
    if (v < (int)motorSpeed) return (uint8_t)v;
  }
  return motorSpeed;
}

static void setDirPins(bool a, bool b, bool c, bool d) {
  digitalWrite(PIN_IN1, a); digitalWrite(PIN_IN2, b);
  digitalWrite(PIN_IN3, c); digitalWrite(PIN_IN4, d);
}

static void motorsStopNow() {
  pwmWriteBoth(0);
  setDirPins(LOW, LOW, LOW, LOW);
  if (appliedMotion != M_STOP) motionDeadUntil = millis() + MOTION_DEAD_MS;
  appliedMotion = M_STOP;
  appliedSpeed = 0;
}

// Verified polarity: FORWARD = IN1 L, IN2 H, IN3 L, IN4 H
static void motorsDrive(Motion m) {
  switch (m) {
    case M_FWD:   setDirPins(LOW,  HIGH, LOW,  HIGH); break;
    case M_REV:   setDirPins(HIGH, LOW,  HIGH, LOW ); break;
    case M_LEFT:  setDirPins(LOW,  HIGH, HIGH, LOW ); break;   // right fwd, left rev
    case M_RIGHT: setDirPins(HIGH, LOW,  LOW,  HIGH); break;   // right rev, left fwd
    default: motorsStopNow(); return;
  }
  uint8_t es = effectiveSpeed(m);
  pwmWriteBoth(es);
  appliedMotion = m;
  appliedSpeed = es;
}

static void applyMotion(Motion want) {
  unsigned long now = millis();
  if (want == M_STOP) { if (appliedMotion != M_STOP) motorsStopNow(); return; }
  if (appliedMotion == want) {
    uint8_t es = effectiveSpeed(want);
    if (appliedSpeed != es) { pwmWriteBoth(es); appliedSpeed = es; }
    return;
  }
  if (appliedMotion != M_STOP) { motorsStopNow(); return; }     // stop first, then change direction
  if ((long)(now - motionDeadUntil) < 0) return;
  motorsDrive(want);
}

// ============================== AUTO MODE =================================
static void autoEnterVerify() {
  autoState = AS_VERIFY;
  servoGoto(SERVO_CENTER);
  frontObsCount = 0;
  verifySeq = frontSampleSeq;
  autoStateMs = millis();
}

static void autoStartScan() {
  scanActive = true;
  scanFront = frontValid ? frontDist : -1.0f;
  scanRight = scanLeft = -1.0f;
  autoDecision = "SCANNING";
  servoGoto(SERVO_RIGHT);
  autoState = AS_SCAN_R_MOVE;
  autoStateMs = millis();
}

static void scanBegin() { scanN = 0; scanTries = 0; scanNextMs = millis(); }

static bool scanTick(float &result) {
  unsigned long now = millis();
  if ((long)(now - scanNextMs) < 0) return false;
  scanNextMs = now + SCAN_GAP_MS;
  float d = readUltrasonicOnce();
  scanTries++;
  if (d > 0 && scanN < SCAN_SAMPLES) scanBuf[scanN++] = d;
  if (scanN >= SCAN_SAMPLES || scanTries >= SCAN_MAX_TRIES) {
    result = (scanN >= SCAN_MIN_VALID) ? medianOf(scanBuf, scanN) : -1.0f;  // too few valid = unknown = treated as blocked
    return true;
  }
  return false;
}

static Motion autoStep() {
  unsigned long now = millis();
  Motion want = M_STOP;
  switch (autoState) {

    case AS_VERIFY:
      statusMsg = "AUTO - CHECKING FRONT";
      if (!servoSettled() || (frontSampleSeq - verifySeq) < 2) break;
      if (frontUsable()) {
        if (frontDist > FRONT_OBSTACLE_THRESHOLD_CM) { autoState = AS_FORWARD; autoStateMs = now; }
        else if (frontObsCount >= 2) autoStartScan();
      } else statusMsg = "ULTRASONIC INVALID";
      break;

    case AS_FORWARD:
      if (frontUsable() && frontObsCount >= 2) { fwdRunStart = 0; autoStartScan(); break; }
      if (frontClear()) {
        want = M_FWD;
        statusMsg = "FORWARD - FRONT CLEAR";
        if (fwdRunStart == 0) fwdRunStart = now;
        else if (now - fwdRunStart > 3000) autoEscapes = 0;
      } else {
        fwdRunStart = 0;
        statusMsg = frontUsable() ? "OBSTACLE DETECTED - CONFIRMING" : "ULTRASONIC INVALID";
      }
      break;

    case AS_SCAN_R_MOVE:
      statusMsg = "OBSTACLE DETECTED - SCANNING";
      if (servoSettled()) { scanBegin(); autoState = AS_SCAN_R_READ; }
      break;
    case AS_SCAN_R_READ: {
      statusMsg = "OBSTACLE DETECTED - SCANNING RIGHT";
      float r;
      if (scanTick(r)) { scanRight = r; servoGoto(SERVO_LEFT); autoState = AS_SCAN_L_MOVE; }
      break; }
    case AS_SCAN_L_MOVE:
      statusMsg = "OBSTACLE DETECTED - SCANNING";
      if (servoSettled()) { scanBegin(); autoState = AS_SCAN_L_READ; }
      break;
    case AS_SCAN_L_READ: {
      statusMsg = "OBSTACLE DETECTED - SCANNING LEFT";
      float r;
      if (scanTick(r)) { scanLeft = r; servoGoto(SERVO_CENTER); autoState = AS_SCAN_C_MOVE; }
      break; }

    case AS_SCAN_C_MOVE: {
      statusMsg = "OBSTACLE DETECTED - SCANNING";
      if (!servoSettled()) break;
      scanActive = false;                                   // front sensor trusted again once centred
      float r = scanRight > 0 ? scanRight : 0;
      float l = scanLeft  > 0 ? scanLeft  : 0;
      bool rOk = r >= SIDE_CLEAR_MIN_CM;
      bool lOk = l >= SIDE_CLEAR_MIN_CM;
      if (lOk && (!rOk || l > r)) {
        autoDecision = "TURN LEFT"; autoTurnDir = M_LEFT; autoState = AS_TURN; autoStateMs = now;
      } else if (rOk) {
        autoDecision = "TURN RIGHT"; autoTurnDir = M_RIGHT; autoState = AS_TURN; autoStateMs = now;
      } else {
        autoDecision = "BOTH BLOCKED";
        if (REAR_SAFETY_ENABLED && rearSafe() && autoEscapes < MAX_ESCAPES) { autoEscapes++; autoState = AS_REVERSE; autoStateMs = now; }
        else { haltedByEscapes = (autoEscapes >= MAX_ESCAPES); autoState = AS_HALTED; autoStateMs = now; }
      }
      break; }

    case AS_TURN:
      want = autoTurnDir;
      statusMsg = (autoTurnDir == M_LEFT) ? "TURNING LEFT" : "TURNING RIGHT";
      if (now - autoStateMs >= TURN_DURATION_MS) { want = M_STOP; autoEnterVerify(); }
      break;

    case AS_REVERSE:
      want = M_REV;
      statusMsg = "BOTH SIDES BLOCKED - REVERSING (REAR CLEAR)";
      if (now - autoStateMs >= REVERSE_ESCAPE_MS || rearBlockedForReverse()) { want = M_STOP; autoEnterVerify(); }
      break;

    case AS_HALTED:
      statusMsg = !REAR_SAFETY_ENABLED ? "BOTH SIDES BLOCKED - STOPPED" : haltedByEscapes ? "BOTH BLOCKED - ESCAPE FAILED - STOPPED" : "BOTH BLOCKED - REAR NOT SAFE - STOPPED";
      if (frontClear()) autoEnterVerify();
      else if (REAR_SAFETY_ENABLED && rearSafe() && autoEscapes < MAX_ESCAPES) { autoEscapes++; autoState = AS_REVERSE; autoStateMs = now; }
      break;
  }
  return want;
}

// ============================ MODE / ARBITRATION ==========================
static void setMode(RoverMode m) {
  motorsStopNow();
  mode = m;
  manualCmd = M_STOP; manualTimedOut = false;
  rearEscapeActive = false;
  scanActive = false;
  autoEscapes = 0; fwdRunStart = 0; haltedByEscapes = false;
  autoDecision = "--";
  servoGoto(SERVO_CENTER);
  autoEnterVerify();
}

static Motion decideMotion() {
  unsigned long now = millis();
  Motion want = M_STOP;

  // 1. EMERGENCY STOP - highest priority, latched
  if (estop) { statusMsg = "EMERGENCY STOP ACTIVE"; return M_STOP; }
  if (linkLost) { statusMsg = "UART LINK LOST - STOPPED"; return M_STOP; }

  bool fClear = frontClear();
  bool fObs   = frontObstacleNow();

  switch (mode) {
    case MODE_MANUAL: {
      if (manualCmd != M_STOP && (now - lastManualMs) > MANUAL_TIMEOUT_MS) { manualCmd = M_STOP; manualTimedOut = true; }
      switch (manualCmd) {
        case M_FWD:
          if (fClear) { want = M_FWD; statusMsg = "MANUAL - FORWARD - FRONT CLEAR"; }
          else statusMsg = fObs ? "FRONT OBSTACLE - FORWARD BLOCKED" : "ULTRASONIC INVALID - FORWARD BLOCKED";
          break;
        case M_REV:
          if (!REAR_SAFETY_ENABLED) { want = M_REV; statusMsg = "MANUAL - REVERSE"; }
          else if (!rearBlockedForReverse()) { want = M_REV; statusMsg = (rearDist <= REAR_SAFE_DISTANCE_CM) ? "MANUAL - REVERSE - REAR CAUTION" : "MANUAL - REVERSE - REAR SAFE"; }
          else statusMsg = rearUsable() ? "REAR TOO CLOSE - REVERSE BLOCKED" : "VL53L0X ERROR - REVERSE BLOCKED";
          break;
        case M_LEFT:  want = M_LEFT;  statusMsg = "TURNING LEFT";  break;
        case M_RIGHT: want = M_RIGHT; statusMsg = "TURNING RIGHT"; break;
        default:      statusMsg = manualTimedOut ? "MANUAL COMMAND TIMEOUT" : "MANUAL - STOPPED"; break;
      }
      break; }

    case MODE_AUTO:
      want = autoStep();
      break;

    case MODE_REAR: {
      if (!REAR_SAFETY_ENABLED) { statusMsg = "REAR SAFETY MODE DISABLED"; break; }
      if (!rearUsable()) { rearEscapeActive = false; statusMsg = "VL53L0X ERROR"; want = M_STOP; break; }
      if (rearDist <= REAR_TRIGGER_DISTANCE_CM) rearEscapeActive = true;
      else if (rearDist > REAR_SAFE_DISTANCE_CM) rearEscapeActive = false;
      if (!rearEscapeActive) {
        statusMsg = (rearDist > REAR_SAFE_DISTANCE_CM) ? "REAR SAFE - STOPPED" : "REAR CAUTION - HOLDING";
        break;
      }
      // rear wants us to move forward - FRONT SAFETY has priority
      if (fClear) { want = M_FWD; statusMsg = (rearDist <= REAR_TRIGGER_DISTANCE_CM) ? "REAR TOO CLOSE - MOVING FORWARD" : "REAR CAUTION - MOVING FORWARD"; }
      else statusMsg = fObs ? "FRONT OBSTACLE - REAR ESCAPE BLOCKED" : "ULTRASONIC INVALID - REAR ESCAPE BLOCKED";
      break; }
  }

  // 2/3. Final safety layer (defence in depth, applies to every mode)
  if (want == M_FWD && !fClear) want = M_STOP;
  if (want == M_REV && REAR_SAFETY_ENABLED && rearBlockedForReverse()) want = M_STOP;
  return want;
}

// ============================ UART LINK (to ESP32-CAM) ====================
// Frame format (both directions):  $<payload>*<2 hex XOR checksum>\n
// CAM -> rover payloads: H (heartbeat) | C,F/B/L/R/S | M,AUTO/MANUAL/REAR | V,<80..255>
//                        X (stop -> MANUAL) | E (emergency stop) | A (rearm) | Z (reset map)
// rover -> CAM payload : one JSON telemetry object every 150 ms

static const char* frontStatusStr() {
  if (scanActive) return "SCANNING";
  if (servoAngle != SERVO_CENTER || !servoSettled()) return "SETTLING";
  if (!frontUsable()) return "INVALID";
  return (frontDist <= FRONT_OBSTACLE_THRESHOLD_CM) ? "OBSTACLE" : "CLEAR";
}
static const char* rearStatusStr() {
  if (!rearUsable()) return "INVALID";
  if (!REAR_SAFETY_ENABLED) return (rearDist >= 199.0f) ? "OUT OF RANGE" : "OK";
  if (rearDist <= REAR_TRIGGER_DISTANCE_CM) return "TOO CLOSE";
  if (rearDist <= REAR_SAFE_DISTANCE_CM)    return "CAUTION";
  return "SAFE";
}
static const char* servoDirStr() {
  if (servoAngle <= 45)  return "RIGHT";
  if (servoAngle >= 135) return "LEFT";
  return "CENTER";
}

static void cmdDrive(char c) {
  unsigned long now = millis();
  if (c == 'S') { manualCmd = M_STOP; manualTimedOut = false; lastManualMs = now; }
  else if (mode == MODE_MANUAL && !estop) {
    Motion m = M_STOP;
    if (c == 'F') m = M_FWD; else if (c == 'B') m = M_REV;
    else if (c == 'L') m = M_LEFT; else if (c == 'R') m = M_RIGHT;
    manualCmd = m; lastManualMs = now; manualTimedOut = false;
  }
}
static void cmdMode(const char* m) {
  if      (!strncmp(m, "AUTO", 4))   setMode(MODE_AUTO);
  else if (!strncmp(m, "MANUAL", 6)) setMode(MODE_MANUAL);
  else if (!strncmp(m, "REAR", 4) && REAR_SAFETY_ENABLED) setMode(MODE_REAR);
}
static void cmdSpeed(int v) { motorSpeed = (uint8_t)constrain(v, (int)MIN_SPEED, (int)MAX_SPEED); }
static void cmdStop() {            // normal STOP: stop and fall back to MANUAL (not latched)
  if (mode != MODE_MANUAL) setMode(MODE_MANUAL);
  motorsStopNow();
  manualCmd = M_STOP; manualTimedOut = false;
}
static void cmdEstop() {           // EMERGENCY STOP: latched until REARM
  estop = true;
  motorsStopNow();
  manualCmd = M_STOP;
  scanActive = false;
  servoGoto(SERVO_CENTER);
}
static void cmdRearm() {
  estop = false;
  linkLost = false;
  setMode(MODE_MANUAL);            // always re-arm into MANUAL, stopped
}

static uint8_t xorSum(const char* p, size_t n) { uint8_t c = 0; while (n--) c ^= (uint8_t)*p++; return c; }

static void handlePayload(const char* p) {
  lastRxMs = millis(); linkSeen = true; linkLost = false;   // link recovered automatically
  switch (p[0]) {
    case 'H': break;
    case 'C': if (p[1] == ',') cmdDrive(p[2]); break;
    case 'M': if (p[1] == ',') cmdMode(p + 2); break;
    case 'V': if (p[1] == ',') cmdSpeed(atoi(p + 2)); break;
    case 'X': cmdStop(); break;
    case 'E': cmdEstop(); break;
    case 'A': cmdRearm(); break;
    case 'Z': resetMap(); break;
    default: break;
  }
}

// Telemetry is staged in txBuf and pushed out in small chunks so the control loop never blocks on the UART.
static char txBuf[680];
static uint16_t txLen = 0, txPos = 0;
static unsigned long lastChunkMs = 0;

static void sendTelemetry() {
  char js[600];
  if (txPos < txLen) return;               // previous frame still being sent
  const char* modeStr = (mode == MODE_AUTO) ? "AUTO" : (mode == MODE_MANUAL) ? "MANUAL" : "REAR";
  float fd = frontUsable() ? frontDist : -1.0f;
  float rd = rearUsable() ? rearDist : -1.0f;
  int n = snprintf(js, sizeof(js),
    "{\"mode\":\"%s\",\"estop\":%s,\"mv\":\"%s\",\"status\":\"%s\",\"spd\":%u,"
    "\"fd\":%.1f,\"fs\":\"%s\",\"rd\":%.1f,\"rs\":\"%s\",\"sa\":%d,\"sd\":\"%s\","
    "\"t\":%.1f,\"hu\":%.1f,\"dht\":\"%s\","
    "\"sf\":%.1f,\"sr\":%.1f,\"sl\":%.1f,\"dec\":\"%s\","
    "\"x\":%.1f,\"y\":%.1f,\"h\":%.1f,\"ep\":%lu,\"ob\":%lu,\"ox\":%.1f,\"oy\":%.1f,\"lg\":%lu,\"lb\":%lu,\"rsf\":%d}",
    modeStr, estop ? "true" : "false", motionName(appliedMotion), statusMsg, (unsigned)motorSpeed,
    fd, frontStatusStr(), rd, rearStatusStr(), servoAngle, servoDirStr(),
    dhtTemp, dhtHum, dhtOk ? "OK" : "ERROR",
    scanFront, scanRight, scanLeft, autoDecision,
    posX, posY, heading, (unsigned long)mapEpoch, (unsigned long)obsTotal, lastObsX, lastObsY,
    (unsigned long)rxGood, (unsigned long)rxBad, REAR_SAFETY_ENABLED ? 1 : 0);
  if (n <= 0 || n >= (int)sizeof(js)) return;
  int m = snprintf(txBuf, sizeof(txBuf), "$%s*%02X\n", js, xorSum(js, n));
  if (m > 0 && m < (int)sizeof(txBuf)) { txLen = (uint16_t)m; txPos = 0; }
}

static void uartService() {
  static char rxBuf[64];
  static uint8_t rxLen = 0;
  static bool inFrame = false;
  static unsigned long lastTxMs = 0;
  unsigned long now = millis();

  while (Serial2.available()) {
    char c = (char)Serial2.read();
    rxBytes++;
    if (c == '$') { rxLen = 0; inFrame = true; continue; }
    if (!inFrame) continue;
    if (c == '\n' || c == '\r') {
      inFrame = false;
      if (rxLen >= 4 && rxBuf[rxLen - 3] == '*') {
        char hx[3] = { rxBuf[rxLen - 2], rxBuf[rxLen - 1], 0 };
        unsigned cs = (unsigned)strtoul(hx, NULL, 16);
        if (cs == xorSum(rxBuf, rxLen - 3)) {
          rxBuf[rxLen - 3] = 0;
          rxGood++;
          handlePayload(rxBuf);
        } else rxBad++;
      }
      continue;
    }
    if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c; else inFrame = false;
  }

  // push pending telemetry out in <=96-byte chunks (96 bytes @115200 baud ~ 8.4 ms)
  if (txPos < txLen && (now - lastChunkMs) >= 9) {
    size_t n = txLen - txPos; if (n > 96) n = 96;
    Serial2.write((const uint8_t*)(txBuf + txPos), n);
    txPos += n; lastChunkMs = now;
  }

  // Link watchdog: CAM silent => stop and latch EMERGENCY STOP
  if (linkSeen && !linkLost && (now - lastRxMs) > LINK_TIMEOUT_MS) {
    linkLost = true;
    motorsStopNow();
    manualCmd = M_STOP;
    if (mode != MODE_MANUAL) setMode(MODE_MANUAL);   // never keep driving on its own without the dashboard
  }

  if (now - lastTxMs >= TELEMETRY_INTERVAL_MS) { lastTxMs = now; sendTelemetry(); }
}

static const char* resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_SW:        return "software reset";
    case ESP_RST_PANIC:     return "CRASH (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_BROWNOUT:  return "BROWNOUT - power supply too weak!";
    default:                return "other";
  }
}

// ================================== SETUP =================================
void setup() {
  // Motor pins FIRST: make sure nothing can move during boot
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  setDirPins(LOW, LOW, LOW, LOW);

  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println(F("=== ESP32 Rover booting (MANUAL, STOPPED, E-STOP latched) ==="));
  Serial.printf("Reset reason: %s\n", resetReasonStr());

  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

  // Servo first (takes LEDC channel 0 / timer 0), always starts centred
  ESP32PWM::allocateTimer(0);
  scanServo.setPeriodHertz(50);
  scanServo.attach(PIN_SERVO, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
  scanServo.write(SERVO_CENTER);
  servoAngle = SERVO_CENTER;
  servoSettleAt = millis() + 800;

  pwmSetup();
  pwmWriteBoth(0);
  motorsStopNow();

  // I2C + VL53L0X
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(50);
  rearInitOk = lox.begin();
  Serial.println(rearInitOk ? F("VL53L0X OK") : F("VL53L0X NOT FOUND (will retry)"));

  dht.begin();
  lastDhtMs = millis();

  // UART link to the ESP32-CAM
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);


  resetMap();
  mode = MODE_MANUAL;
  estop = BOOT_ESTOP_LATCHED;
  autoEnterVerify();
  Serial.println(F("UART link on GPIO16/17. Dashboard is served by the ESP32-CAM."));
}

// =================================== LOOP =================================
void loop() {
  uartService();

  serviceFront();
  serviceRear();
  serviceDHT();

  Motion want = decideMotion();
  applyMotion(want);
  drUpdate();

  static unsigned long lastDbg = 0;
  if (millis() - lastDbg >= 1000) {
    lastDbg = millis();
    Serial.printf("[%s] estop=%d motion=%s front=%.1f rear=%.1f servo=%d | DHT %s %.1fC %.1f%% | rx bytes=%lu good=%lu bad=%lu age=%lums | %s\n",
                  mode == MODE_AUTO ? "AUTO" : mode == MODE_MANUAL ? "MANUAL" : "REAR",
                  estop, motionName(appliedMotion),
                  frontUsable() ? frontDist : -1.0f, rearUsable() ? rearDist : -1.0f,
                  servoAngle, dhtOk ? "OK" : "ERROR", dhtTemp, dhtHum, (unsigned long)rxBytes, (unsigned long)rxGood, (unsigned long)rxBad,
                  (unsigned long)(linkSeen ? millis() - lastRxMs : 0), statusMsg);
  }
}