#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <ESP32Servo.h>

// =====================================================
// PIN DEFINITIONS
// =====================================================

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

// Servo positions
#define SERVO_CENTER 90
#define SERVO_RIGHT  30
#define SERVO_LEFT   150

// =====================================================
// SENSOR OBJECTS
// =====================================================

Adafruit_VL53L0X vl53 = Adafruit_VL53L0X();
Adafruit_BMP280 bmp;

DHT dht(DHT_PIN, DHT_TYPE);

Servo servo;

// =====================================================
// SENSOR STATUS
// =====================================================

bool vl53OK = false;
bool bmpOK = false;

// =====================================================
// TIMERS
// =====================================================

unsigned long lastDistance = 0;
unsigned long lastEnvironment = 0;
unsigned long lastServo = 0;

// =====================================================
// HC-SR04 READING
// =====================================================

float readUltrasonic() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  float distance = duration * 0.0343 / 2.0;

  return distance;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("==============================================");
  Serial.println("       ESP32 ROVER FULL SENSOR TEST");
  Serial.println("==============================================");

  // ---------------------------------------------------
  // HC-SR04
  // ---------------------------------------------------

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  Serial.println();
  Serial.println("[1] HC-SR04");
  Serial.println("    TRIG : GPIO 5");
  Serial.println("    ECHO : GPIO 18");
  Serial.println("    Status: READY");

  // ---------------------------------------------------
  // I2C
  // ---------------------------------------------------

  Wire.begin(SDA_PIN, SCL_PIN);

  Serial.println();
  Serial.println("[2] I2C BUS");
  Serial.println("    SDA : GPIO 21");
  Serial.println("    SCL : GPIO 22");

  // ---------------------------------------------------
  // VL53L0X
  // ---------------------------------------------------

  Serial.println();
  Serial.println("[3] VL53L0X");

  if (vl53.begin()) {

    vl53OK = true;

    Serial.println("    FOUND!");
    Serial.println("    Address: 0x29");

  } else {

    Serial.println("    NOT FOUND!");
    Serial.println("    Check SDA/SCL/VCC/GND");
  }

  // ---------------------------------------------------
  // BMP280
  // ---------------------------------------------------

  Serial.println();
  Serial.println("[4] BMP280");

  // Try address 0x76 first
  if (bmp.begin(0x76)) {

    bmpOK = true;

    Serial.println("    FOUND!");
    Serial.println("    Address: 0x76");

  }
  // Try address 0x77
  else if (bmp.begin(0x77)) {

    bmpOK = true;

    Serial.println("    FOUND!");
    Serial.println("    Address: 0x77");

  }
  else {

    Serial.println("    NOT FOUND!");
    Serial.println("    Check SDA/SCL/VCC/GND");
  }

  // ---------------------------------------------------
  // DHT11
  // ---------------------------------------------------

  Serial.println();
  Serial.println("[5] DHT11");

  dht.begin();

  Serial.println("    DATA : GPIO 4");
  Serial.println("    Status: INITIALIZED");

  // ---------------------------------------------------
  // SERVO
  // ---------------------------------------------------

  Serial.println();
  Serial.println("[6] SG90 SERVO");

  servo.setPeriodHertz(50);

  servo.attach(
    SERVO_PIN,
    500,
    2400
  );

  servo.write(SERVO_CENTER);

  Serial.println("    SIGNAL : GPIO 19");
  Serial.println("    Center : 90 degrees");
  Serial.println("    Status : INITIALIZED");

  // ---------------------------------------------------
  // COMPLETE
  // ---------------------------------------------------

  Serial.println();
  Serial.println("==============================================");
  Serial.println("          ALL SENSOR TEST STARTED");
  Serial.println("==============================================");
  Serial.println();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  unsigned long now = millis();

  // ===================================================
  // DISTANCE SENSORS
  // ===================================================

  if (now - lastDistance >= 1000) {

    lastDistance = now;

    Serial.println();
    Serial.println("--------------- DISTANCE ----------------");

    // -------------------------------------------------
    // HC-SR04
    // -------------------------------------------------

    float frontDistance = readUltrasonic();

    Serial.print("Front HC-SR04 : ");

    if (frontDistance < 0) {

      Serial.println("NO ECHO");

    } else {

      Serial.print(frontDistance, 1);
      Serial.println(" cm");
    }

    // -------------------------------------------------
    // VL53L0X
    // -------------------------------------------------

    Serial.print("Rear VL53L0X  : ");

    if (vl53OK) {

      VL53L0X_RangingMeasurementData_t measure;

      vl53.rangingTest(&measure, false);

      if (measure.RangeStatus != 4) {

        Serial.print(measure.RangeMilliMeter);
        Serial.println(" mm");

      } else {

        Serial.println("OUT OF RANGE");
      }

    } else {

      Serial.println("SENSOR NOT FOUND");
    }

    Serial.println("------------------------------------------");
  }

  // ===================================================
  // TEMPERATURE / HUMIDITY / PRESSURE
  // ===================================================

  if (now - lastEnvironment >= 3000) {

    lastEnvironment = now;

    Serial.println();
    Serial.println("------------- ENVIRONMENT ----------------");

    // -------------------------------------------------
    // DHT11
    // -------------------------------------------------

    float dhtTemperature = dht.readTemperature();
    float humidity = dht.readHumidity();

    Serial.println();
    Serial.println("[DHT11]");

    if (isnan(dhtTemperature) || isnan(humidity)) {

      Serial.println("Temperature : READ ERROR");
      Serial.println("Humidity    : READ ERROR");

    } else {

      Serial.print("Temperature : ");
      Serial.print(dhtTemperature, 1);
      Serial.println(" °C");

      Serial.print("Humidity    : ");
      Serial.print(humidity, 1);
      Serial.println(" %");
    }

    // -------------------------------------------------
    // BMP280
    // -------------------------------------------------

    Serial.println();
    Serial.println("[BMP280]");

    if (bmpOK) {

      float bmpTemperature = bmp.readTemperature();

      float pressurePa = bmp.readPressure();

      float pressureHpa = pressurePa / 100.0;

      Serial.print("Temperature : ");
      Serial.print(bmpTemperature, 2);
      Serial.println(" °C");

      Serial.print("Pressure    : ");
      Serial.print(pressureHpa, 2);
      Serial.println(" hPa");

      Serial.print("Pressure    : ");
      Serial.print(pressurePa, 0);
      Serial.println(" Pa");

    } else {

      Serial.println("BMP280 NOT FOUND");
    }

    Serial.println("------------------------------------------");
  }

  // ===================================================
  // SERVO TEST
  // ===================================================

  if (now - lastServo >= 4000) {

    lastServo = now;

    static int servoStep = 0;

    if (servoStep == 0) {

      Serial.println("[SERVO] CENTER -> 90°");
      servo.write(SERVO_CENTER);

      servoStep = 1;

    }
    else if (servoStep == 1) {

      Serial.println("[SERVO] RIGHT -> 30°");
      servo.write(SERVO_RIGHT);

      servoStep = 2;

    }
    else {

      Serial.println("[SERVO] LEFT -> 150°");
      servo.write(SERVO_LEFT);

      servoStep = 0;
    }
  }
}