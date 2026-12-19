/*
  ============================================================
  RoverCam - AI Thinker ESP32-CAM
  CAMERA-ONLY LIVE VIEW
  ============================================================

  No AsyncTCP
  No ESPAsyncWebServer
  No extra web-server libraries.

  Uses only:
    Arduino.h
    WiFi.h
    WebServer.h
    esp_camera.h

  Wi-Fi AP:
    SSID: RoverCam
    Password: see local secrets.h
    IP: http://192.168.4.1/

  Board:
    AI Thinker ESP32-CAM

  IMPORTANT AFTER UPLOAD:
    1. Remove IO0 -> GND.
    2. Disconnect programmer TX/RX.
    3. Power ESP32-CAM with 5V and GND.
    4. Connect your camera phone to RoverCam.
    5. Open http://192.168.4.1/

  This is CAMERA ONLY.
  It does not control your rover motors.
*/

// ============================================================
// LIBRARIES
// ============================================================

#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

// ============================================================
// AI-THINKER ESP32-CAM PINOUT
// ============================================================

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0

#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define FLASH_LED_GPIO     4

// ============================================================
// WIFI
// ============================================================

const char* WIFI_SSID = "RoverCam";
#include "secrets.h"
const char* WIFI_PASSWORD = ROVER_AP_PASSWORD;

IPAddress AP_IP(192, 168, 4, 1);
IPAddress AP_GATEWAY(192, 168, 4, 1);
IPAddress AP_SUBNET(255, 255, 255, 0);

// ============================================================
// WEB SERVER
// ============================================================

WebServer server(80);

// ============================================================
// CAMERA SETTINGS
// ============================================================

// Start at QVGA for the first test.
// Once the feed is confirmed working, change to VGA
// through the web page.
framesize_t cameraFrameSize = FRAMESIZE_QVGA;

int jpegQuality = 10;

// ============================================================
// CAMERA STREAM CLIENT
// ============================================================

WiFiClient streamClient;
bool streamActive = false;

// ============================================================
// CAMERA WEB PAGE
// ============================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">

<meta name="viewport"
      content="width=device-width,
               initial-scale=1.0,
               maximum-scale=1.0,
               user-scalable=no">

<title>RoverCam</title>

<style>

* {
  box-sizing: border-box;
}

html,
body {
  margin: 0;
  padding: 0;
  background: #080808;
  color: white;
  font-family: Arial, sans-serif;
}

body {
  text-align: center;
}

.header {
  background: #151515;
  padding: 14px 8px;
  border-bottom: 1px solid #333;
}

.title {
  font-size: 24px;
  font-weight: bold;
}

.subtitle {
  color: #999;
  font-size: 13px;
  margin-top: 4px;
}

.videoBox {
  width: 100%;
  max-width: 900px;
  margin: 0 auto;
  background: black;
}

#stream {
  display: block;
  width: 100%;
  height: auto;
  background: black;
}

.status {
  padding: 10px;
  font-size: 14px;
  color: #66ff66;
}

.controls {
  padding: 8px;
}

button,
select {
  background: #222;
  color: white;
  border: 1px solid #555;
  border-radius: 8px;
  padding: 10px 13px;
  margin: 4px;
  font-size: 14px;
}

button:active {
  transform: scale(0.97);
}

.info {
  color: #777;
  font-size: 11px;
  padding: 8px 15px 18px;
}

</style>
</head>

<body>

<div class="header">
  <div class="title">ROVER CAM</div>
  <div class="subtitle">
    ESP32-CAM live camera
  </div>
</div>

<div class="videoBox">

  <img
    id="stream"
    src="/stream"
    alt="Camera stream">

</div>

<div
  class="status"
  id="status">

  Connecting...

</div>

<div class="controls">

  <button onclick="flash(1)">
    Flash ON
  </button>

  <button onclick="flash(0)">
    Flash OFF
  </button>

  <br>

  <select
    id="resolution"
    onchange="changeResolution(this.value)">

    <option value="qvga">
      QVGA 320x240
    </option>

    <option value="vga">
      VGA 640x480
    </option>

    <option value="svga">
      SVGA 800x600
    </option>

  </select>

  <select
    id="quality"
    onchange="changeQuality(this.value)">

    <option value="10">
      Quality 10
    </option>

    <option value="12">
      Quality 12
    </option>

    <option value="15">
      Quality 15
    </option>

  </select>

</div>

<div class="info">

  Camera viewing only.<br>
  Rover movement is controlled by your other phone.

</div>

<script>

const statusElement =
  document.getElementById("status");

const streamElement =
  document.getElementById("stream");

streamElement.onload = function() {
  statusElement.innerText =
    "LIVE";
};

streamElement.onerror = function() {
  statusElement.innerText =
    "Stream disconnected";
};

function flash(value) {

  fetch("/flash?value=" + value)
    .then(function(response) {
      return response.text();
    })
    .then(function(text) {
      statusElement.innerText = text;
    })
    .catch(function() {
      statusElement.innerText =
        "Flash command failed";
    });
}

function changeResolution(value) {

  statusElement.innerText =
    "Changing resolution...";

  fetch("/resolution?value=" + value)
    .then(function(response) {
      return response.text();
    })
    .then(function(text) {

      statusElement.innerText =
        text;

      // Reload stream after changing
      // camera frame size.
      streamElement.src =
        "/stream?reload=" +
        Date.now();

    })
    .catch(function() {

      statusElement.innerText =
        "Resolution change failed";

    });
}

function changeQuality(value) {

  statusElement.innerText =
    "Changing quality...";

  fetch("/quality?value=" + value)
    .then(function(response) {
      return response.text();
    })
    .then(function(text) {

      statusElement.innerText =
        text;

      streamElement.src =
        "/stream?reload=" +
        Date.now();

    })
    .catch(function() {

      statusElement.innerText =
        "Quality change failed";

    });
}

</script>

</body>
</html>
)rawliteral";

// ============================================================
// CAMERA INITIALIZATION
// ============================================================

bool initializeCamera() {

  camera_config_t config;

  config.ledc_channel =
    LEDC_CHANNEL_0;

  config.ledc_timer =
    LEDC_TIMER_0;

  config.pin_d0 =
    Y2_GPIO_NUM;

  config.pin_d1 =
    Y3_GPIO_NUM;

  config.pin_d2 =
    Y4_GPIO_NUM;

  config.pin_d3 =
    Y5_GPIO_NUM;

  config.pin_d4 =
    Y6_GPIO_NUM;

  config.pin_d5 =
    Y7_GPIO_NUM;

  config.pin_d6 =
    Y8_GPIO_NUM;

  config.pin_d7 =
    Y9_GPIO_NUM;

  config.pin_xclk =
    XCLK_GPIO_NUM;

  config.pin_pclk =
    PCLK_GPIO_NUM;

  config.pin_vsync =
    VSYNC_GPIO_NUM;

  config.pin_href =
    HREF_GPIO_NUM;

  config.pin_sccb_sda =
    SIOD_GPIO_NUM;

  config.pin_sccb_scl =
    SIOC_GPIO_NUM;

  config.pin_pwdn =
    PWDN_GPIO_NUM;

  config.pin_reset =
    RESET_GPIO_NUM;

  config.xclk_freq_hz =
    20000000;

  config.pixel_format =
    PIXFORMAT_JPEG;

  /*
     PSRAM is important for higher-resolution
     JPEG streaming.

     With PSRAM:
       - two frame buffers
       - JPEG quality 10
       - CAMERA_GRAB_LATEST

     CAMERA_GRAB_LATEST is useful for a live
     feed because old buffered frames are discarded
     instead of allowing the viewer to build up
     seconds of latency.
  */

  if (psramFound()) {

    config.frame_size =
      cameraFrameSize;

    config.jpeg_quality =
      jpegQuality;

    config.fb_count =
      2;

    config.grab_mode =
      CAMERA_GRAB_LATEST;

    config.fb_location =
      CAMERA_FB_IN_PSRAM;

  }

  else {

    Serial.println(
      "WARNING: PSRAM not detected."
    );

    config.frame_size =
      FRAMESIZE_QVGA;

    config.jpeg_quality =
      15;

    config.fb_count =
      1;

    config.grab_mode =
      CAMERA_GRAB_WHEN_EMPTY;

    config.fb_location =
      CAMERA_FB_IN_DRAM;
  }

  esp_err_t result =
    esp_camera_init(&config);

  if (result != ESP_OK) {

    Serial.printf(
      "Camera init failed: 0x%x\n",
      result
    );

    return false;
  }

  sensor_t* sensor =
    esp_camera_sensor_get();

  if (sensor == nullptr) {

    Serial.println(
      "ERROR: Camera sensor unavailable."
    );

    return false;
  }

  /*
     Start at QVGA.

     This is intentional.

     We first verify that your:
       camera
       power
       Wi-Fi
       stream
       programmer wiring

     all work.

     After that you can select VGA
     from the web page.
  */

  sensor->set_framesize(
    sensor,
    cameraFrameSize
  );

  sensor->set_quality(
    sensor,
    jpegQuality
  );

  /*
     Normal image settings.
  */

  sensor->set_brightness(
    sensor,
    0
  );

  sensor->set_contrast(
    sensor,
    0
  );

  sensor->set_saturation(
    sensor,
    0
  );

  /*
     AI-Thinker camera normally doesn't
     need these flipped for the first test.
  */

  sensor->set_vflip(
    sensor,
    0
  );

  sensor->set_hmirror(
    sensor,
    0
  );

  Serial.println(
    "Camera initialized."
  );

  if (psramFound()) {

    Serial.println(
      "PSRAM: YES"
    );

  }

  else {

    Serial.println(
      "PSRAM: NO"
    );
  }

  return true;
}

// ============================================================
// START WIFI ACCESS POINT
// ============================================================

bool startCameraWiFi() {

  WiFi.mode(
    WIFI_AP
  );

  /*
     Disable Wi-Fi sleep.

     This is useful for a live local stream
     because the radio doesn't repeatedly sleep
     between packets.
  */

  WiFi.setSleep(
    false
  );

  if (!WiFi.softAPConfig(
        AP_IP,
        AP_GATEWAY,
        AP_SUBNET
      )) {

    Serial.println(
      "ERROR: softAPConfig failed."
    );

    return false;
  }

  bool started =
    WiFi.softAP(
      WIFI_SSID,
      WIFI_PASSWORD,
      6,
      false,
      1
    );

  if (!started) {

    Serial.println(
      "ERROR: RoverCam AP failed."
    );

    return false;
  }

  delay(300);

  Serial.println();
  Serial.println(
    "=============================="
  );

  Serial.println(
    "       ROVERCAM READY"
  );

  Serial.println(
    "=============================="
  );

  Serial.print(
    "SSID: "
  );

  Serial.println(
    WIFI_SSID
  );

  Serial.print(
    "IP: "
  );

  Serial.println(
    WiFi.softAPIP()
  );

  Serial.println(
    "=============================="
  );

  return true;
}

// ============================================================
// ROOT PAGE
// ============================================================

void handleRoot() {

  server.send_P(
    200,
    "text/html; charset=utf-8",
    INDEX_HTML
  );
}

// ============================================================
// FLASH
// ============================================================

void handleFlash() {

  if (!server.hasArg(
        "value"
      )) {

    server.send(
      400,
      "text/plain",
      "Missing value"
    );

    return;
  }

  int value =
    server.arg(
      "value"
    ).toInt();

  digitalWrite(
    FLASH_LED_GPIO,
    value ? HIGH : LOW
  );

  server.send(
    200,
    "text/plain",
    value ? "Flash ON" : "Flash OFF"
  );
}

// ============================================================
// QUALITY
// ============================================================

void handleQuality() {

  if (!server.hasArg(
        "value"
      )) {

    server.send(
      400,
      "text/plain",
      "Missing value"
    );

    return;
  }

  int value =
    server.arg(
      "value"
    ).toInt();

  value =
    constrain(
      value,
      8,
      20
    );

  sensor_t* sensor =
    esp_camera_sensor_get();

  if (!sensor) {

    server.send(
      500,
      "text/plain",
      "Camera sensor unavailable"
    );

    return;
  }

  sensor->set_quality(
    sensor,
    value
  );

  jpegQuality =
    value;

  server.send(
    200,
    "text/plain",
    "JPEG quality changed"
  );
}

// ============================================================
// RESOLUTION
// ============================================================

void handleResolution() {

  if (!server.hasArg(
        "value"
      )) {

    server.send(
      400,
      "text/plain",
      "Missing value"
    );

    return;
  }

  String value =
    server.arg(
      "value"
    );

  framesize_t newSize;

  if (value == "qvga") {

    newSize =
      FRAMESIZE_QVGA;
  }

  else if (value == "vga") {

    newSize =
      FRAMESIZE_VGA;
  }

  else if (value == "svga") {

    newSize =
      FRAMESIZE_SVGA;
  }

  else {

    server.send(
      400,
      "text/plain",
      "Unsupported resolution"
    );

    return;
  }

  sensor_t* sensor =
    esp_camera_sensor_get();

  if (!sensor) {

    server.send(
      500,
      "text/plain",
      "Camera sensor unavailable"
    );

    return;
  }

  sensor->set_framesize(
    sensor,
    newSize
  );

  cameraFrameSize =
    newSize;

  server.send(
    200,
    "text/plain",
    "Resolution changed. Stream restarted."
  );
}

// ============================================================
// 404
// ============================================================

void handleNotFound() {

  server.send(
    404,
    "text/plain",
    "RoverCam: Not Found"
  );
}

// ============================================================
// SEND STREAM
// ============================================================

void handleStream() {

  /*
     This is a standard multipart MJPEG stream.

     No AsyncTCP.
     No ESPAsyncWebServer.

     The browser receives a continuous sequence
     of JPEG frames.
  */

  WiFiClient client =
    server.client();

  if (!client) {
    return;
  }

  streamClient =
    client;

  streamActive =
    true;

  client.setTimeout(
    1000
  );

  client.print(
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
    "Cache-Control: no-cache, no-store, must-revalidate\r\n"
    "Pragma: no-cache\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Connection: close\r\n"
    "\r\n"
  );

  unsigned long lastClientActivity =
    millis();

  while (
    client.connected()
  ) {

    /*
       Stop a dead connection rather than
       keeping the ESP32 trapped forever.
    */

    if (
      millis() -
      lastClientActivity >
      10000
    ) {

      break;
    }

    camera_fb_t* frame =
      esp_camera_fb_get();

    if (!frame) {

      Serial.println(
        "Frame capture failed."
      );

      delay(10);

      continue;
    }

    size_t frameLength =
      frame->len;

    /*
       MJPEG boundary.
    */

    client.print(
      "--frame\r\n"
      "Content-Type: image/jpeg\r\n"
      "Content-Length: "
    );

    client.print(
      frameLength
    );

    client.print(
      "\r\n\r\n"
    );

    /*
       Send JPEG.
    */

    size_t sent =
      client.write(
        frame->buf,
        frame->len
      );

    client.print(
      "\r\n"
    );

    /*
       Return framebuffer immediately.
    */

    esp_camera_fb_return(
      frame
    );

    if (
      sent != frameLength
    ) {

      break;
    }

    lastClientActivity =
      millis();

    /*
       Keep the Wi-Fi stack responsive.
    */

    server.handleClient();

    delay(1);
  }

  streamActive =
    false;

  client.stop();
}

// ============================================================
// SETUP SERVER ROUTES
// ============================================================

void startWebServer() {

  server.on(
    "/",
    HTTP_GET,
    handleRoot
  );

  server.on(
    "/stream",
    HTTP_GET,
    handleStream
  );

  server.on(
    "/flash",
    HTTP_GET,
    handleFlash
  );

  server.on(
    "/quality",
    HTTP_GET,
    handleQuality
  );

  server.on(
    "/resolution",
    HTTP_GET,
    handleResolution
  );

  server.onNotFound(
    handleNotFound
  );

  server.begin();

  Serial.println(
    "Web server started."
  );
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(
    115200
  );

  delay(1000);

  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    "       ROVERCAM CAMERA"
  );

  Serial.println(
    "================================"
  );

  /*
     Flash LED.
  */

  pinMode(
    FLASH_LED_GPIO,
    OUTPUT
  );

  digitalWrite(
    FLASH_LED_GPIO,
    LOW
  );

  /*
     Initialize camera.
  */

  if (!initializeCamera()) {

    Serial.println();
    Serial.println(
      "CAMERA INITIALIZATION FAILED."
    );

    Serial.println(
      "Check the OV2640 ribbon cable."
    );

    Serial.println(
      "Check your 5V power."
    );

    return;
  }

  /*
     Start local Wi-Fi AP.
  */

  if (!startCameraWiFi()) {

    Serial.println(
      "WIFI AP FAILED."
    );

    return;
  }

  /*
     Start web server.
  */

  startWebServer();

  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    " CAMERA PAGE:"
  );

  Serial.println(
    " http://192.168.4.1/"
  );

  Serial.println(
    "================================"
  );
}

// ============================================================
// LOOP
// ============================================================

void loop() {

  /*
     Standard WebServer needs handleClient()
     repeatedly when it is not inside the
     camera stream handler.
  */

  server.handleClient();

  delay(1);
}
