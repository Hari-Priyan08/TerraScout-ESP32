// ESP32-CAM browser controls, snapshots and UART link to RoverBrain.
// AI Thinker pin map, RGB565 sensor, no SD card. See docs/bringup.md.
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "dashboard.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif

HardwareSerial linkPort(1);
WebServer web(80);
String latest;
uint32_t lastFrame, lastClient;
bool cameraOK, clientActive;
uint8_t checksum(const char *s) {
  uint8_t v=0;
  while (*s) v ^= uint8_t(*s++);
  return v;
}
void sendCommand(const char *s) {
  linkPort.printf("$%s*%02X\n",s,checksum(s));
}
void readLink() {
  static char buffer[680];
  static size_t n=0;
  static bool reading=false;
  while (linkPort.available()) {
    char c=linkPort.read();
    if (c=='$') { n=0; reading=true; continue; }
    if (!reading) continue;
    if (c=='\n' || c=='\r') {
      reading=false;
      if (n<5 || buffer[n-3]!='*' || buffer[0]!='{' || buffer[n-4]!='}') continue;
      buffer[n]=0;
      buffer[n-3]=0;
      if (!isxdigit(buffer[n-1]) || !isxdigit(buffer[n-2])) continue;
      if (checksum(buffer)!=strtoul(buffer+n-2,nullptr,16)) continue;
      latest=buffer;
      lastFrame=millis();
    } else if(n<sizeof(buffer)-1) buffer[n++]=c;
    else reading=false;
  }
}
bool fresh() { return latest.length() && millis()-lastFrame<1000; }
bool startCamera() {
  camera_config_t c={};
  c.pin_pwdn=32; c.pin_reset=-1; c.pin_xclk=0;
  c.pin_sccb_sda=26; c.pin_sccb_scl=27;
  c.pin_d0=5; c.pin_d1=18; c.pin_d2=19; c.pin_d3=21;
  c.pin_d4=36; c.pin_d5=39; c.pin_d6=34; c.pin_d7=35;
  c.pin_vsync=25; c.pin_href=23; c.pin_pclk=22;
  c.xclk_freq_hz=20000000;
  c.ledc_timer=LEDC_TIMER_0; c.ledc_channel=LEDC_CHANNEL_0;
  c.pixel_format=PIXFORMAT_RGB565; c.frame_size=FRAMESIZE_QVGA;
  c.fb_count=1; c.fb_location=CAMERA_FB_IN_PSRAM;
  return psramFound() && esp_camera_init(&c)==ESP_OK;
}
void snapshot() {
  camera_fb_t *frame=cameraOK ? esp_camera_fb_get() : nullptr;
  if (!frame) { web.send(503,"text/plain","No camera frame"); return; }
  uint8_t *jpeg=nullptr;
  size_t size=0;
  bool ok=frame2jpg(frame,65,&jpeg,&size);
  esp_camera_fb_return(frame);
  if (ok) {
    web.sendHeader("Cache-Control","no-store");
    web.setContentLength(size);
    web.send(200,"image/jpeg","");
    web.client().write(jpeg,size);
  } else web.send(500,"text/plain","Conversion failed");
  free(jpeg);
}
void command() {
  String s=web.arg("cmd");
  bool allowed=false;
  for (auto item: {"C,F","C,B","C,L","C,R","C,S","M,MANUAL","M,AUTO","X","E","A","Z","H"})
    if (s==item) allowed=true;
  if (s.startsWith("V,") && s.length()<=5) {
    int v=s.substring(2).toInt();
    allowed=v>=80 && v<=255 && s=="V,"+String(v);
  }
  if (!allowed || web.header("X-Rover")!="local") {web.send(400);return;}
  if (!fresh() && s!="E" && s!="X" && s!="H") {web.send(503);return;}
  if (s=="H") { lastClient=millis(); clientActive=true; }
  sendCommand(s.c_str());
  web.send(204);
}
void setup() {
  Serial.begin(115200);
  linkPort.setRxBufferSize(4096);
  linkPort.begin(115200,SERIAL_8N1,13,14);
  sendCommand("X");
  cameraOK=startCamera();
  WiFi.mode(WIFI_AP);
#ifdef ROVER_PASSWORD
  String pass=ROVER_PASSWORD;
#else
  char randomPass[17];
  snprintf(randomPass,sizeof(randomPass),"%08X%08X",esp_random(),esp_random());
  String pass=randomPass;
  Serial.println("Temporary Wi-Fi password (new on reboot): "+pass);
#endif
  if(pass.length()<8 || pass.length()>63 || !WiFi.softAP("RoverControl",pass.c_str(),1,0,1)) {
    Serial.println("Access point failed"); return;
  }
  Serial.println(WiFi.softAPIP());
  const char *keys[]={"X-Rover"};
  web.collectHeaders(keys,1);
  web.on("/",HTTP_GET,[]{ web.send_P(200,"text/html",PAGE); });
  web.on("/frame",HTTP_GET,snapshot);
  web.on("/command",HTTP_POST,command);
  web.on("/status",HTTP_GET,[]{
    web.sendHeader("Cache-Control","no-store");
    if (fresh()) web.send(200,"application/json",latest);
    else web.send(503,"application/json","{}");
  });
  web.begin();
}
void loop() {
  readLink();
  if (clientActive && (millis()-lastClient>1200 || !fresh())) {
    sendCommand("X"); clientActive=false;
  }
  web.handleClient();
  delay(1);
}
