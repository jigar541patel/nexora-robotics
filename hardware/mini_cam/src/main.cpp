// Optional second board: AI Thinker ESP32-CAM with OV2640.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_camera.h>

WebServer server(80);
Preferences prefs;

void capture() {
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) {
    server.send(503,"text/plain","No frame");
    return;
  }
  server.sendHeader("Cache-Control","no-store");
  server.setContentLength(frame->len);
  server.send(200,"image/jpeg","");
  server.client().write(frame->buf,frame->len);
  esp_camera_fb_return(frame);
}

void setup() {
  Serial.begin(115200);
  camera_config_t c = {};
  c.pin_pwdn=32; c.pin_reset=-1; c.pin_xclk=0;
  c.pin_sccb_sda=26; c.pin_sccb_scl=27;
  c.pin_d0=5; c.pin_d1=18; c.pin_d2=19; c.pin_d3=21;
  c.pin_d4=36; c.pin_d5=39; c.pin_d6=34; c.pin_d7=35;
  c.pin_vsync=25; c.pin_href=23; c.pin_pclk=22;
  c.xclk_freq_hz=20000000;
  c.ledc_channel=LEDC_CHANNEL_0;
  c.ledc_timer=LEDC_TIMER_0;
  c.pixel_format=PIXFORMAT_JPEG;
  c.frame_size=FRAMESIZE_QVGA;
  c.jpeg_quality=12;
  c.fb_count=2;
  c.grab_mode=CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c)!=ESP_OK) {
    Serial.println("Camera initialization failed");
    while (true) delay(1000);
  }
  prefs.begin("mini",false);
  WiFi.mode(WIFI_STA);
  String password=prefs.getString("pass","");
  Serial.println("Set or replace Mini password via serial, followed by Enter");
  if (password.length()) WiFi.begin("Nexora-Mini",password.c_str());
  server.on("/capture",HTTP_GET,capture);
}

void loop() {
  static bool connected=false;
  if (Serial.available()) {
    String password=Serial.readStringUntil('\n');
    password.trim();
    if (password.length()==16) {
      prefs.putString("pass",password);
      ESP.restart();
    }
  }
  if (WiFi.status()==WL_CONNECTED) {
    if (!connected) {
      server.begin();
      Serial.println("http://"+WiFi.localIP().toString()+"/capture");
      connected=true;
    }
    server.handleClient();
  } else if (connected) {
    server.stop();
    connected=false;
  }
  delay(2);
}
