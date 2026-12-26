// Classic ESP32 DevKit, DRV8833 and three HC-SR04s with divided Echo lines.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>

WiFiUDP udp;
constexpr int pins[] = {25, 26, 27, 14};
constexpr int trig[] = {16, 18, 21}, echo[] = {17, 19, 22};
constexpr unsigned lease = 250;
unsigned mm[3], sampled[3], lastPacket, ticket;
int leftDemand, rightDemand;

void motor(int channel, int demand) {
  int duty = abs(demand)*115/100;
  ledcWrite(channel, demand > 0 ? duty : 0);
  ledcWrite(channel+1, demand < 0 ? duty : 0);
}

void apply() {
  bool safe = millis()-lastPacket < lease && WiFi.softAPgetStationNum() > 0;
  for (int i=0; i<3; i++)
    safe &= mm[i]>=90 && mm[i]<=4000 && millis()-sampled[i]<300;
  if (!safe || (mm[1]<250 && leftDemand+rightDemand>0))
    leftDemand = rightDemand = 0;
  motor(0, leftDemand);
  motor(2, rightDemand);
}

void stopDrive() {
  ticket = 0;
  leftDemand = rightDemand = 0;
  motor(0,0);
  motor(2,0);
}

void setup() {
  Serial.begin(115200);
  for (int i=0; i<4; i++) {
    ledcSetup(i, 16000, 8);
    ledcWrite(i,0);
    ledcAttachPin(pins[i],i);
  }
  stopDrive();
  for (int i=0; i<3; i++) {
    pinMode(trig[i],OUTPUT);
    digitalWrite(trig[i],LOW);
    pinMode(echo[i],INPUT);
  }
  WiFi.mode(WIFI_AP);
  Preferences prefs;
  prefs.begin("mini",false);
  String pass = prefs.getString("password","");
  if (pass.length()==0) {
    char buf[17];
    snprintf(buf,sizeof(buf),"%08x%08x",esp_random(),esp_random());
    pass=buf;
    prefs.putString("password",pass);
  }
  prefs.end();
  WiFi.softAP("Nexora-Mini",pass.c_str());
  Serial.println("Nexora-Mini password: "+pass);
  udp.begin(4210);
}

void loop() {
  static unsigned lastPing;
  static int i;
  if (millis()-lastPing>=65) {
    lastPing=millis();
    digitalWrite(trig[i],HIGH);
    delayMicroseconds(10);
    digitalWrite(trig[i],LOW);
    mm[i]=pulseIn(echo[i],HIGH,24000UL)*343UL/2000;
    sampled[i]=millis();
    i=(i+1)%3;
  }
  if (millis()-lastPacket>=lease) stopDrive();
  apply();
  int size=udp.parsePacket();
  if (!size) { delay(1); return; }
  char buf[80]={}, extra;
  int n=udp.read(buf,sizeof(buf)-1);
  unsigned nonce, key;
  int l,r;
  if (size!=n || sscanf(buf,"N1 %u %u %d %d %c",&nonce,&key,&l,&r,&extra)!=4 ||
      l < -100 || l > 100 || r < -100 || r > 100 ||
      ((l || r) && (!ticket || key!=ticket || millis()-lastPacket>=lease))) {
    stopDrive();
    return;
  }
  lastPacket=millis();
  ticket=(esp_random() & 0x7fffffffU) | 1;
  leftDemand=l;
  rightDemand=r;
  apply();
  udp.beginPacket(udp.remoteIP(),udp.remotePort());
  udp.printf("N1 %u %u %u %u %u",nonce,ticket,mm[0],mm[1],mm[2]);
  udp.endPacket();
}
