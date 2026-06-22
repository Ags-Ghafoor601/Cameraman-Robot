#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

const char *WIFI_SSID = "HUAWEI-2.4G-9Tyt";
const char *WIFI_PASS = "FpZp9Rhm";
const int UDP_PORT = 4210;

#define ENA 25
#define IN1 26
#define IN2 27
#define IN3 14
#define IN4 12
#define ENB 13

#define PAN_PIN 18
#define TILT_PIN 19

#define TRIG_F 32
#define ECHO_F 35
#define TRIG_L 33
#define ECHO_L 34
#define TRIG_R 23
#define ECHO_R 4

#define OBSTACLE_FRONT_CM 25
#define OBSTACLE_SIDE_CM 15
#define MAX_SPEED 240
#define MIN_SPEED 100
#define CMD_TIMEOUT_MS 500 

WiFiUDP udp;
BluetoothSerial BT;
Servo panServo;
Servo tiltServo;

unsigned long lastCmdTime = 0;
unsigned long lastSensorTx = 0;

// Variables to enable bidirectional wireless telemetry
IPAddress laptopIP;
uint16_t laptopPort = 0; 

long getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long dur = pulseIn(echoPin, HIGH, 23200);
  if (dur == 0) return 999;
  return dur * 0.034 / 2;
}

void stopMotors() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void setMotors(int leftPWM, int rightPWM) {
  int la = constrain(abs(leftPWM), 0, MAX_SPEED);
  int ra = constrain(abs(rightPWM), 0, MAX_SPEED);

  analogWrite(ENA, la); analogWrite(ENB, ra);

  digitalWrite(IN1, leftPWM >= 0 ? HIGH : LOW);
  digitalWrite(IN2, leftPWM >= 0 ? LOW : HIGH);
  digitalWrite(IN3, rightPWM >= 0 ? HIGH : LOW);
  digitalWrite(IN4, rightPWM >= 0 ? LOW : HIGH);
}

void executeCommand(String raw, long distF, long distL, long distR) {
  raw.trim();
  if (!raw.startsWith("CMD:")) return;

  // Handle Servos
  int panIndex = raw.indexOf("PAN:");
  int tiltIndex = raw.indexOf("TILT:");
  if (panIndex != -1 && tiltIndex != -1) {
    int panVal = raw.substring(panIndex + 4, raw.indexOf(',', panIndex)).toInt();
    int tiltVal = raw.substring(tiltIndex + 5).toInt();
    panServo.write(constrain(panVal, 10, 170));
    tiltServo.write(constrain(tiltVal, 30, 150));
  }

  // Handle Motors
  String cmdPart = (panIndex != -1) ? raw.substring(0, panIndex - 1) : raw;
  String body = cmdPart.substring(4); 
  
  int c1 = body.indexOf(',');
  int c2 = body.indexOf(',', c1 + 1);
  if (c1 < 0 || c2 < 0) return;

  String dir = body.substring(0, c1);
  int leftP = body.substring(c1 + 1, c2).toInt();
  int rightP = body.substring(c2 + 1).toInt();

  lastCmdTime = millis(); // Satisfy the heartbeat

  // Reflex Overrides (Original Logic)
  if (distF < OBSTACLE_FRONT_CM && dir == "FORWARD") { stopMotors(); return; }
  if (dir == "LEFT" && distL < OBSTACLE_SIDE_CM) { stopMotors(); return; }
  if (dir == "RIGHT" && distR < OBSTACLE_SIDE_CM) { stopMotors(); return; }

  // Execution
  if (dir == "STOP") stopMotors();
  else if (dir == "FORWARD") setMotors(leftP, rightP);
  else if (dir == "BACKWARD") setMotors(-leftP, -rightP);
  else if (dir == "LEFT") setMotors(leftP, rightP); 
  else if (dir == "RIGHT") setMotors(leftP, rightP);
}

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(TRIG_F, OUTPUT); pinMode(ECHO_F, INPUT);
  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.attach(TILT_PIN, 500, 2400);
  panServo.write(90); tiltServo.write(90);

  Serial.print("Connecting WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nWiFi OK — IP: %s\n", WiFi.localIP().toString().c_str());
  
  udp.begin(UDP_PORT);
  BT.begin("CameraCar");
}

void loop() {
  long distF = getDistance(TRIG_F, ECHO_F);
  long distL = getDistance(TRIG_L, ECHO_L);
  long distR = getDistance(TRIG_R, ECHO_R);

  // Read Wireless UDP Command
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    laptopIP = udp.remoteIP();     // Save laptop IP for telemetry reply
    laptopPort = udp.remotePort(); // Save laptop port
    char buf[64] = {0};
    udp.read(buf, sizeof(buf) - 1);
    executeCommand(String(buf), distF, distL, distR);
  }

  // USB Serial Backup
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    executeCommand(line, distF, distL, distR);
  }

  // BT Manual Override
  while (BT.available()) {
    char c = BT.read();
    if(c=='F') { setMotors(180,180); lastCmdTime=millis(); }
    else if(c=='B') { setMotors(-180,-180); lastCmdTime=millis(); }
    else if(c=='S') stopMotors();
  }

  // Safety Timeout Heartbeat
  if (millis() - lastCmdTime > CMD_TIMEOUT_MS) stopMotors();

  // Send Telemetry back to Laptop
  if (millis() - lastSensorTx > 100) {
    Serial.printf("DIST:F=%ld,L=%ld,R=%ld\n", distF, distL, distR);
    if (laptopPort != 0) { // Send via UDP if we have a wireless connection
      udp.beginPacket(laptopIP, laptopPort);
      udp.printf("DIST:F=%ld,L=%ld,R=%ld\n", distF, distL, distR);
      udp.endPacket();
    }
    lastSensorTx = millis();
  }
  delay(10);
}