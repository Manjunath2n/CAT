#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

// The ESP32 creates its own WiFi network (Access Point mode) instead of
// joining one - the laptop connects directly to this SSID. This gives a
// fixed, always-known IP (192.168.4.1) instead of depending on whatever
// dynamic IP a phone hotspot or router hands out.
const char* AP_SSID     = "CAT_ROBOT";
const char* AP_PASSWORD = "cat12345";   // WPA2 requires 8+ chars
const unsigned int UDP_PORT = 4210;

const int PIN_LEFT_IN1 = 27, PIN_LEFT_IN2 = 26, PIN_LEFT_EN = 25;
const int PIN_RIGHT_IN1 = 33, PIN_RIGHT_IN2 = 32, PIN_RIGHT_EN = 14;
const int PIN_SERVO_X = 13, PIN_SERVO_Y = 12, PIN_SERVO_Z = 4;

const int PACKET_LENGTH = 8;
const unsigned long FAILSAFE_TIMEOUT_MS = 500;
const int SERVO_X_NEUTRAL = 90, SERVO_Y_NEUTRAL = 90;
const int SERVO_Z_OPEN = 90, SERVO_Z_CLOSE = 0;
const int MOTOR_PWM_MAX = 255;

WiFiUDP udp;
Servo servoX, servoY, servoZ;
unsigned long lastPacketMillis = 0;
char incomingPacket[64];

void startAccessPoint();
void sendAck();
bool parsePacket(const char* buf, int len, int &m, int &d, int &xxx, int &yyy);
void applyCrawl(int directionForward, int leftPwm, int rightPwm);
void applyClaw(int grab, int xAngle, int yAngle);
void failSafeTick();
void setMotorChannel(int in1Pin, int in2Pin, int enPin, int forwardDir, int magnitude);

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_LEFT_IN1, OUTPUT); pinMode(PIN_LEFT_IN2, OUTPUT); pinMode(PIN_LEFT_EN, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT); pinMode(PIN_RIGHT_IN2, OUTPUT); pinMode(PIN_RIGHT_EN, OUTPUT);
  setMotorChannel(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, 1, 0);
  setMotorChannel(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, 1, 0);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1); ESP32PWM::allocateTimer(2);
  servoX.setPeriodHertz(50); servoY.setPeriodHertz(50); servoZ.setPeriodHertz(50);
  servoX.attach(PIN_SERVO_X, 500, 2400);
  servoY.attach(PIN_SERVO_Y, 500, 2400);
  servoZ.attach(PIN_SERVO_Z, 500, 2400);
  servoX.write(SERVO_X_NEUTRAL);
  servoY.write(SERVO_Y_NEUTRAL);
  servoZ.write(SERVO_Z_OPEN);

  startAccessPoint();
  udp.begin(UDP_PORT);
  Serial.printf("UDP listening on port %u\n", UDP_PORT);
  lastPacketMillis = millis();
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(incomingPacket, sizeof(incomingPacket) - 1);
    if (len > 0) {
      incomingPacket[len] = '\0';
      int m, d, xxx, yyy;
      if (parsePacket(incomingPacket, len, m, d, xxx, yyy)) {
        lastPacketMillis = millis();
        if (m == 0) applyCrawl(d, xxx, yyy);
        else if (m == 1) applyClaw(d, xxx, yyy);
        sendAck();
      } else {
        Serial.print("[proto] malformed: "); Serial.println(incomingPacket);
      }
    }
  }
  failSafeTick();
}

void startAccessPoint() {
  WiFi.mode(WIFI_AP);
  IPAddress local_ip(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(local_ip, gateway, subnet);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("Access point started. Connect laptop WiFi to \"");
  Serial.print(AP_SSID);
  Serial.print("\". Robot IP: ");
  Serial.println(WiFi.softAPIP());
}

// Tiny reply so the laptop can tell a real, working link from just having
// pressed "connect" - content doesn't matter, only that it arrives.
void sendAck() {
  udp.beginPacket(udp.remoteIP(), udp.remotePort());
  udp.write((const uint8_t*)"OK", 2);
  udp.endPacket();
}

bool parsePacket(const char* buf, int len, int &m, int &d, int &xxx, int &yyy) {
  if (len != PACKET_LENGTH) return false;
  for (int i = 0; i < PACKET_LENGTH; i++) if (buf[i] < '0' || buf[i] > '9') return false;
  m = buf[0] - '0';
  d = buf[1] - '0';
  xxx = (buf[2]-'0')*100 + (buf[3]-'0')*10 + (buf[4]-'0');
  yyy = (buf[5]-'0')*100 + (buf[6]-'0')*10 + (buf[7]-'0');
  return (m == 0 || m == 1) && (d == 0 || d == 1);
}

void setMotorChannel(int in1Pin, int in2Pin, int enPin, int forwardDir, int magnitude) {
  magnitude = constrain(magnitude, 0, MOTOR_PWM_MAX);
  if (magnitude == 0) { digitalWrite(in1Pin, LOW); digitalWrite(in2Pin, LOW); }
  else if (forwardDir) { digitalWrite(in1Pin, HIGH); digitalWrite(in2Pin, LOW); }
  else { digitalWrite(in1Pin, LOW); digitalWrite(in2Pin, HIGH); }
  analogWrite(enPin, magnitude);
}

void applyCrawl(int directionForward, int leftPwm, int rightPwm) {
  setMotorChannel(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, directionForward, constrain(leftPwm, 0, MOTOR_PWM_MAX));
  setMotorChannel(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, directionForward, constrain(rightPwm, 0, MOTOR_PWM_MAX));
}

void applyClaw(int grab, int xAngle, int yAngle) {
  servoX.write(constrain(xAngle, 0, 180));
  servoY.write(constrain(yAngle, 0, 180));
  servoZ.write(grab ? SERVO_Z_CLOSE : SERVO_Z_OPEN);
}

void failSafeTick() {
  if (millis() - lastPacketMillis > FAILSAFE_TIMEOUT_MS) {
    setMotorChannel(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, 1, 0);
    setMotorChannel(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, 1, 0);
    servoX.write(SERVO_X_NEUTRAL);
  }
}
