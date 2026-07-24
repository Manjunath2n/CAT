/*
  CAT - ESP32 Firmware
  ====================
  Dumb executor: receives JSON over UDP from the laptop and drives the
  hardware. No decision-making logic lives here on purpose - the laptop
  (main.py) owns all the perception/logic; this sketch only applies it.

  Crawl packet : {"mode":"crawl","l":<int -255..255>,"r":<int -255..255>}
                 sign = direction (positive = forward, negative = reverse)
                 magnitude = PWM 0-255. (NOTE: this is a small but
                 deliberate extension over a plain 0-255 unsigned value,
                 needed so the "R" gear on the laptop side can actually
                 drive the motors in reverse.)
  Claw packet  : {"mode":"claw","x":<60|90|120>,"y":<0..180>,"z":<0|90>}

  Failsafe: if no valid packet is received for FAILSAFE_TIMEOUT_MS, drive
  motors to 0 and park the continuous-rotation servo (X) at neutral (90).
  The Y/Z arm servos deliberately HOLD their last commanded position on
  a comms drop rather than snapping back - a sudden reset while an object
  is gripped could drop or damage it. Y/Z only reset on the NEXT valid
  claw-mode packet the laptop sends (main.py already sends safe defaults
  the instant the hand leaves frame, or on disconnect).

  Hardware assumed (change all pins below to match your wiring):
    - 1x L298N driving BOTH TT motors on the left side in parallel via
      one channel (IN1/IN2/ENA), and both TT motors on the right side in
      parallel via the other channel (IN3/IN4/ENB). 4 TT motors, 2 sides.
    - 3x hobby servos on the arm: X = continuous rotation (roll),
      Y = positional (up/down), Z = positional (grab/release).

  Libraries required (Arduino Library Manager):
    - ArduinoJson   (by Benoit Blanchon)
    - ESP32Servo    (by Kevin Harrington / John K. Bennett)
  Board core:
    - esp32 by Espressif Systems, version >= 3.0.0 (for native analogWrite()
      support on motor PWM pins). If you're on an older core (< 2.0.x)
      without analogWrite(), replace setPwm() below with ledcAttach/ledcWrite.
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

// =====================================================================
// USER CONFIG - WiFi / network
// =====================================================================
const char* WIFI_SSID     = "YOUR_HOTSPOT_SSID";
const char* WIFI_PASSWORD = "YOUR_HOTSPOT_PASSWORD";
const unsigned int UDP_PORT = 4210;          // must match ESP32_PORT in config.py

// =====================================================================
// PIN ASSIGNMENTS - placeholders, change to match your wiring
// =====================================================================
// --- L298N: LEFT side (2 TT motors wired in parallel to channel A) ---
const int PIN_LEFT_IN1 = 27;
const int PIN_LEFT_IN2 = 26;
const int PIN_LEFT_EN  = 25;   // PWM enable (speed)

// --- L298N: RIGHT side (2 TT motors wired in parallel to channel B) ---
const int PIN_RIGHT_IN1 = 33;
const int PIN_RIGHT_IN2 = 32;
const int PIN_RIGHT_EN  = 14;  // PWM enable (speed)

// --- Arm servos ---
const int PIN_SERVO_X = 13;    // continuous rotation servo (roll)
const int PIN_SERVO_Y = 12;    // positional servo (up/down)
const int PIN_SERVO_Z = 4;     // positional servo (grab/release)

// =====================================================================
// SAFETY / DEFAULTS
// =====================================================================
const unsigned long FAILSAFE_TIMEOUT_MS = 500;
const int SERVO_X_NEUTRAL = 90;
const int SERVO_Y_NEUTRAL = 90;
const int SERVO_Z_NEUTRAL = 90;
const int MOTOR_PWM_MAX   = 255;

// =====================================================================
// GLOBALS
// =====================================================================
WiFiUDP udp;
Servo servoX, servoY, servoZ;

unsigned long lastPacketMillis = 0;
char incomingPacket[256];

String currentMode = "crawl";

// =====================================================================
// Forward declarations
// =====================================================================
void connectWiFi();
void applyCrawl(int l, int r);
void applyClaw(int x, int y, int z);
void failSafeTick();
void setLeftMotor(int pwmSigned);
void setRightMotor(int pwmSigned);
void setMotorChannel(int in1Pin, int in2Pin, int enPin, int pwmSigned);

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_LEFT_EN, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_EN, OUTPUT);

  setLeftMotor(0);
  setRightMotor(0);

  // Allow up to 50 servos across all ESP32Servo instances / share timers
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  servoX.setPeriodHertz(50);
  servoY.setPeriodHertz(50);
  servoZ.setPeriodHertz(50);
  servoX.attach(PIN_SERVO_X, 500, 2400);
  servoY.attach(PIN_SERVO_Y, 500, 2400);
  servoZ.attach(PIN_SERVO_Z, 500, 2400);

  servoX.write(SERVO_X_NEUTRAL);
  servoY.write(SERVO_Y_NEUTRAL);
  servoZ.write(SERVO_Z_NEUTRAL);

  connectWiFi();
  udp.begin(UDP_PORT);
  Serial.printf("UDP listening on port %u\n", UDP_PORT);

  lastPacketMillis = millis();
}

// =====================================================================
void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(incomingPacket, sizeof(incomingPacket) - 1);
    if (len > 0) {
      incomingPacket[len] = '\0';

      StaticJsonDocument<256> doc;
      DeserializationError err = deserializeJson(doc, incomingPacket);

      if (!err) {
        lastPacketMillis = millis();
        const char* mode = doc["mode"] | "crawl";
        currentMode = String(mode);

        if (currentMode == "crawl") {
          int l = doc["l"] | 0;
          int r = doc["r"] | 0;
          l = constrain(l, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
          r = constrain(r, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
          applyCrawl(l, r);
        } else if (currentMode == "claw") {
          int x = doc["x"] | SERVO_X_NEUTRAL;
          int y = doc["y"] | SERVO_Y_NEUTRAL;
          int z = doc["z"] | SERVO_Z_NEUTRAL;
          x = constrain(x, 0, 180);
          y = constrain(y, 0, 180);
          z = constrain(z, 0, 180);
          applyClaw(x, y, z);
        }
      } else {
        Serial.print("[JSON] parse error: ");
        Serial.println(err.c_str());
      }
    }
  }

  failSafeTick();
}

// =====================================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
    if (millis() - start > 20000) {
      Serial.println("\nWiFi connect timed out, retrying...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      start = millis();
    }
  }
  Serial.println();
  Serial.print("Connected. IP address: ");
  Serial.println(WiFi.localIP());
}

// Drives one motor channel. pwmSigned in [-255, 255]: sign = direction.
void setMotorChannel(int in1Pin, int in2Pin, int enPin, int pwmSigned) {
  int magnitude = constrain(abs(pwmSigned), 0, MOTOR_PWM_MAX);
  if (pwmSigned > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else if (pwmSigned < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
  analogWrite(enPin, magnitude);
}

void setLeftMotor(int pwmSigned) {
  setMotorChannel(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, pwmSigned);
}

void setRightMotor(int pwmSigned) {
  setMotorChannel(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, pwmSigned);
}

void applyCrawl(int l, int r) {
  setLeftMotor(l);
  setRightMotor(r);
}

void applyClaw(int x, int y, int z) {
  servoX.write(x);
  servoY.write(y);
  servoZ.write(z);
}

// Called every loop() iteration. Only acts once the timeout has elapsed.
void failSafeTick() {
  if (millis() - lastPacketMillis > FAILSAFE_TIMEOUT_MS) {
    setLeftMotor(0);
    setRightMotor(0);
    servoX.write(SERVO_X_NEUTRAL);
    // Y/Z intentionally left at their last commanded position - see
    // header comment for rationale (don't drop a gripped object).
  }
}
