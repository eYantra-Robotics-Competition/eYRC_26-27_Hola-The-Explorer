// Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
// This source code is the intellectual property of e-Yantra, IIT Bombay,
// provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
// Sharing or redistribution of this material, in whole or in part, is not permitted.

// ============================================================================
// hb_firmware -- Hola The Explorer robot firmware (Task 5)
// ----------------------------------------------------------------------------
// Receives a body velocity {"vx", "vy", "omega"} over MQTT, turns it into
// three wheel speeds (inverse kinematics, 20 Hz) and holds each wheel at its
// speed with a PID loop on the encoders (50 Hz). Stops the robot when no
// command arrives for 500 ms.
//
// Wiring: the Task 4B pin map (see the Task 4B Hardware Lab page).
// Wheel order everywhere: 0 = left, 1 = right, 2 = back.
// ============================================================================
#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "OTA.h"
#include "Settings.h"

// ---------------------------------------------------------------- EDIT THESE
// The robot's name (r1, r2 or r3) is not set here: every robot runs this same
// build and starts as "r1". Pick its name on its web page, under Robot
// settings; it is saved in flash and kept across firmware updates. It must
// match the marker on the robot (r1 = ID 11, r2 = ID 12, r3 = ID 13), and is
// used for the MQTT topics, the web address (http://r1.local/) and the
// robot's network name. Set in setup() from the saved settings.
String robotName;

// The laptop's hotspot (2.4 GHz), the same one as the Task 4B Wi-Fi test.
const char* WIFI_SSID = "hola";
const char* WIFI_PASSWORD = "hola1234";

// Top speed of this robot's slowest wheel, in encoder counts per second.
// Measure it once per robot: see calibrateMaxSpeed() in setup().
float MAX_WHEEL_CPS = 11841.5f;

// ---------------------------------------------------------------- pins (Task 4B)
// TB6612FNG with PWMA, PWMB and STBY tied to 3V3: each motor needs only IN1
// and IN2. Positive command = IN1 driven, IN2 low.
const uint8_t motorIn1[3] = {26, 32, 18};   // left, right, back
const uint8_t motorIn2[3] = {27, 13, 19};

// Encoder channels A and B, same order. GPIO 34 and 35 are input-only and
// have no internal pull-ups: the encoder board (or 10k resistors) must
// provide them.
const uint8_t encA[3] = {34, 25, 16};
const uint8_t encB[3] = {35, 33, 17};

// Electromagnet, switched through the MOSFET trigger module. Not used in
// Task 5.
#define MAGNET_PIN 23

// ---------------------------------------------------------------- encoders
// Encoder counts for one full turn of the wheel (x4 decoding, measured).
const float COUNTS_PER_REV = 2760.0f;

volatile long encoderCount[3] = {0, 0, 0};
volatile uint8_t lastEncState[3] = {0, 0, 0};

// Full quadrature decode table, indexed by (prevState << 2 | state), where
// state = (A << 1) | B. Gives +1, -1 or 0 per change.
const int8_t QUAD_TABLE[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

// Flips the sign once for every wheel, so that a positive motor command makes
// the count go up (the same direction the Task 4B lab calls forward). The
// wheel PID cannot settle if these two disagree.
const int8_t ENCODER_POLARITY = -1;

void IRAM_ATTR updateEncoder(int i) {
  uint8_t state = (digitalRead(encA[i]) << 1) | digitalRead(encB[i]);
  uint8_t index = (lastEncState[i] << 2) | state;
  encoderCount[i] += ENCODER_POLARITY * QUAD_TABLE[index];
  lastEncState[i] = state;
}
void IRAM_ATTR isrEnc0() { updateEncoder(0); }
void IRAM_ATTR isrEnc1() { updateEncoder(1); }
void IRAM_ATTR isrEnc2() { updateEncoder(2); }

// ---------------------------------------------------------------- MQTT
// robot/<name>/cmd_vel and robot/<name>/magnet, built in setup().
String MQTT_TOPIC_CMD;
String MQTT_TOPIC_MAGNET;

WiFiClient espClient;
PubSubClient mqttClient(espClient);
MinimalOTA ota;
SettingsStore settingsStore;

// Body velocity command, in the robot's own frame, normalised to -1..1:
//   vy    forward (towards the marker's top edge)
//   vx    sideways, to the robot's right
//   omega turning, clockwise seen from above
// Written by the network task (core 0), read by loop() (core 1): volatile so
// each core really re-reads memory instead of a cached register copy.
volatile float cmdVx = 0, cmdVy = 0, cmdOmega = 0;
volatile unsigned long lastCmdMs = 0;

// Manual wheel test from the web page's "Motor control" sliders: per-wheel
// targets in counts/s that bypass inverse kinematics while any slider is
// non-zero. An open page that only sends zeros never takes over from MQTT.
volatile bool manualActive = false;
volatile float manualCps[3] = {0, 0, 0};
volatile unsigned long lastManualMs = 0;

// ---------------------------------------------------------------- inverse kinematics
// Angle of each wheel around the robot, measured so that wheel i turns at
//   s_i = -sin(a_i) * vx - cos(a_i) * vy + omega
// Left 210, right 330, back 90: driving straight forward (vy only), the back
// wheel stays still and the left and right wheels push.
const float ALPHA_DEG[3] = {210.0f, 330.0f, 90.0f};

float targetCps[3] = {0, 0, 0};

// Outer loop: body velocity command -> per-wheel target speed.
void updateIK() {
  if (manualActive) {
    for (int i = 0; i < 3; i++) targetCps[i] = manualCps[i];
    return;
  }

  float s[3], maxMag = 0;
  for (int i = 0; i < 3; i++) {
    float a = radians(ALPHA_DEG[i]);
    s[i] = -sin(a) * cmdVx - cos(a) * cmdVy + cmdOmega;
    maxMag = max(maxMag, (float)fabs(s[i]));
  }
  // If any wheel would need more than full speed, scale all three down by the
  // same factor: the robot keeps its direction and only goes slower.
  float scale = (maxMag > 1.0f) ? (1.0f / maxMag) : 1.0f;
  for (int i = 0; i < 3; i++) {
    targetCps[i] = s[i] * scale * MAX_WHEEL_CPS;
  }
}

// ---------------------------------------------------------------- wheel PID
float Kp = 0.08f, Ki = 0.4f, Kd = 0.0f;
float integral[3] = {0, 0, 0};
float prevError[3] = {0, 0, 0};
long prevCount[3] = {0, 0, 0};

// Snapshots of the last updatePID() pass, for the serial print in loop().
float actualCpsDbg[3] = {0, 0, 0};
int pwmDbg[3] = {0, 0, 0};

void setMotorPwm(int i, int pwm) {
  if (pwm >= 0) { analogWrite(motorIn1[i], pwm); analogWrite(motorIn2[i], 0); }
  else          { analogWrite(motorIn1[i], 0);   analogWrite(motorIn2[i], -pwm); }
}

// Inner loop: per-wheel PID holding each wheel at its target speed.
void updatePID(float dtSec) {
  // A command of exactly zero means "stop", not "hold zero speed": skip the
  // PID and cut the PWM so the robot coasts instead of braking, and clear the
  // integral so nothing carries over into the next command.
  bool cmdIsZero = !manualActive &&
                   (cmdVx == 0.0f && cmdVy == 0.0f && cmdOmega == 0.0f);

  for (int i = 0; i < 3; i++) {
    long count = encoderCount[i];
    float actualCps = (count - prevCount[i]) / dtSec;
    prevCount[i] = count;

    if (cmdIsZero) {
      integral[i] = 0;
      prevError[i] = 0;
      setMotorPwm(i, 0);
      actualCpsDbg[i] = actualCps;
      pwmDbg[i] = 0;
      continue;
    }

    float error = targetCps[i] - actualCps;
    // Anti-windup: the integral cannot grow past +-2000.
    integral[i] = constrain(integral[i] + error * dtSec, -2000.0f, 2000.0f);
    float derivative = (error - prevError[i]) / dtSec;
    prevError[i] = error;

    int pwm = constrain((int)(Kp * error + Ki * integral[i] + Kd * derivative), -255, 255);
    setMotorPwm(i, pwm);

    actualCpsDbg[i] = actualCps;
    pwmDbg[i] = pwm;
  }
}

// The outer loop reacts to the command; the inner loop runs more often, so the
// wheel PID has time to settle between inverse kinematics updates.
const unsigned long OUTER_DT_MS = 50;   // inverse kinematics, 20 Hz
const unsigned long INNER_DT_MS = 20;   // wheel PID, 50 Hz
unsigned long lastOuterMs = 0, lastInnerMs = 0;

// One-shot measurement: spins each motor at full power for 2 s and prints its
// top speed in counts/s. Set MAX_WHEEL_CPS to the smallest of the three.
// Lift the wheels off the table before you use it.
void calibrateMaxSpeed() {
  for (int i = 0; i < 3; i++) {
    encoderCount[i] = 0;
    setMotorPwm(i, 255);
    delay(2000);
    setMotorPwm(i, 0);

    float cps = fabs(encoderCount[i] / 2.0f);
    Serial.print("Motor "); Serial.print(i);
    Serial.print(" max cps = "); Serial.println(cps);
    delay(500);
  }
}

// ---------------------------------------------------------------- receiving commands
// Called by PubSubClient whenever a message arrives on a subscribed topic.
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  // The magnet topic carries a plain "1" or "0", not JSON.
  if (String(topic) == MQTT_TOPIC_MAGNET) {
    bool on = (length > 0 && payload[0] == '1');
    digitalWrite(MAGNET_PIN, on ? HIGH : LOW);
    Serial.println(on ? "magnet ON" : "magnet OFF");
    return;
  }

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) {
    Serial.print("JSON parse failed: "); Serial.println(err.c_str());
    return;
  }

  cmdVx = doc["vx"] | 0.0f;          // a missing field counts as 0
  cmdVy = doc["vy"] | 0.0f;
  cmdOmega = doc["omega"] | 0.0f;
  lastCmdMs = millis();
}

// Web page "Motor control" sliders: per-wheel speeds in rad/s (A = left,
// B = right, C = back).
void onPageCmdVel(float wa, float wb, float wc) {
  float w[3] = {wa, wb, wc};
  bool anyNonZero = (wa != 0.0f || wb != 0.0f || wc != 0.0f);
  if (!anyNonZero) {
    manualActive = false;            // all sliders at 0: hand back to MQTT
    return;
  }
  for (int i = 0; i < 3; i++) {
    float cps = w[i] / (2.0f * PI) * COUNTS_PER_REV;
    manualCps[i] = constrain(cps, -MAX_WHEEL_CPS, MAX_WHEEL_CPS);
  }
  lastManualMs = millis();
  manualActive = true;
}

void onPageMagnet(bool on) {
  digitalWrite(MAGNET_PIN, on ? HIGH : LOW);
  Serial.println(on ? "magnet ON" : "magnet OFF");
}

// Non-blocking: at most one reconnect attempt every MQTT_RETRY_INTERVAL_MS, so
// a missing broker never starves the web page. After MQTT_MAX_FAILURES misses
// in a row it stops trying; press EN, or Save on the web page, to try again.
const unsigned long MQTT_RETRY_INTERVAL_MS = 3000;
const int MQTT_MAX_FAILURES = 5;
unsigned long lastMqttAttemptMs = 0;
int mqttFailureCount = 0;
bool mqttGaveUp = false;

void connectMqtt() {
  if (mqttGaveUp || mqttClient.connected()) return;
  unsigned long now = millis();
  if (now - lastMqttAttemptMs < MQTT_RETRY_INTERVAL_MS) return;
  lastMqttAttemptMs = now;

  Serial.print("Connecting to MQTT broker "); Serial.print(settingsStore.get().mqttBroker); Serial.print("...");
  String clientId = "esp32-cmd-" + robotName;
  if (mqttClient.connect(clientId.c_str())) {
    Serial.println(" connected.");
    mqttClient.subscribe(MQTT_TOPIC_CMD.c_str());
    mqttClient.subscribe(MQTT_TOPIC_MAGNET.c_str());
    mqttFailureCount = 0;
  } else {
    mqttFailureCount++;
    Serial.print(" failed, rc="); Serial.print(mqttClient.state());
    if (mqttFailureCount >= MQTT_MAX_FAILURES) {
      mqttGaveUp = true;
      Serial.println();
      Serial.println("MQTT unreachable after repeated attempts -- giving up so OTA/web stays responsive. Press EN or Save on the web page to retry.");
    } else {
      Serial.println(", retrying...");
    }
  }
}

// ---------------------------------------------------------------- web page: robot settings
void handleSettingsGet() {
  const RobotSettings& s = settingsStore.get();
  String j = String("{\"robotName\":\"") + s.robotName +
             "\",\"mqttBroker\":\"" + s.mqttBroker +
             "\",\"mqttPort\":" + s.mqttPort + "}";
  ota.web().send(200, "application/json", j);
}

void handleSettingsSet() {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, ota.web().arg("plain"));
  if (err || doc["mqttBroker"].isNull() || doc["mqttPort"].isNull()) {
    ota.web().send(400, "text/plain", "bad request");
    return;
  }

  RobotSettings s = settingsStore.get();
  String broker = doc["mqttBroker"].as<String>();
  broker.toCharArray(s.mqttBroker, sizeof(s.mqttBroker));
  s.mqttPort = doc["mqttPort"].as<uint16_t>();

  // A new name changes the web address, the MQTT topics and the hotspot
  // name, which are all set up at boot: save, answer the page, then restart.
  bool renamed = false;
  if (!doc["robotName"].isNull()) {
    String name = doc["robotName"].as<String>();
    if (!SettingsStore::isValidRobotName(name)) {
      ota.web().send(400, "text/plain", "Bad robot name: use r1, r2 or r3.");
      return;
    }
    renamed = (name != robotName);
    name.toCharArray(s.robotName, sizeof(s.robotName));
  }
  settingsStore.save(s);

  if (renamed) {
    ota.web().sendHeader("Connection", "close");
    ota.web().send(200, "text/plain", String("Saved. Restarting as ") + s.robotName + "...");
    Serial.print("Robot renamed to "); Serial.print(s.robotName); Serial.println(", restarting.");
    // Zero every command: loop(), on the other core, coasts the wheels.
    manualActive = false;
    cmdVx = 0; cmdVy = 0; cmdOmega = 0;
    delay(600);
    ESP.restart();
  }

  // PubSubClient keeps the pointer it is given, not a copy: point it at the
  // stored settings, which live as long as the program, never at the local s.
  mqttClient.disconnect();
  mqttClient.setServer(settingsStore.get().mqttBroker, settingsStore.get().mqttPort);
  mqttGaveUp = false;
  mqttFailureCount = 0;
  lastMqttAttemptMs = 0;

  ota.web().send(200, "text/plain", "Saved. Reconnecting to MQTT...");
}

// If no command arrives for this long (Wi-Fi lost, controller stopped), stop
// the robot instead of carrying on with an old command.
const unsigned long CMD_TIMEOUT_MS = 500;

// The web page and MQTT run on their own task, on core 0. loop() runs on
// core 1. A slow network call (an MQTT connect that times out) can then only
// stall the network task, never the control loop.
void networkTask(void*) {
  for (;;) {
    ota.loop();
    if (!mqttClient.connected()) connectMqtt();
    mqttClient.loop();
    vTaskDelay(1);
  }
}

void setup() {
  // Motors off before anything else.
  for (int i = 0; i < 3; i++) {
    pinMode(motorIn1[i], OUTPUT);
    pinMode(motorIn2[i], OUTPUT);
    digitalWrite(motorIn1[i], LOW);
    digitalWrite(motorIn2[i], LOW);
  }
  pinMode(MAGNET_PIN, OUTPUT);
  digitalWrite(MAGNET_PIN, LOW);

  Serial.begin(115200);

  // The saved settings come first: the robot's name decides its web address
  // and MQTT topics.
  settingsStore.begin();
  robotName = settingsStore.get().robotName;
  MQTT_TOPIC_CMD = "robot/" + robotName + "/cmd_vel";
  MQTT_TOPIC_MAGNET = "robot/" + robotName + "/magnet";
  Serial.print("hb_firmware, robot "); Serial.println(robotName);

  ota.begin(WIFI_SSID, WIFI_PASSWORD, robotName.c_str());
  ota.web().on("/api/settings", HTTP_GET, handleSettingsGet);
  ota.web().on("/api/settings", HTTP_POST, handleSettingsSet);
  ota.onCmdVel(onPageCmdVel);
  ota.onMagnet(onPageMagnet);

  mqttClient.setServer(settingsStore.get().mqttBroker, settingsStore.get().mqttPort);
  mqttClient.setCallback(onMqttMessage);

  for (int i = 0; i < 3; i++) {
    pinMode(encA[i], INPUT_PULLUP);
    pinMode(encB[i], INPUT_PULLUP);
    lastEncState[i] = (digitalRead(encA[i]) << 1) | digitalRead(encB[i]);
  }

  attachInterrupt(digitalPinToInterrupt(encA[0]), isrEnc0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB[0]), isrEnc0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA[1]), isrEnc1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB[1]), isrEnc1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encA[2]), isrEnc2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB[2]), isrEnc2, CHANGE);

  // Uncomment once per robot, with the wheels in the air, to measure
  // MAX_WHEEL_CPS. Comment it out again afterwards.
  // calibrateMaxSpeed();

  updateIK();
  lastOuterMs = lastInnerMs = millis();

  xTaskCreatePinnedToCore(networkTask, "network", 8192, nullptr, 1, nullptr, 0);
}

// How far the real loop timing drifts from OUTER_DT_MS / INNER_DT_MS, printed
// every 2 s and then reset.
unsigned long outerDtMin = 999999, outerDtMax = 0;
unsigned long innerDtMin = 999999, innerDtMax = 0;

void loop() {
  unsigned long now = millis();

  if (now - lastCmdMs > CMD_TIMEOUT_MS) {
    cmdVx = 0;
    cmdVy = 0;
    cmdOmega = 0;
  }
  if (manualActive && now - lastManualMs > CMD_TIMEOUT_MS) {
    manualActive = false;            // the web page stopped sending
  }

  if (now - lastOuterMs >= OUTER_DT_MS) {
    unsigned long actualDt = now - lastOuterMs;
    outerDtMin = min(outerDtMin, actualDt);
    outerDtMax = max(outerDtMax, actualDt);
    updateIK();
    lastOuterMs = now;
  }

  if (now - lastInnerMs >= INNER_DT_MS) {
    unsigned long actualDt = now - lastInnerMs;
    innerDtMin = min(innerDtMin, actualDt);
    innerDtMax = max(innerDtMax, actualDt);
    updatePID(actualDt / 1000.0f);
    lastInnerMs = now;
  }

  static unsigned long lastReportMs = 0;
  if (now - lastReportMs >= 200) {
    for (int i = 0; i < 3; i++) {
      Serial.print("w"); Serial.print(i);
      Serial.print(" tgt="); Serial.print(targetCps[i]);
      Serial.print(" act="); Serial.print(actualCpsDbg[i]);
      Serial.print(" pwm="); Serial.print(pwmDbg[i]);
      Serial.print("   ");
    }
    Serial.println();
    lastReportMs = now;
  }

  static unsigned long lastTimingReportMs = 0;
  if (now - lastTimingReportMs >= 2000) {
    Serial.print("outer dt (target "); Serial.print(OUTER_DT_MS);
    Serial.print("ms) min="); Serial.print(outerDtMin);
    Serial.print(" max="); Serial.print(outerDtMax);
    Serial.print("   inner dt (target "); Serial.print(INNER_DT_MS);
    Serial.print("ms) min="); Serial.print(innerDtMin);
    Serial.print(" max="); Serial.println(innerDtMax);

    outerDtMin = innerDtMin = 999999;
    outerDtMax = innerDtMax = 0;
    lastTimingReportMs = now;
  }
}
