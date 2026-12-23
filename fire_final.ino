
#include <ESP32Servo.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// ===== PIN CONNECTIONS =====
#define IN1_PIN 26
#define IN2_PIN 27
#define IN3_PIN 33
#define IN4_PIN 23

#define TRIG_PIN 4
#define ECHO_PIN 35
#define FLAME_PIN 34
#define SERVO_PIN 13
#define RELAY_PIN 21

// ===== SETTINGS =====
#define RELAY_ON HIGH
#define RELAY_OFF LOW
#define ESPNOW_CHANNEL 1

const int OBSTACLE_CM = 20;
const unsigned long ALERT_TIMEOUT = 3000;

// ===== PUMP HOLD SETTINGS =====
const unsigned long PUMP_HOLD_MS = 3000;
unsigned long lastFlameTime = 0;
bool flameSeen = false;

// ===== WAREHOUSE MESSAGE =====
struct Message {
  int smokeDetected;
  int zone;
  int sensorValue;
};

volatile bool warehouseAlert = false;
volatile int receivedZone = 0;
volatile unsigned long lastAlertTime = 0;

Servo sensorServo;

// ===== ESP-NOW RECEIVER =====
void onDataReceive(const uint8_t *mac,
                   const uint8_t *data,
                   int length) {

  if (length == sizeof(Message)) {
    Message incoming;
    memcpy(&incoming, data, sizeof(incoming));

    receivedZone = incoming.zone;
    lastAlertTime = millis();
    warehouseAlert = (incoming.smokeDetected == 1);
  }
}

// ===== MOTOR CONTROL =====
void setMotors(int left, int right) {

  digitalWrite(IN1_PIN, left > 0);
  digitalWrite(IN2_PIN, left < 0);

  digitalWrite(IN3_PIN, right > 0);
  digitalWrite(IN4_PIN, right < 0);
}

void stopRobot() {
  setMotors(0, 0);
}

// ===== PUMP CONTROL =====
void setPump(bool on) {
  digitalWrite(RELAY_PIN,
               on ? RELAY_ON : RELAY_OFF);
}

// ===== FLAME DETECTION =====
bool flameDetected() {
  return digitalRead(FLAME_PIN) == LOW;
}

// ===== ALERT CHECK =====
bool alertActive() {
  return warehouseAlert &&
         (millis() - lastAlertTime < ALERT_TIMEOUT);
}

// ===== ULTRASONIC SENSOR =====
int readDistanceCm() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);

  if (duration == 0) {
    return -1;
  }

  int distance = duration * 0.0343 / 2;

  if (distance < 2 || distance > 400) {
    return -1;
  }

  return distance;
}

// ===== SAFE WAIT =====
bool safeWait(int duration) {

  unsigned long start = millis();

  while (millis() - start < duration) {

    if (!alertActive() || flameDetected()) {
      stopRobot();
      setPump(false);
      return false;
    }

    delay(10);
  }

  return true;
}

// ===== OBSTACLE AVOIDANCE =====
void avoidObstacle() {

  stopRobot();
  setPump(false);

  // Scan left
  sensorServo.write(160);

  if (!safeWait(450)) return;

  int leftDistance = readDistanceCm();

  // Scan right
  sensorServo.write(20);

  if (!safeWait(450)) return;

  int rightDistance = readDistanceCm();

  // Return to centre
  sensorServo.write(90);

  if (!safeWait(450)) return;

  Serial.print("Left: ");
  Serial.println(leftDistance);

  Serial.print("Right: ");
  Serial.println(rightDistance);

  if (leftDistance > OBSTACLE_CM &&
      leftDistance >= rightDistance) {

    Serial.println("Turning Left");
    setMotors(-1, 1);

  } else if (rightDistance > OBSTACLE_CM) {

    Serial.println("Turning Right");
    setMotors(1, -1);

  } else {

    Serial.println("No Clear Path");
    stopRobot();
    return;
  }

  safeWait(350);
  stopRobot();
}

// ===== SETUP =====
void setup() {

  Serial.begin(115200);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLAME_PIN, INPUT);

  digitalWrite(RELAY_PIN, RELAY_OFF);
  pinMode(RELAY_PIN, OUTPUT);

  stopRobot();
  setPump(false);

  // Servo setup
  sensorServo.setPeriodHertz(50);
  sensorServo.attach(SERVO_PIN, 500, 2400);
  sensorServo.write(90);

  // ESP-NOW setup
  WiFi.mode(WIFI_STA);

  esp_wifi_set_channel(
    ESPNOW_CHANNEL,
    WIFI_SECOND_CHAN_NONE
  );

  Serial.print("Robot MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW Failed");

    stopRobot();
    setPump(false);

    while (true) {
      delay(1000);
    }
  }

  esp_now_register_recv_cb(onDataReceive);

  Serial.println("Robot Ready");
  Serial.println("Waiting for Warehouse Alert");

  delay(500);
}

// ===== MAIN LOOP =====
void loop() {

  // No warehouse alert
  if (!alertActive()) {

    stopRobot();
    setPump(false);
    flameSeen = false;

    sensorServo.write(90);

    Serial.println("Waiting for Alert");

    delay(100);
    return;
  }

  // Warehouse alert received
  Serial.print("Warehouse Alert | Zone: ");
  Serial.println(receivedZone);

  // Check flame sensor
  if (flameDetected()) {

    stopRobot();

    sensorServo.write(90);

    lastFlameTime = millis();
    flameSeen = true;

    setPump(true);

    Serial.println("FLAME DETECTED");
    Serial.println("PUMP ON");

    delay(20);
    return;
  }

  // Keep pump ON for 3 seconds after flame disappears
  if (flameSeen &&
      millis() - lastFlameTime < PUMP_HOLD_MS) {

    stopRobot();
    sensorServo.write(90);

    setPump(true);

    Serial.println("PUMP HOLD - 3 SECONDS");

    delay(20);
    return;
  }

  // Turn pump OFF after hold time
  flameSeen = false;
  setPump(false);

  Serial.println("No Flame | Pump OFF");

  // Check obstacle
  int distance = readDistanceCm();

  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  // Invalid ultrasonic reading
  if (distance == -1) {

    stopRobot();

    Serial.println("Ultrasonic Reading Invalid");

    delay(100);
    return;
  }

  // Obstacle detected
  if (distance <= OBSTACLE_CM) {

    stopRobot();

    Serial.println("Obstacle Detected");

    avoidObstacle();

    return;
  }

  // Move forward
  setMotors(1, 1);

  Serial.println("Moving Forward");

  safeWait(60);
}
