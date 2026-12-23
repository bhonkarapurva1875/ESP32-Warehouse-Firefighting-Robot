#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define SMOKE_SENSOR 34
#define BUZZER_PIN   13
#define THRESHOLD    700
#define ZONE_ID      1
#define ESPNOW_CHANNEL 1

// Robot ESP32 MAC address
uint8_t robotMAC[] = {0xD8, 0xBC, 0x38, 0xFE, 0xBA, 0x04};

struct Message {
  int smokeDetected;
  int zone;
  int sensorValue;
};

Message message;
unsigned long lastSend = 0;

void setup() {
  Serial.begin(115200);

  pinMode(SMOKE_SENSOR, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print("Warehouse MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, robotMAC, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Robot peer add failed");
    return;
  }

  Serial.println("Warehouse transmitter ready");
}

void loop() {
  int sensorValue = analogRead(SMOKE_SENSOR);
  bool smoke = sensorValue > THRESHOLD;

  digitalWrite(BUZZER_PIN, smoke ? HIGH : LOW);

  message.smokeDetected = smoke ? 1 : 0;
  message.zone = ZONE_ID;
  message.sensorValue = sensorValue;

  Serial.print("Smoke value: ");
  Serial.print(sensorValue);
  Serial.println(smoke ? "  SMOKE DETECTED" : "  NORMAL");

  // Send the current status every 500 ms
  if (millis() - lastSend >= 500) {
    esp_err_t result = esp_now_send(
      robotMAC,
      (uint8_t *)&message,
      sizeof(message)
    );

    Serial.println(result == ESP_OK ? "Status sent to robot" : "Send failed");
    lastSend = millis();
  }

  delay(100);
}