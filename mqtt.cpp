// MQTT

#include <WiFi.h>
#include <PubSubClient.h>
#include "main.h"
#include "lidar.h"

// ---------- MQTT settings ----------
const char* WIFI_SSID      = "Wokwi-GUEST";
const char* WIFI_PASSWORD  = "";
const char* MQTT_HOST      = "broker.hivemq.com";
const uint16_t MQTT_PORT   = 1883;
const char* TOPIC_SCAN     = "lidarcrane/scan";
const char* TOPIC_ONLINE   = "lidarcrane/online";

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

// Starts Wi-Fi without waiting for it to connect
void ConnectToWiFi() 
{
  Serial.println("Connecting to Wi-Fi");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, 6);   // Wokwi-GUEST is on channel 6
}

void SetupMqtt() 
{
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setBufferSize(1100);          // buffer size
}

// Keeps the MQTT connection up, retrying every 2 seconds
void maintainMqtt() 
{
  static uint32_t lastAttempt = 0;
  if (mqttClient.connected()) {
    mqttClient.loop();
    return;
  }
  if (WiFi.status() != WL_CONNECTED || millis() - lastAttempt < 2000) return;
  lastAttempt = millis();
  String clientId = "lidarcrane-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  // broker publishes "offline" if this node disappears
  if (mqttClient.connect(clientId.c_str(), TOPIC_ONLINE, 1, true, "offline")) {
    mqttClient.publish(TOPIC_ONLINE, "online", true);
    Serial.println("MQTT connected");
  } else {
    Serial.printf("MQTT connect failed, state %d\n", mqttClient.state());
  }
}

// Publishes the latest scan, if there is a new one
void publishScan() 
{
  static ScanMsg msg;
  if (!mqttClient.connected()) return;
  if (xQueueReceive(scanQueue, &msg, 0) != pdTRUE) return;
  mqttClient.publish(TOPIC_SCAN, msg.json);
}

// Runs on core 0, so loop() never waits on Wi-Fi or MQTT
void networkTask(void*) 
{
  ConnectToWiFi();
  SetupMqtt();
  for (;;) {
    maintainMqtt();
    publishScan();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}