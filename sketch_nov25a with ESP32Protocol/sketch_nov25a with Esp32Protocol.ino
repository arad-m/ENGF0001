#include <WiFi.h>
#include <PubSubClient.h>   // Library Manager: "PubSubClient" by Nick O'Leary
#include <atomic>
#include <mutex>
#include "Esp32Protocol.h"

//const char* WIFI_SSID = "Arad's iPhone";
const char* WIFI_SSID = "AradsiPhone";
const char* WIFI_PASS = "11111111";
const char* MQTT_HOST = "172.20.10.2";   // laptop IP (run ipconfig / ifconfig)
const int   MQTT_PORT = 1883;

// ESP32 WROVER DevKitC: UART link to the Nano. GPIO16/17 are taken by the WROVER's PSRAM, so use 26/27.
const int NANO_RX_PIN = 26;   // ESP32 RX  <- Nano TX (through the 5V->3.3V divider)
const int NANO_TX_PIN = 27;   // ESP32 TX  -> Nano RX

WiFiClient espClient;
PubSubClient mqtt(espClient);
std::mutex mqttLock;   // PubSubClient is not thread-safe: loop() and telemetryTask both use it

// ---------------- Esp32Protocol.h implementation ----------------

HardwareSerial &nanoLink = Serial1;
QueueHandle_t telemetryQueue;
Stream *benchPort = nullptr;
MessageBuffer linkBuffer, benchBuffer;
uint32_t receivedCount = 0;
std::atomic<uint32_t> nextSetId{1};

void queueReading(Channel channel, float value) {
  TelemetryMessage message = {channel, ++receivedCount, value};
  // Full queue: drop the oldest reading, a newer one is worth more.
  if (xQueueSend(telemetryQueue, &message, 0) != pdTRUE) {
    TelemetryMessage stale;
    xQueueReceive(telemetryQueue, &stale, 0);
    xQueueSend(telemetryQueue, &message, 0);
  }
}

// Nano line: "@DATA,TEMP,36.4*XX"
void onLinkLine(const char *line) {
  Message msg;
  Channel channel;
  float value;
  if (parseFrame(line, msg) && parseData(msg, channel, value)) queueReading(channel, value);
  else if (benchPort) { benchPort->print("Bad line from Nano: "); benchPort->println(line); }
}

// Bench command typed in the Serial Monitor, no envelope:
// "DATA,TEMP,36.4" fakes a Nano reading; "SET,1,TEMP_SP,37.0" or "CMD,1,STOP" goes to the Nano as-is.
void onBenchLine(const char *line) {
  Message msg;
  Channel channel;
  float value;
  Instruction instruction;
  if (!parsePayload(line, msg)) { benchPort->println("? bad payload"); return; }
  if (parseData(msg, channel, value)) queueReading(channel, value);
  else if (parseInstruction(msg, instruction)) benchPort->println(sendMessage(nanoLink, msg.payload) ? "sent" : "send failed");
  else benchPort->println("? expected DATA,<CH>,<v> | SET,<id>,<CH>_SP,<v> | CMD,<id>,STOP");
}

void receiveTask(void *) {
  for (;;) {
    receiveMessages(nanoLink, linkBuffer, onLinkLine);
    if (benchPort) receiveMessages(*benchPort, benchBuffer, onBenchLine);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void beginTelemetry(Stream *usbMonitor) {
  benchPort = usbMonitor;
  nanoLink.begin(LINK_BAUD, SERIAL_8N1, NANO_RX_PIN, NANO_TX_PIN);
  telemetryQueue = xQueueCreate(16, sizeof(TelemetryMessage));
  xTaskCreate(receiveTask, "uartRx", 4096, nullptr, 1, nullptr);
}

TelemetryMessage readTelemetry() {
  TelemetryMessage message;
  xQueueReceive(telemetryQueue, &message, portMAX_DELAY);
  return message;
}

bool sendSetPoint(Channel channel, float setPoint) {
  if (channel == Channel::Invalid || !isfinite(setPoint)) return false;
  char payload[MAX_PAYLOAD_LENGTH + 1];
  snprintf(payload, sizeof(payload), "SET,%lu,%s,%.2f",
           static_cast<unsigned long>(nextSetId++), channelName(channel, true), setPoint);
  return sendMessage(nanoLink, payload);
}

// ---------------- MQTT bridge ----------------

// Nano reading -> dashboard. readTelemetry() waits for data, so it runs in its own task.
void telemetryTask(void *) {
  for (;;) {
    TelemetryMessage m = readTelemetry();
    const char *topic;
    unsigned int decimals;
    switch (m.channel) {
      case Channel::Temperature: topic = "plant/heating/temp"; decimals = 1; break;
      case Channel::RPM:         topic = "plant/stirring/rpm"; decimals = 0; break;
      case Channel::PH:          topic = "plant/ph/value";     decimals = 2; break;
      default: continue;
    }
    std::lock_guard<std::mutex> lock(mqttLock);
    if (mqtt.connected()) mqtt.publish(topic, String(m.value, decimals).c_str());
  }
}

// Dashboard target (plant/<subsystem>/set) -> Nano. Runs inside mqtt.loop(), so mqttLock is already held.
// Range clamping is the Nano's job (spec safety section); here we only reject non-numbers.
void onMqttMessage(char *topic, byte *payload, unsigned int length) {
  char text[16];
  if (length == 0 || length >= sizeof(text)) return;
  memcpy(text, payload, length);
  text[length] = '\0';

  Channel channel = Channel::Invalid;
  if      (!strcmp(topic, "plant/heating/set"))  channel = Channel::Temperature;   // Desired_Temp
  else if (!strcmp(topic, "plant/stirring/set")) channel = Channel::RPM;           // Desired_RPM
  else if (!strcmp(topic, "plant/ph/set"))       channel = Channel::PH;            // Desired_PH

  float value;
  if (channel == Channel::Invalid || !parseValue(text, value)) {
    Serial.print("Bad target on "); Serial.print(topic); Serial.print(": "); Serial.println(text);
    return;
  }
  if (!sendSetPoint(channel, value)) { Serial.print("UART send failed for "); Serial.println(topic); }
}

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.print(" OK, IP: "); Serial.println(WiFi.localIP());
}

void connectMqtt() {
  while (!mqtt.connected()) {
    Serial.print("MQTT...");
    // unique client ID, otherwise the broker kicks out duplicates
    String id = "esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    bool ok;
    {
      std::lock_guard<std::mutex> lock(mqttLock);
      ok = mqtt.connect(id.c_str());
      if (ok) mqtt.subscribe("plant/+/set", 1);   // retained targets are delivered right after subscribing
    }
    if (ok) Serial.println(" connected");
    else { Serial.print(" failed rc="); Serial.println(mqtt.state()); delay(2000); }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Reactor bridge starting");
  beginTelemetry(&Serial);   // also accepts bench commands typed in the Serial Monitor
  connectWifi();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  xTaskCreate(telemetryTask, "mqttPub", 4096, nullptr, 1, nullptr);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWifi();
  if (!mqtt.connected()) connectMqtt();
  {
    std::lock_guard<std::mutex> lock(mqttLock);
    mqtt.loop();   // keeps the connection alive and delivers dashboard targets
  }
  delay(10);   // let telemetryTask take the lock
}
