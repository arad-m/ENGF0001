#include <WiFi.h>
#include <PubSubClient.h>   // Library Manager: "PubSubClient" by Nick O'Leary
#include "UartMessages.h"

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

MessageBuffer uartBuffer;    // lines from the Nano
MessageBuffer benchBuffer;   // lines typed in the Serial Monitor

void publishReading(Channel channel, float value) {
  switch (channel) {
    case Channel::Temperature: mqtt.publish("plant/heating/temp", String(value, 1).c_str()); break;
    case Channel::RPM:         mqtt.publish("plant/stirring/rpm", String(value, 0).c_str()); break;
    case Channel::PH:          mqtt.publish("plant/ph/value",     String(value, 2).c_str()); break;
    default: break;
  }
}

// Called for each complete line from the Nano, e.g. "@DATA,TEMP,36.4*XX".
void onNanoLine(const char *line) {
  Message msg;
  Channel channel;
  float value;
  if (!parseFrame(line, msg) || !parseData(msg, channel, value)) {
    Serial.print("Bad line from Nano: "); Serial.println(line);
    return;
  }
  publishReading(channel, value);
}

// Test without the Nano: type a line in the Serial Monitor (115200, "Newline"), no "@" or CRC needed.
// "DATA,TEMP,36.4" publishes as if the Nano sent it; "SET,1,TEMP_SP,37.0" is sent to the Nano.
void onBenchLine(const char *line) {
  Message msg;
  Channel channel;
  float value;
  Instruction instruction;
  if (parsePayload(line, msg) && parseData(msg, channel, value)) {
    publishReading(channel, value);
    Serial.println("published");
  } else if (parsePayload(line, msg) && parseInstruction(msg, instruction)) {
    Serial.println(sendMessage(Serial1, msg.payload) ? "sent to Nano" : "send failed");
  } else {
    Serial.println("? try DATA,TEMP,36.4 | DATA,RPM,600 | DATA,PH,7.0 | SET,1,TEMP_SP,37.0");
  }
}

uint32_t nextSetId = 1;

// Dashboard target arrives on plant/<subsystem>/set; forward it to the Nano as "SET,<id>,<CH>_SP,<value>".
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

  char line[MAX_PAYLOAD_LENGTH + 1];
  snprintf(line, sizeof(line), "SET,%lu,%s,%s",
           static_cast<unsigned long>(nextSetId++), channelName(channel, true), text);
  if (!sendMessage(Serial1, line)) { Serial.print("UART send failed: "); Serial.println(line); }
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
    if (mqtt.connect(id.c_str())) {
      Serial.println(" connected");
      mqtt.subscribe("plant/+/set", 1);   // retained targets are delivered right after subscribing
    } else {
      Serial.print(" failed rc="); Serial.println(mqtt.state());
      delay(2000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Reactor bridge starting");
  Serial1.begin(LINK_BAUD, SERIAL_8N1, NANO_RX_PIN, NANO_TX_PIN);
  connectWifi();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWifi();
  if (!mqtt.connected()) connectMqtt();
  mqtt.loop();   // keeps the connection alive; call it every pass

  receiveMessages(Serial1, uartBuffer, onNanoLine);    // publishes each reading as it arrives
  receiveMessages(Serial, benchBuffer, onBenchLine);   // test input from the Serial Monitor
}
