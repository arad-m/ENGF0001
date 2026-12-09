#pragma once

#include "UartMessages.h"

struct TelemetryMessage {
    Channel channel;
    uint32_t sequenceNumber;
    float value;
};

// Start UART reception in setup() so readings can queue before the first read.
// The optional USB port enables the standalone sketch's bench commands.
void beginTelemetry(Stream *usbMonitor = nullptr);

// Remove and return the oldest unread DATA message. An empty queue waits for data.
TelemetryMessage readTelemetry();

// Write a SET frame to the Nano UART. True means written, not executed.
bool sendSetPoint(Channel channel, float setPoint);
