#ifndef UART_MESSAGES_H
#define UART_MESSAGES_H

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Wire format: @<ASCII CSV payload>*<two CRC-8/ATM hex digits>\n
// The USB console uses the same CSV payload without the envelope.
const size_t MAX_MESSAGE_LENGTH = 80;  // before CR/LF, including envelope
const size_t MAX_PAYLOAD_LENGTH = MAX_MESSAGE_LENGTH - 4;
const unsigned long LINK_BAUD = 9600;

struct MessageBuffer {
    char data[MAX_MESSAGE_LENGTH + 1] = {};
    size_t length = 0;
    bool discarding = false;
    bool sawCR = false;
};

inline void receiveMessages(Stream &port, MessageBuffer &buffer,
                            void (*onLine)(const char *)) {
    // Limit work per loop so continuous input cannot starve subsystem updates.
    for (unsigned int n = 0; n < 128 && port.available() > 0; ++n) {
        int c = port.read();
        if (c < 0) break;
        if (c == '\n') {
            buffer.data[buffer.length] = '\0';
            if (!buffer.discarding && buffer.length) onLine(buffer.data);
            buffer.length = 0;
            buffer.discarding = buffer.sawCR = false;
        } else if (!buffer.discarding) {
            if (buffer.sawCR) buffer.discarding = true;
            else if (c == '\r') buffer.sawCR = true;
            else if (c < 32 || c > 126 || buffer.length == MAX_MESSAGE_LENGTH)
                buffer.discarding = true;
            else buffer.data[buffer.length++] = static_cast<char>(c);
        }
    }
}

inline uint8_t messageCRC(const char *s, size_t size) {
    uint8_t crc = 0;
    while (size--) {
        crc ^= static_cast<uint8_t>(*s++);
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1;
    }
    return crc;
}

inline bool sendMessage(Stream &port, const char *payload) {
    size_t size = strlen(payload);
    if (!size || size > MAX_PAYLOAD_LENGTH) return false;
    char wire[MAX_MESSAGE_LENGTH + 2];
    for (size_t i = 0; i < size; ++i) {
        if (payload[i] < 32 || payload[i] > 126 ||
            payload[i] == '@' || payload[i] == '*') return false;
    }
    snprintf(wire, sizeof(wire), "@%s*%02X\n", payload,
             static_cast<unsigned>(messageCRC(payload, size)));
    return port.print(wire) == size + 5;
}

struct Message {
    char payload[MAX_PAYLOAD_LENGTH + 1];
    char fields[MAX_PAYLOAD_LENGTH + 1];
    const char *part[4];
    uint8_t count;
    bool is(const char *type, uint8_t expected) const {
        return count == expected && strcmp(part[0], type) == 0;
    }
};

inline bool parsePayload(const char *text, Message &msg) {
    size_t size = strlen(text);
    if (!size || size > MAX_PAYLOAD_LENGTH) return false;
    memcpy(msg.payload, text, size + 1);
    memcpy(msg.fields, text, size + 1);
    msg.count = 1;
    msg.part[0] = msg.fields;
    for (size_t i = 0; i < size; ++i) {
        char c = msg.fields[i];
        if (c < 33 || c > 126 || c == '@' || c == '*') return false;
        if (c != ',') continue;
        if (!i || i + 1 == size || msg.fields[i-1] == '\0' || msg.count == 4)
            return false;
        msg.fields[i] = '\0';
        msg.part[msg.count++] = msg.fields + i + 1;
    }
    return true;
}

inline bool parseFrame(const char *wire, Message &msg) {
    size_t size = strlen(wire);
    if (size < 6 || size > MAX_MESSAGE_LENGTH || wire[0] != '@' ||
        wire[size-3] != '*') return false;
    size_t length = size - 4;
    char expected[3];
    snprintf(expected, sizeof(expected), "%02X",
             static_cast<unsigned>(messageCRC(wire + 1, length)));
    if (strcmp(wire + size - 2, expected) != 0) return false;
    char payload[MAX_PAYLOAD_LENGTH + 1];
    memcpy(payload, wire + 1, length);
    payload[length] = '\0';
    return parsePayload(payload, msg);
}

// Positive decimal IDs with no leading zero.
inline bool parseId(const char *s, uint32_t &id) {
    if (*s < '1' || *s > '9') return false;
    id = 0;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        uint8_t digit = *s - '0';
        if (id > (UINT32_MAX - digit) / 10) return false;
        id = id * 10 + digit;
    }
    return true;
}

enum class Channel : uint8_t { Temperature, PH, RPM, Invalid };
inline const char *channelName(Channel channel, bool target = false) {
    switch (channel) {
        case Channel::Temperature: return target ? "TEMP_SP" : "TEMP";
        case Channel::PH:          return target ? "PH_SP" : "PH";
        case Channel::RPM:         return target ? "RPM_SP" : "RPM";
        default:                   return "";
    }
}

inline Channel parseChannel(const char *name, bool target) {
    for (uint8_t i = 0; i < 3; ++i) {
        Channel ch = static_cast<Channel>(i);
        if (!strcmp(name, channelName(ch, target))) return ch;
    }
    return Channel::Invalid;
}

inline bool parseValue(const char *s, float &value) {
    const char *p = s;
    if (*p == '-') ++p;
    if (*p < '0' || *p > '9') return false;
    while (*p >= '0' && *p <= '9') ++p;
    if (*p == '.') {
        ++p;
        if (*p < '0' || *p > '9') return false;
        while (*p >= '0' && *p <= '9') ++p;
    }
    if (*p) return false;
    value = static_cast<float>(atof(s));
    return isfinite(value);
}

enum class InstructionType : uint8_t { SetTarget, Stop };
struct Instruction {
    InstructionType type;
    uint32_t id;
    Channel channel;  // SetTarget only
    float value;      // SetTarget only
};

inline bool parseInstruction(const Message &msg, Instruction &instruction) {
    uint32_t id;
    if (msg.count < 2 || !parseId(msg.part[1], id)) return false;
    if (msg.is("SET", 4)) {
        Channel channel = parseChannel(msg.part[2], true);
        float value;
        if (channel == Channel::Invalid || !parseValue(msg.part[3], value)) return false;
        instruction = {InstructionType::SetTarget, id, channel, value};
        return true;
    }
    if (!msg.is("CMD", 3) || strcmp(msg.part[2], "STOP")) return false;
    instruction = {InstructionType::Stop, id, Channel::Invalid, 0};
    return true;
}

inline bool parseData(const Message &msg, Channel &channel, float &value) {
    if (!msg.is("DATA", 3)) return false;
    channel = parseChannel(msg.part[1], false);
    return channel != Channel::Invalid && parseValue(msg.part[2], value);
}
#endif
