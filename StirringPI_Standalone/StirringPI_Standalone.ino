/*
  UCL Challenge 2 - Arduino Nano ESP32 独立搅拌转速控制器
  按用户此前粘贴的成功运行版本恢复。
  D10 接 MOSFET 栅极，D2 接经过外部电阻分压的霍尔信号。
  串口监视器：115200，行结束选 Newline 或 Both NL & CR。
  START：启动并以500 RPM为目标。STOP：关闭电机驱动。
*/
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <ctype.h>
#include <string.h>
#include <math.h>

constexpr uint8_t motorPin = D10;
constexpr uint8_t encoderPin = D2;
constexpr float targetRPM = 500.0f;
constexpr float motorKv = 250.0f;
constexpr float motorTimeConstant = 0.15f;
constexpr float pulsesPerRevolution = 70.0f;
constexpr float supplyVoltage = 5.0f;
constexpr float omega0 = 1.0f / motorTimeConstant;
constexpr float omegaN = omega0;
constexpr float damping = 1.0f;
constexpr float kp = (2.0f * damping * omegaN / omega0 - 1.0f) / motorKv;
constexpr float ki = omegaN * omegaN / (motorKv * omega0);
constexpr uint32_t pwmFrequency = 20000;
constexpr uint8_t pwmResolution = 10;
constexpr uint8_t pwmChannel = 0;
constexpr int pwmMaximum = (1 << pwmResolution) - 1;
constexpr uint32_t controlPeriodUs = 10000;
constexpr uint32_t reportPeriodMs = 100;

constexpr uint32_t minimumPulseUs = 60000000UL / (1500UL * 70UL);
constexpr uint32_t speedTimeoutUs = 100000;
constexpr uint32_t feedbackTimeoutUs = 500000;
constexpr uint32_t startupAllowanceUs = 1000000;

portMUX_TYPE sensorLock = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t pulseTimes[8] = {};
volatile uint32_t lastPulseUs = 0;
volatile uint32_t sevenPeriodsUs = 0;
volatile uint8_t writeIndex = 0;
volatile uint8_t storedPulses = 0;

bool running = false;
bool pwmReady = false;
uint32_t startedUs = 0;
uint32_t previousControlUs = 0;
uint32_t previousReportMs = 0;
float integralVoltage = 0.0f;
float measuredRPM = 0.0f;
int motorPWM = 0;
char command[16] = {};
size_t commandLength = 0;
bool commandOverflow = false;

void ARDUINO_ISR_ATTR sensePulse() {
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&sensorLock);
  const uint32_t interval = now - lastPulseUs;
  if (storedPulses > 0 && interval < minimumPulseUs) {
    portEXIT_CRITICAL_ISR(&sensorLock);
    return;
  }
  if (interval > speedTimeoutUs) storedPulses = 0;
  lastPulseUs = now;
  pulseTimes[writeIndex] = now;
  if (storedPulses < 8) ++storedPulses;
  writeIndex = (writeIndex + 1) % 8;
  if (storedPulses == 8) {
    sevenPeriodsUs = now - pulseTimes[writeIndex];
  }
  portEXIT_CRITICAL_ISR(&sensorLock);
}

void writeMotor(int duty) {
  motorPWM = duty;
  if (!pwmReady) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  ledcWrite(motorPin, lroundf(duty * 1024.0f / pwmMaximum));
#elif ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(motorPin, duty);
#else
  ledcWrite(pwmChannel, duty);
#endif
}

void stopMotor(const char *message) {
  running = false;
  integralVoltage = 0.0f;
  writeMotor(0);
  Serial.println(message);
}

void startMotor() {
  if (!pwmReady) {
    Serial.println("PWM setup failed. Check board selection.");
    return;
  }
  if (running) {
    Serial.println("Already running at target 500 RPM.");
    return;
  }
  portENTER_CRITICAL(&sensorLock);
  storedPulses = 0;
  writeIndex = 0;
  sevenPeriodsUs = 0;
  lastPulseUs = 0;
  portEXIT_CRITICAL(&sensorLock);
  integralVoltage = 0.0f;
  measuredRPM = 0.0f;
  startedUs = previousControlUs = micros();
  running = true;
  Serial.println("START - target 500 RPM");
}

void readCommands() {
  while (Serial.available()) {
    const char input = Serial.read();
    if (input == '\n' || input == '\r') {
      if (commandOverflow) {
        Serial.println("Command too long. Send START or STOP.");
      } else if (commandLength > 0) {
        command[commandLength] = '\0';
        if (strcmp(command, "START") == 0) startMotor();
        else if (strcmp(command, "STOP") == 0) stopMotor("STOP");
        else Serial.println("Send START or STOP.");
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (!commandOverflow) {
      if (commandLength < sizeof(command) - 1) {
        command[commandLength++] = toupper((unsigned char)input);
      } else {
        commandOverflow = true;
      }
    }
  }
}

void updateController(uint32_t now) {
  const uint32_t elapsedUs = now - previousControlUs;
  if (elapsedUs < controlPeriodUs) return;
  previousControlUs = now;
  const float dt = elapsedUs * 1.0e-6f;

  portENTER_CRITICAL(&sensorLock);
  const uint32_t pulseTime = lastPulseUs;
  const uint32_t span = sevenPeriodsUs;
  const uint8_t pulseCount = storedPulses;
  portEXIT_CRITICAL(&sensorLock);
  const uint32_t sensorNow = micros();
  const uint32_t pulseAge = sensorNow - pulseTime;
  measuredRPM = 0.0f;
  if (pulseCount == 8 && span > 0 && pulseAge <= speedTimeoutUs) {
    measuredRPM = 7.0f * 60000000.0f / (pulsesPerRevolution * span);
  }

  if (now - startedUs >= startupAllowanceUs &&
      (pulseCount < 8 || pulseAge >= feedbackTimeoutUs)) {
    stopMotor("FAULT - no Hall feedback. Check motor, sensor and wiring.");
    return;
  }

  const float error = targetRPM - measuredRPM;
  const float candidateIntegral = constrain(
      integralVoltage + ki * error * dt, 0.0f, supplyVoltage);
  const float proposedVoltage = kp * error + candidateIntegral;
  if ((proposedVoltage <= supplyVoltage || error < 0.0f) &&
      (proposedVoltage >= 0.0f || error > 0.0f)) {
    integralVoltage = candidateIntegral;
  }
  const float motorVoltage = constrain(
      kp * error + integralVoltage, 0.0f, supplyVoltage);
  writeMotor(lroundf(motorVoltage / supplyVoltage * pwmMaximum));

  const uint32_t nowMs = millis();
  if (nowMs - previousReportMs >= reportPeriodMs) {
    previousReportMs = nowMs;
    Serial.print("Target_RPM:"); Serial.print(targetRPM, 0);
    Serial.print(" RPM:"); Serial.print(measuredRPM, 1);
    Serial.print(" PWM_percent:");
    Serial.println(100.0f * motorPWM / pwmMaximum, 1);
  }
}

void setup() {
  pinMode(motorPin, OUTPUT);
  digitalWrite(motorPin, LOW);
  pinMode(encoderPin, INPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  pwmReady = ledcAttach(motorPin, pwmFrequency, pwmResolution);
#else
  pwmReady = ledcSetup(pwmChannel, pwmFrequency, pwmResolution) > 0;
  if (pwmReady) ledcAttachPin(motorPin, pwmChannel);
#endif
  writeMotor(0);
  attachInterrupt(encoderPin, sensePulse, RISING);
  Serial.begin(115200);
}

void loop() {
  readCommands();
  if (running) updateController(micros());
}
