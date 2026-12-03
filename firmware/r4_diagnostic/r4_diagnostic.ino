#include <Arduino.h>
#include <Wire.h>
#include <driver/twai.h>

// R4 assembly guide, pp. 24-26. Use only on a dedicated single-motor bench.
constexpr uint8_t kAngleAddress = 0x36;
constexpr uint8_t kAdcAddress = 0x48;  // ADDR = GND
constexpr uint16_t kMotorId = 0x01;    // Match the unit on the bench.
constexpr uint16_t kMasterId = 0x00;
constexpr uint16_t kReadServiceId = 0x7FF;
constexpr uint8_t kTimeoutReg = 0x09;
static_assert(kMotorId < kReadServiceId && kMasterId < kReadServiceId,
              "Keep device IDs distinct from the reserved service ID");

// Start one conversion: AIN0-GND, +/-4.096 V, single-shot, 128 SPS, comparator off.
constexpr uint16_t kAdcConfig = 0xC383;
constexpr uint32_t kProbePeriodMs = 1000;
constexpr uint32_t kReplyWindowMs = 200;

bool wireReady;
bool canReady;
bool awaitingReply;
bool probeSent;
uint32_t lastProbeMs;
uint32_t returnedTimeout;
const char* canState = "STARTING";
float straightDeg = NAN;
int flexSign = 0;

bool readBytes(uint8_t address, uint8_t reg, uint8_t* bytes, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(address, count, true) != count) return false;
  for (size_t i = 0; i < count; ++i) bytes[i] = Wire.read();
  return true;
}

const char* readAngle(float& degrees) {
  uint8_t status;
  uint8_t raw[2];
  if (!readBytes(kAngleAddress, 0x0B, &status, 1)) return "I2C_ERR";
  if (status & 0x10) return "MAGNET_WEAK";
  if (status & 0x08) return "MAGNET_STRONG";
  if (!(status & 0x20)) return "NO_MAGNET";
  if (!readBytes(kAngleAddress, 0x0C, raw, 2)) return "I2C_ERR";
  const uint16_t count = ((raw[0] & 0x0F) << 8) | raw[1];
  degrees = count * (360.0f / 4096.0f);
  return "OK";
}

float deltaFromStraight(float raw) {
  float delta = raw - straightDeg;
  if (delta >= 180.0f) delta -= 360.0f;
  if (delta < -180.0f) delta += 360.0f;
  return delta;
}

float jointDegrees(float raw) {
  return flexSign ? flexSign * deltaFromStraight(raw) : NAN;
}

void calibrateAngle(bool zero) {
  flexSign = 0;
  if (zero) straightDeg = NAN;
  if (!zero && !isfinite(straightDeg)) {
    Serial.printf("#ERROR ZERO_REQUIRED\n");
    return;
  }
  float raw = NAN;
  const char* status = wireReady ? readAngle(raw) : "BUS_INIT_ERR";
  if (strcmp(status, "OK") != 0) {
    Serial.printf("#ERROR AS5600_%s\n", status);
    return;
  }
  if (zero) {
    straightDeg = raw;
    Serial.printf("#OK ZERO raw_deg=%.2f\n", raw);
    return;
  }
  const float delta = deltaFromStraight(raw);
  // A modest, intentional bend distinguishes the sign from jitter or a half-turn.
  if (fabsf(delta) < 5.0f || fabsf(delta) > 90.0f) {
    Serial.printf("#ERROR BEND_RANGE\n");
    return;
  }
  flexSign = delta > 0 ? 1 : -1;
  Serial.printf("#OK BEND sign=%d joint_deg=%.2f\n", flexSign, jointDegrees(raw));
}

const char* readAdcShot(uint16_t config, int16_t& sample) {
  Wire.beginTransmission(kAdcAddress);
  Wire.write(0x01);
  Wire.write(uint8_t(config >> 8));
  Wire.write(uint8_t(config));
  if (Wire.endTransmission() != 0) return "I2C_ERR";

  const uint32_t started = millis();
  uint8_t bytes[2];
  do {
    if (config == kAdcConfig) delay(2);
    else delayMicroseconds(200);
    if (!readBytes(kAdcAddress, 0x01, bytes, 2)) return "I2C_ERR";
    const uint16_t actual = (uint16_t(bytes[0]) << 8) | bytes[1];
    if ((actual & 0x7FFF) != (config & 0x7FFF)) return "CONFIG_ERR";
    if (actual & 0x8000) {
      if (!readBytes(kAdcAddress, 0x00, bytes, 2)) return "I2C_ERR";
      sample = int16_t((uint16_t(bytes[0]) << 8) | bytes[1]);
      return "OK";
    }
  } while (millis() - started < 25);
  return "ADC_TIMEOUT";
}

const char* readA0(float& volts) {
  int16_t sample;
  const char* status = readAdcShot(kAdcConfig, sample);
  if (strcmp(status, "OK") == 0) volts = sample * 0.000125f;
  return status;
}

#include "capture.h"

bool startCan() {
  twai_general_config_t setup =
      TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_25, GPIO_NUM_26, TWAI_MODE_NORMAL);
  setup.tx_queue_len = 0;
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&setup, &timing, &filter) != ESP_OK) return false;
  if (twai_start() == ESP_OK) return true;
  twai_driver_uninstall();
  return false;
}

bool isTimeoutReply(const twai_message_t& rx) {
  return !rx.extd && !rx.rtr && rx.identifier == kMasterId &&
         rx.data_length_code == 8 && rx.data[0] == uint8_t(kMotorId) &&
         rx.data[1] == uint8_t(kMotorId >> 8) &&
         rx.data[2] == 0x33 && rx.data[3] == kTimeoutReg;
}

void serviceCan() {
  if (!canReady) return;
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK || info.state != TWAI_STATE_RUNNING) {
    awaitingReply = false;
    canState = "BUS_NOT_RUNNING";
    return;
  }

  const uint32_t now = millis();
  if (awaitingReply && now - lastProbeMs >= kReplyWindowMs) {
    awaitingReply = false;
    canState = "NO_REPLY";
  }

  twai_message_t rx;
  for (int i = 0; i < 16 && twai_receive(&rx, 0) == ESP_OK; ++i) {
    if (!awaitingReply || !isTimeoutReply(rx)) continue;
    returnedTimeout = uint32_t(rx.data[4]) | (uint32_t(rx.data[5]) << 8) |
                      (uint32_t(rx.data[6]) << 16) | (uint32_t(rx.data[7]) << 24);
    awaitingReply = false;
    canState = "READ_OK";
  }

  if (probeSent && now - lastProbeMs < kProbePeriodMs) return;
  probeSent = true;
  lastProbeMs = now;
  // The only TX frame in this sketch: read one register, once, without CAN retries.
  twai_message_t request = {};
  request.identifier = kReadServiceId;
  request.ss = 1;
  request.data_length_code = 4;
  request.data[0] = uint8_t(kMotorId);
  request.data[1] = uint8_t(kMotorId >> 8);
  request.data[2] = 0x33;
  request.data[3] = kTimeoutReg;
  awaitingReply = twai_transmit(&request, 0) == ESP_OK;
  canState = awaitingReply ? "WAIT" : "TX_ERR";
}

void printReport() {
  float angle = NAN;
  float volts = NAN;
  const char* angleStatus = wireReady ? readAngle(angle) : "BUS_INIT_ERR";
  const char* adcStatus = wireReady ? readA0(volts) : "BUS_INIT_ERR";
  serviceCan();
  Serial.printf("ms=%lu AS5600=%s raw_deg=%.2f ADS1115=%s a0_V=%.4f CAN=%s",
                (unsigned long)millis(), angleStatus, angle, adcStatus, volts, canState);
  if (strcmp(canState, "READ_OK") == 0) {
    Serial.printf(" TIMEOUT_raw=%lu", (unsigned long)returnedTimeout);
  }
  Serial.printf(" joint_deg=%.2f", jointDegrees(angle));
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  wireReady = Wire.begin(21, 22, 100000);
  Wire.setTimeOut(15);
  canReady = startCan();
  if (!canReady) canState = "INIT_ERR";
  Serial.printf("R4 diagnostic | 0x36 AS5600 | 0x48 ADS A0 | CAN 1 Mbit/s motor=0x%03X master=0x%03X | register read only\n",
                unsigned(kMotorId), unsigned(kMasterId));
}

void loop() {
  static uint32_t lastReportMs;
  serviceCan();
  checkCaptureCommand();
  if (millis() - lastReportMs >= 250) {
    lastReportMs = millis();
    printReport();
  }
  delay(1);
}
