#pragma once

#include <memory>
#include <new>

namespace capture {
constexpr uint32_t durationUs = 10000000;
constexpr uint32_t anglePeriodUs = 20000;
constexpr uint32_t windowUs = 50000;
constexpr uint32_t gapUs = 10000;
constexpr size_t maxSamples = 9000;
constexpr size_t maxAngles = durationUs / anglePeriodUs + 1;
constexpr uint16_t fastConfig = 0xC3E3;  // A0, +/-4.096 V, single-shot, 860 SPS.

struct Sample {
  uint32_t us;
  int16_t counts;
};
struct Angle {
  uint32_t us;
  float degrees;
  const char* status;
};

float restCounts = NAN;

void record(const char* label) {
  const bool isRest = strcmp(label, "REST") == 0;
  if (isRest) restCounts = NAN;
  std::unique_ptr<Sample[]> samples(new (std::nothrow) Sample[maxSamples]);
  std::unique_ptr<Angle[]> angles(new (std::nothrow) Angle[maxAngles]);
  if (!wireReady || !samples || !angles) {
    Serial.printf("#ERROR %s\n", wireReady ? "NO_MEMORY" : "BUS_INIT_ERR");
    return;
  }

  Serial.printf("#BEGIN %s\n", label);
  const uint32_t start = micros();
  size_t count = 0, angleCount = 0;
  uint32_t nextAngle = 0;
  int64_t total = 0;
  while (micros() - start < durationUs) {
    const uint32_t elapsed = micros() - start;
    if (elapsed >= nextAngle && angleCount < maxAngles) {
      Angle& a = angles[angleCount++];
      a.degrees = NAN;
      a.status = readAngle(a.degrees);
      a.us = micros() - start;
      nextAngle = a.us + anglePeriodUs;
    }
    if (count == maxSamples) {
      Serial.printf("#ERROR BUFFER_FULL\n");
      return;
    }
    int16_t value;
    const char* status = readAdcShot(fastConfig, value);
    if (strcmp(status, "OK") != 0) {
      Serial.printf("#ERROR ADS1115_%s samples=%u\n", status, unsigned(count));
      return;
    }
    samples[count++] = {uint32_t(micros() - start), value};
    total += value;
    if (count % 32 == 0) delay(1);
  }
  if (isRest) restCounts = float(double(total) / count);

  const bool calibrated = flexSign != 0;
  Serial.printf("label,emg_us,a0_V,mav50_mV,angle_us,raw_deg,angle_status%s\n",
                calibrated ? ",joint_deg" : "");
  size_t first = 0, next = 0;
  double sum = 0;
  uint32_t contiguousStart = samples[0].us;
  for (size_t i = 0; i < count; ++i) {
    const Sample& s = samples[i];
    if (i && s.us - samples[i - 1].us > gapUs) {
      first = i;
      sum = 0;
      contiguousStart = s.us;
    }
    float activity = NAN;
    if (isfinite(restCounts)) {
      sum += fabsf(s.counts - restCounts);
      while (s.us - samples[first].us >= windowUs) {
        sum -= fabsf(samples[first++].counts - restCounts);
      }
      if (s.us - contiguousStart >= windowUs) {
        activity = float(sum / (i - first + 1) * 0.125);
      }
    }
    Serial.printf("%s,%lu,%.6f,%.3f,", label, (unsigned long)s.us,
                  s.counts * 0.000125, activity);
    // Emit each independent angle reading once, with its own completion time.
    if (next < angleCount && angles[next].us <= s.us) {
      const Angle& a = angles[next++];
      Serial.printf("%lu,%.2f,%s", (unsigned long)a.us, a.degrees, a.status);
      if (calibrated) Serial.printf(",%.2f", jointDegrees(a.degrees));
      Serial.println();
    } else {
      Serial.printf(calibrated ? ",,,\n" : ",,\n");
    }
  }
  Serial.printf("#END %s samples=%u angles=%u\n", label, unsigned(count), unsigned(angleCount));
}
}  // namespace capture

void checkCaptureCommand() {
  static char command[8];
  static size_t length = 0;
  while (Serial.available()) {
    const char c = char(Serial.read());
    if (c == '\r' || c == '\n') {
      if (length == 0) continue;
      if (length < sizeof(command)) {
        command[length] = '\0';
        if (!strcmp(command, "REST") || !strcmp(command, "WIRE") ||
            !strcmp(command, "HOLD") || !strcmp(command, "FLEX")) {
          capture::record(command);
        } else if (!strcmp(command, "ZERO") || !strcmp(command, "BEND")) {
          calibrateAngle(!strcmp(command, "ZERO"));
        } else {
          Serial.printf("#ERROR UNKNOWN_COMMAND\n");
        }
      } else {
        Serial.printf("#ERROR UNKNOWN_COMMAND\n");
      }
      length = 0;
    } else if (length < sizeof(command)) {
      command[length++] = c;
    }
  }
}
