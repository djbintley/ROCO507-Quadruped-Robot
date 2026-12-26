#include "../include/R4Imu.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

namespace r4 {
namespace {
constexpr uint8_t MpuCandidates[] = {0x68, 0x69};
constexpr uint8_t RegSmplrtDiv = 0x19;
constexpr uint8_t RegConfig = 0x1A;
constexpr uint8_t RegGyroConfig = 0x1B;
constexpr uint8_t RegAccelConfig = 0x1C;
constexpr uint8_t RegAccelXoutH = 0x3B;
constexpr uint8_t RegPwrMgmt1 = 0x6B;
constexpr uint8_t RegPwrMgmt2 = 0x6C;
constexpr uint8_t RegWhoAmI = 0x75;

constexpr float AccelLsbPerG = 16384.0f;
constexpr float GyroLsbPerDps = 131.0f;
constexpr float DegToRad = 3.14159265359f / 180.0f;
constexpr float Pi = 3.14159265359f;
constexpr float TauSeconds = 0.50f;
constexpr uint32_t StaleMs = 100;

float wrapPi(float rad) {
  rad = fmodf(rad + Pi, 2.0f * Pi);
  if (rad < 0.0f) rad += 2.0f * Pi;
  return rad - Pi;
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, static_cast<uint8_t>(1)) != 1) return false;
  if (!Wire.available()) return false;
  val = Wire.read();
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readSample(uint8_t addr, float (&accelG)[3], float (&gyroDps)[3]) {
  uint8_t buf[14];
  Wire.beginTransmission(addr);
  Wire.write(RegAccelXoutH);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(addr, static_cast<uint8_t>(14)) != 14) {
    return false;
  }
  for (int i = 0; i < 14; ++i) {
    if (!Wire.available()) return false;
    buf[i] = Wire.read();
  }
  auto readS16 = [&](int idx) -> int16_t {
    return static_cast<int16_t>((static_cast<uint16_t>(buf[idx]) << 8) | buf[idx + 1]);
  };
  accelG[0] = readS16(0) / AccelLsbPerG;
  accelG[1] = readS16(2) / AccelLsbPerG;
  accelG[2] = readS16(4) / AccelLsbPerG;
  gyroDps[0] = readS16(8) / GyroLsbPerDps;
  gyroDps[1] = readS16(10) / GyroLsbPerDps;
  gyroDps[2] = readS16(12) / GyroLsbPerDps;
  return true;
}
}  // namespace

bool Imu::begin() {
  addr_ = 0;
  ready_ = false;
  hasValid_ = false;
  hasEstimate_ = false;
  state_ = ImuState{};

  for (uint8_t candidate : MpuCandidates) {
    uint8_t who = 0;
    if (readReg(candidate, RegWhoAmI, who) && who == 0x68) {
      addr_ = candidate;
      break;
    }
  }
  if (addr_ == 0) return false;

  // ~21 Hz DLPF, 100 Hz sample rate, +/-250 dps, +/-2 g.
  const bool ok = writeReg(addr_, RegPwrMgmt1, 0x01) &&
                  writeReg(addr_, RegPwrMgmt2, 0x00) &&
                  writeReg(addr_, RegConfig, 0x04) &&
                  writeReg(addr_, RegSmplrtDiv, 0x09) &&
                  writeReg(addr_, RegGyroConfig, 0x00) &&
                  writeReg(addr_, RegAccelConfig, 0x00);
  if (!ok) {
    addr_ = 0;
    return false;
  }
  delay(50);

  uint8_t pwr1 = 0, pwr2 = 0;
  readReg(addr_, RegPwrMgmt1, pwr1);
  readReg(addr_, RegPwrMgmt2, pwr2);
  if ((pwr1 & 0x40) != 0 || pwr2 != 0x00) {
    writeReg(addr_, RegPwrMgmt1, 0x00);
    writeReg(addr_, RegPwrMgmt2, 0x00);
    delay(50);
    readReg(addr_, RegPwrMgmt1, pwr1);
    readReg(addr_, RegPwrMgmt2, pwr2);
    if ((pwr1 & 0x40) != 0) {
      addr_ = 0;
      return false;
    }
  }

  ready_ = true;
  state_.ready = true;
  calibrateBias();
  const uint32_t now = millis();
  lastPollMs_ = now - static_cast<uint32_t>(ImuTickMs);
  lastFilterMs_ = now;
  poll(now);
  return true;
}

bool Imu::calibrateBias() {
  if (!ready_ || addr_ == 0) return false;
  float sumG[3]{};
  float sumNorm = 0.0f;
  float minG[3]{1e6f, 1e6f, 1e6f};
  float maxG[3]{-1e6f, -1e6f, -1e6f};
  int valid = 0;

  for (int i = 0; i < 50; ++i) {
    float a[3], g[3];
    if (readSample(addr_, a, g)) {
      sumNorm += sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      for (int k = 0; k < 3; ++k) {
        sumG[k] += g[k];
        if (g[k] < minG[k]) minG[k] = g[k];
        if (g[k] > maxG[k]) maxG[k] = g[k];
      }
      ++valid;
    }
    delay(ImuTickMs);
  }
  if (valid < 25) return false;
  for (int k = 0; k < 3; ++k) {
    if (maxG[k] - minG[k] >= 5.0f) return false;
  }
  for (int k = 0; k < 3; ++k) gyroBias_[k] = sumG[k] / valid;
  const float meanNorm = sumNorm / valid;
  if (meanNorm >= 0.80f && meanNorm <= 1.25f) restingNorm_ = meanNorm;
  hasEstimate_ = false;
  lastFilterMs_ = millis();
  return true;
}

bool Imu::poll(uint32_t now, bool force) {
  if (!ready_ || addr_ == 0) return false;
  if (!force && now - lastPollMs_ < static_cast<uint32_t>(ImuTickMs)) return state_.valid;
  lastPollMs_ = now;

  float a[3], g[3];
  if (!readSample(addr_, a, g)) {
    if (hasValid_ && now - lastValidMs_ > StaleMs) {
      state_.valid = false;
      hasEstimate_ = false;
    }
    return false;
  }

  // Verified identity mounting frame: +X forward, +Y left, +Z up.
  const float rollRate = (g[0] - gyroBias_[0]) * DegToRad;
  const float pitchRate = (g[1] - gyroBias_[1]) * DegToRad;
  const float yawRate = (g[2] - gyroBias_[2]) * DegToRad;
  const float accelNorm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const float accelRoll = atan2f(a[1], a[2]);
  const float accelPitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
  const float normErr = fabsf(accelNorm - restingNorm_);
  const float trust = normErr <= 0.04f ? 1.0f : (normErr >= 0.12f ? 0.0f : (0.12f - normErr) / 0.08f);

  const uint32_t elapsedMs = now - lastFilterMs_;
  if (!hasEstimate_ || elapsedMs == 0 || elapsedMs > StaleMs) {
    if (accelNorm > 0.2f) {
      roll_ = accelRoll;
      pitch_ = accelPitch;
    }
    hasEstimate_ = true;
  } else {
    const float dt = elapsedMs / 1000.0f;
    const float alpha = TauSeconds / (TauSeconds + dt);
    const float accelWeight = (1.0f - alpha) * trust;
    // 3D Euler kinematic projection from body angular rates into roll/pitch rates.
    const float maxTanPitch = 80.0f * DegToRad;
    const float clampedPitch = fmaxf(-maxTanPitch, fminf(maxTanPitch, pitch_));
    const float sinR = sinf(roll_), cosR = cosf(roll_);
    const float rollDot = rollRate + (pitchRate * sinR + yawRate * cosR) * tanf(clampedPitch);
    const float pitchDot = pitchRate * cosR - yawRate * sinR;
    const float rollPred = wrapPi(roll_ + rollDot * dt);
    roll_ = wrapPi(rollPred + accelWeight * wrapPi(accelRoll - rollPred));
    const float pitchPred = pitch_ + pitchDot * dt;
    const float maxPitch = Pi * 0.495f;
    pitch_ = fmaxf(-maxPitch, fminf(maxPitch, pitchPred + accelWeight * (accelPitch - pitchPred)));
  }
  lastFilterMs_ = now;
  lastValidMs_ = now;
  hasValid_ = true;
  state_.ready = ready_;
  state_.valid = true;
  state_.rollRad = roll_;
  state_.pitchRad = pitch_;
  state_.rollRateRad = rollRate;
  state_.pitchRateRad = pitchRate;
  state_.yawRateRad = yawRate;
  return true;
}
}  // namespace r4
