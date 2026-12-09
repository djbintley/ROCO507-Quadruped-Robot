#include "../include/R4Hardware.h"
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>

namespace r4 {
namespace {
constexpr uint8_t Address = 0x40;
constexpr uint32_t OscillatorHz = 27750400;
constexpr uint8_t Prescale = (OscillatorHz + 4096*25)/(4096*50)-1;
static_assert(Prescale == 135, "Match assembly sketch timing");
}

bool Pca::reg(uint8_t address, uint8_t value) {
  Wire.beginTransmission(Address);
  Wire.write(address); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool Pca::frame(const uint16_t (&ticks)[16]) {
  uint8_t bytes[65] = {0x06};  // LED0_ON_L, then all channels in one STOP-latched write
  for (int i = 0; i < 16; ++i) {
    bytes[3+4*i] = ticks[i] & 255;
    bytes[4+4*i] = ticks[i] >> 8;
  }
  Wire.beginTransmission(Address);
  size_t written = Wire.write(bytes,sizeof bytes);
  uint8_t error = Wire.endTransmission();
  return written == sizeof bytes && error == 0;
}
bool Pca::begin() {
  if (!Wire.begin(21,22)) return false;
  Wire.setTimeOut(20);
  Wire.beginTransmission(Address);
  Wire.write(0);
  if (Wire.endTransmission(false) || Wire.requestFrom(int(Address),1) != 1) return false;
  uint8_t oldMode = Wire.read();
  if (oldMode & 0x40) return false;  // board must use its measured internal clock
  uint16_t initial[16];
  for (auto& t : initial) t = OffTicks;
  if (!reg(0x00,0x30) || !frame(initial) || !reg(0xfe,Prescale) ||
      !reg(0x01,0x04) || !reg(0x00,0x20)) return false;
  delay(5);  // oscillator wake-up, only at startup
  ready_ = reg(0x00,0xa0);
  return ready_;
}
bool Pca::send(const uint16_t (&ticks)[16]) {
  if (!ready_) return false;
  if (frame(ticks)) return true;
  ready_ = false;  // The PCA can retain its last frame if communication fails.
  return false;
}
bool Pca::off() {
  uint16_t ticks[16];
  for (auto& t : ticks) t = OffTicks;
  return send(ticks);
}
bool Pca::one(int channel, int value) {
  if (channel < 0 || channel >= 16 || value < MinBenchTicks || value > MaxBenchTicks) return false;
  uint16_t ticks[16];
  for (auto& t : ticks) t = OffTicks;
  ticks[channel] = value;
  return send(ticks);
}

bool loadProfile(Profile& out) {
  Preferences prefs;
  SavedProfile saved{};
  if (!prefs.begin("r4-motion",true)) return false;
  bool ok = prefs.getBytesLength("joints") == sizeof saved &&
            prefs.getBytes("joints",&saved,sizeof saved) == sizeof saved && decode(saved,out);
  prefs.end();
  return ok;
}
bool saveProfile(const Profile& profile) {
  if (!validProfile(profile)) return false;
  Preferences prefs;
  if (!prefs.begin("r4-motion",false)) return false;
  SavedProfile saved = encode(profile);
  bool ok = prefs.putBytes("joints",&saved,sizeof saved) == sizeof saved;
  prefs.end();
  Profile verified;
  return ok && loadProfile(verified) && encode(verified).checksum == saved.checksum;
}
}  // namespace r4
