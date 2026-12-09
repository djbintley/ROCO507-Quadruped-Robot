#pragma once
#include "R4Servo.h"

namespace r4 {
class Pca {
 public:
  bool begin();
  bool off();
  bool one(int channel, int ticks);
  bool send(const uint16_t (&ticks)[16]);
 private:
  bool ready_ = false;
  bool reg(uint8_t address, uint8_t value);
  bool frame(const uint16_t (&ticks)[16]);
};
bool loadProfile(Profile& out);
bool saveProfile(const Profile& profile);
}  // namespace r4
