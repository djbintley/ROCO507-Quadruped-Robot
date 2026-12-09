#pragma once

#include "R4Motion.h"

namespace r4 {
constexpr int ImuTickMs = 10;

class Imu {
 public:
  bool begin();
  bool calibrateBias();
  bool poll(uint32_t now, bool force = false);
  const ImuState& state() const { return state_; }
  bool ready() const { return ready_; }

 private:
  uint8_t addr_ = 0;
  bool ready_ = false;
  bool hasValid_ = false;
  bool hasEstimate_ = false;
  float gyroBias_[3]{};
  float restingNorm_ = 1.0f;
  float roll_ = 0, pitch_ = 0;
  uint32_t lastPollMs_ = 0, lastFilterMs_ = 0, lastValidMs_ = 0;
  ImuState state_{};
};
}  // namespace r4
