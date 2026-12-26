#pragma once
#include "R4Motion.h"

namespace r4 {
class PadInput {
 public:
  void reset();
  void report(uint32_t now, int rawX, int rawY, int rawRX, bool l2, bool cross, bool circle, bool square, bool triangle = false, bool r1 = false);
  Command take(uint32_t now);
  bool fresh(uint32_t now) const;
  Stick stick() const { return stick_; }
  bool l2() const { return l2_; }
  bool cross() const { return cross_; }
  bool circle() const { return circle_; }
  bool square() const { return square_; }
  bool triangle() const { return triangle_; }
  bool r1() const { return r1_; }
 private:
  uint32_t last_ = 0;
  Stick stick_{};
  bool seen_ = false, ready_ = false, enabled_ = false;
  bool l2_ = false, cross_ = false, circle_ = false;
  bool pendingWave_ = false, interrupted_ = false;
  uint8_t pendingToggle_ = 0;
  bool square_ = false, squareReleased_ = false, jumpPressed_ = false;
  bool triangle_ = false, pendingRecover_ = false;
  bool r1_ = false, pendingDance_ = false;
};
}  // namespace r4
