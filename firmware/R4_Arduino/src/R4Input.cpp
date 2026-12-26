#include "../include/R4Input.h"
#include <math.h>

namespace r4 {
bool PadInput::fresh(uint32_t now) const { return seen_ && now-last_ < 250; }

void PadInput::reset() { *this = PadInput{}; interrupted_ = true; }

void PadInput::report(uint32_t now, int rawX, int rawY, int rawRX, bool l2, bool cross, bool circle, bool square, bool triangle, bool r1) {
  bool firstReport = !fresh(now);
  if (firstReport) reset();
  last_ = now; seen_ = true;
  float x = -rawY/512.f, y = -rawX/512.f;
  float length = hypotf(x,y);
  constexpr float dead = .10f;
  float gain = length > dead ? (fminf(length,1)-dead)/((1-dead)*length) : 0;
  float turn = -rawRX/512.f;
  float turnMagnitude = fmaxf(0, fminf(1, fabsf(turn))-dead)/(1-dead);
  stick_ = {x*gain, y*gain, turnMagnitude > 0.f ? copysignf(turnMagnitude,turn) : 0.f};
  bool centred = length <= dead && turnMagnitude == 0;
  if (!l2) {
    if (enabled_) interrupted_ = true;
    enabled_ = false; pendingWave_ = false; pendingRecover_ = false; pendingDance_ = false;
    ready_ = centred;
  } else if (!l2_ && ready_) {
    enabled_ = centred;
    ready_ = false;
  }
  if (enabled_ && cross && !cross_) pendingWave_ = true;
  if (enabled_ && triangle && !triangle_) pendingRecover_ = true;
  if (enabled_ && r1 && !r1_) pendingDance_ = true;
  if (!firstReport && circle && !circle_) ++pendingToggle_;
  if (square_ && !square) squareReleased_ = true;  // Remember releases between control ticks.
  if (!square || !enabled_) jumpPressed_ = false;
  else if (l2_ && !square_ && !firstReport) jumpPressed_ = true;
  l2_ = l2; cross_ = cross; circle_ = circle; square_ = square; triangle_ = triangle; r1_ = r1;
}

Command PadInput::take(uint32_t now) {
  if (!fresh(now)) reset();
  bool drive = enabled_ && !interrupted_;
  bool jumpHeld = drive && square_ && !squareReleased_ && now-last_ < 100;
  Command out{stick_, drive, pendingWave_ && !interrupted_, pendingToggle_, jumpPressed_ && jumpHeld, jumpHeld, pendingRecover_ && !interrupted_, pendingDance_ && !interrupted_};
  squareReleased_ = jumpPressed_ = false;
  pendingToggle_ = 0;
  if (!interrupted_) { pendingWave_ = false; pendingRecover_ = false; pendingDance_ = false; }
  interrupted_ = false;
  return out;
}
}  // namespace r4
