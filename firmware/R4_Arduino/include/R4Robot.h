#pragma once
#include "R4Hardware.h"
#include "R4Imu.h"
#include "R4Input.h"

namespace r4 {
class Robot {
 public:
  void begin();
  void update();
 private:
  Pca pca_;
  Imu imu_;
  PadInput pad_;
  Motion motion_;
  Profile profile_, draft_;
  Joint selected_;
  int joint_ = -1, ticks_ = CentreTicks;
  bool busReady_ = false, drive_ = false, edit_ = false, usable_ = false;
  bool jumpReady_ = false, levelReady_ = false, recoveryReady_ = false, gallopReady_ = false, danceReady_ = false;
  bool midImuPolled_ = false;
  uint32_t lastTick_ = 0;
  char line_[80]{};
  unsigned length_ = 0;
  bool overflow_ = false;
  void serial();
  void command(char* text);
  void halt();
  void busFault();
  bool checkWorkspace();
};
}  // namespace r4
