#pragma once

#include <stdint.h>

namespace r4 {
constexpr int LegCount = 4;
constexpr int JointCount = 12;
constexpr int TickMs = 20;
struct Stick { float forward, left, turn; };  // Positive turn is left, viewed from above.
struct Pose { float deg[JointCount]; };  // FL, FR, RL, RR; yaw, pitch, knee
struct Command { Stick stick; bool enabled, wave, toggleGait, jumpPressed, jumpHeld; };
enum class Gait { Crawl, Trot };

Pose stand();
Pose gaitPose(float phase, Stick command, Gait gait);
Pose wave(float seconds);
int waveDurationMs();
constexpr float JumpCrouch = 85, JumpExtension = 12;
Pose jumpPose(float kneeDegrees);
enum class Stage { Off, Starting, Standing, Walking, Landing, Settling, Waving, Lowering, JumpPreparing, Jumping };

class Motion {
 public:
  bool tick(Command command, uint32_t now);  // false while outputs should remain off
  const Pose& target() const { return target_; }
  Stage stage() const { return stage_; }
  Gait gait() const { return gait_; }
  Gait selected() const { return selected_; }
 private:
  Stage stage_ = Stage::Off;
  Gait gait_ = Gait::Crawl, selected_ = Gait::Crawl;
  Pose target_{}, start_{};
  Stick velocity_{};
  float phase_ = 0, time_ = 0;
  int sequenceMs_ = 0;
  uint32_t launchMs_ = 0;
  bool greet_ = false, jumpQueued_ = false;
  void enter(Stage next);
  void walkStep(Stick command);
};
}  // namespace r4
