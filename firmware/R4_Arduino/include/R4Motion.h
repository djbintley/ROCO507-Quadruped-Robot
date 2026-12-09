#pragma once

#include <stdint.h>

namespace r4 {
constexpr int LegCount = 4;
constexpr int JointCount = 12;
constexpr int TickMs = 20;
struct Stick { float forward, left, turn; };  // Positive turn is left, viewed from above.
struct Pose { float deg[JointCount]; };  // FL, FR, RL, RR; yaw, pitch, knee
struct Command { Stick stick; bool enabled, wave; uint8_t toggleGait; bool jumpPressed, jumpHeld; };
struct ImuState { bool ready = false, valid = false; float rollRad = 0, pitchRad = 0, rollRateRad = 0, pitchRateRad = 0, yawRateRad = 0; };
enum class Gait { Crawl, Trot, Level };

Pose stand();
Pose gaitPose(float phase, Stick command, Gait gait);
Pose wave(float seconds);
int waveDurationMs();
constexpr float JumpCrouch = 85, JumpExtension = 12;
Pose jumpPose(float kneeDegrees);
constexpr float LevelLiftMin = -0.016f, LevelLiftMax = 0.040f, LevelDefaultLift = 0.012f;
constexpr float LevelMaxYawRad = 0.2618f;
Pose levelPose(float liftMeters, float yawRad = 0);
enum class Stage { Off, Starting, Standing, Walking, Landing, Settling, Waving, Lowering, JumpPreparing, Jumping, Levelling };

class Motion {
 public:
  bool tick(Command command, uint32_t now, ImuState imu = {});  // false while outputs should remain off
  const Pose& target() const { return target_; }
  Stage stage() const { return stage_; }
  Gait gait() const { return gait_; }
  Gait selected() const { return selected_; }
  float targetHeightMm() const { return -targetLift_ * 1000.0f; }
  float effectiveHeightMm() const { return -effectiveLift_ * 1000.0f; }
 private:
  Stage stage_ = Stage::Off;
  Gait gait_ = Gait::Crawl, selected_ = Gait::Crawl;
  Pose target_{}, start_{};
  Stick velocity_{};
  float phase_ = 0, time_ = 0;
  float levelRoll_ = 0, levelPitch_ = 0, levelYaw_ = 0;
  float cmdRoll_ = 0, cmdPitch_ = 0, cmdYaw_ = 0;
  float yawErr_ = 0;
  float targetLift_ = LevelDefaultLift, effectiveLift_ = LevelDefaultLift;
  int sequenceMs_ = 0;
  uint32_t launchMs_ = 0;
  bool greet_ = false, jumpQueued_ = false, rollActive_ = false, pitchActive_ = false, yawActive_ = false;
  void enter(Stage next);
  void walkStep(Stick command);
};
}  // namespace r4
