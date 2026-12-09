#include "../include/R4Motion.h"
#include "../include/R4Kinematics.h"
#include <math.h>

namespace r4 {
namespace {
constexpr float Dt = TickMs / 1000.0f;
constexpr float Pi = 3.14159265359f;
struct Cycle { float period, duty; int groups; float offsets[LegCount]; };
constexpr Cycle Crawl = {1.35f, .792f, 4, {0, .5f, .75f, .25f}};
constexpr Cycle Trot = {.90f, .67f, 2, {0, .5f, .5f, 0}};
const Cycle& cycle(Gait gait) { return gait == Gait::Crawl ? Crawl : Trot; }
enum class Paw { Stand, Crouch, Brace, Lift, Up, SweepLeft, SweepRight };
struct Waypoint { int endMs; Paw pose; };
constexpr int SweepStartMs = 2800, SweepEndMs = 5400, CentrePawMs = 400;
constexpr Waypoint Greeting[] = {
  {500, Paw::Crouch}, {1250, Paw::Brace}, {1500, Paw::Brace}, {1950, Paw::Lift},
  {SweepStartMs, Paw::Up}, {3200, Paw::SweepLeft}, {3800, Paw::SweepRight},
  {4400, Paw::SweepLeft}, {5000, Paw::SweepRight}, {SweepEndMs, Paw::Up},
  {6250, Paw::Lift}, {6750, Paw::Brace}, {7000, Paw::Brace}, {7750, Paw::Crouch},
  {8250, Paw::Stand}
};

float smooth(float t) {
  t = fmaxf(0, fminf(1, t));
  return t*t*(3-2*t);
}

Pose blend(const Pose& a, const Pose& b, float t) {
  Pose out;
  float weight = smooth(t);
  for (int i = 0; i < JointCount; ++i) out.deg[i] = a.deg[i] + weight*(b.deg[i]-a.deg[i]);
  return out;
}

Pose crouched(float footShift) {
  Pose p;
  for (int leg = 0; leg < LegCount; ++leg)
    legTarget(p, leg, footShift, footShift, .028f);
  return p;
}

Pose wavePose(Paw paw) {
  static const Pose low = crouched(0), brace = crouched(.044f);
  if (paw == Paw::Stand) return stand();
  if (paw == Paw::Crouch) return low;
  if (paw == Paw::Brace) return brace;
  Pose p = brace;
  // The three planted legs keep the brace while the front-left paw turns shin up.
  p.deg[0] = paw == Paw::SweepLeft ? -15 : (paw == Paw::SweepRight ? 15 : 0);
  p.deg[1] = paw == Paw::Lift ? -70 : -67;
  p.deg[2] = paw == Paw::Lift ? 60 : -63;
  return p;
}
}  // namespace

Pose stand() {
  Pose p{};
  for (int i = 0; i < JointCount; i += 3) { p.deg[i+1] = -27; p.deg[i+2] = 45; }
  return p;
}

Pose jumpPose(float kneeDegrees) {
  // Keep the standing foot radius while both equal-length links fold.
  constexpr float Rad = Pi/180;
  const float radial = sinf(-27*Rad) + sinf(18*Rad);
  float pitch = asinf(radial/(2*cosf(kneeDegrees*Rad/2)))/Rad - kneeDegrees/2;
  Pose p{};
  for (int i = 0; i < JointCount; i += 3) {
    p.deg[i+1] = pitch;
    p.deg[i+2] = kneeDegrees;
  }
  return p;
}

static float jumpKnee(uint32_t ms) {
  if (ms < 140) return JumpExtension;
  if (ms < 200) return 55;
  // Timed catch: flex from 55 to 73 degrees, hold, then rise to stand.
  float catchMs = float(ms-200);
  return 55 + 18*fminf(1,(catchMs+TickMs)/80) - 28*smooth((catchMs-350)/550);
}

Pose gaitPose(float phase, Stick command, Gait gait) {
  const Cycle& pattern = cycle(gait);
  float duty = pattern.duty;
  float stride[LegCount], lift[LegCount];
  float demand = hypotf(command.forward,command.left) + fabsf(command.turn);
  float mag = fminf(1,demand);
  // Walking and turning share each foot's existing 60.5 mm stride.
  float stepLength = .0605f/fmaxf(1,demand);
  float shiftX = 0, shiftY = 0;
  for (int i = 0; i < LegCount; ++i) {
    float f = phase + pattern.offsets[i]; f -= floorf(f);
    float swing = fmaxf(0,(f-duty)/(1-duty));
    stride[i] = f < duty ? .5f - f/duty : -.5f + smooth(swing);
    if (gait == Gait::Trot) {
      float sine = sinf(Pi*swing);
      lift[i] = .018f*mag*sine*sine;
      continue;
    }
    // Transfer load before toe-off. Shorten the swing leg as its load falls.
    constexpr float TransferCentre = Crawl.duty + (1-Crawl.duty)/2 - .014f;
    float distance = f-TransferCentre; distance -= floorf(distance+.5f);
    float z = distance/.124f, transfer = mag*expf(-.5f*z*z);
    float heightPhase = f-duty+.007f; heightPhase -= floorf(heightPhase);
    float sine = sinf(Pi*fminf(1, heightPhase/(1-duty+.006f)));
    lift[i] = .022f*mag*sine*sine + .0033f*transfer;
    shiftX += MountX[i]*.018f*transfer; shiftY += MountY[i]*.018f*transfer;
  }
  Pose p;
  for (int i = 0; i < LegCount; ++i) {
    // Each foot steps tangent to its radius from the body centre to produce yaw.
    float dx = command.forward - command.turn*MountY[i];
    float dy = command.left + command.turn*MountX[i];
    legTarget(p,i,shiftX+stepLength*dx*stride[i],shiftY+stepLength*dy*stride[i],lift[i]);
  }
  return p;
}

int waveDurationMs() { return Greeting[sizeof(Greeting)/sizeof(Greeting[0])-1].endMs; }

Pose wave(float seconds) {
  const float elapsedMs = 1000*seconds;
  Paw previous = Paw::Stand;
  int startMs = 0;
  for (const auto& point : Greeting) {
    if (elapsedMs <= point.endMs)
      return blend(wavePose(previous), wavePose(point.pose), float(elapsedMs-startMs)/(point.endMs-startMs));
    previous = point.pose;
    startMs = point.endMs;
  }
  return stand();
}

void Motion::enter(Stage next) { stage_ = next; time_ = 0; start_ = target_; }

void Motion::walkStep(Stick command) {
  velocity_.forward += .14f*(command.forward-velocity_.forward);
  velocity_.left += .14f*(command.left-velocity_.left);
  velocity_.turn += .14f*(command.turn-velocity_.turn);
  phase_ += Dt/cycle(gait_).period; phase_ -= floorf(phase_);
  target_ = gaitPose(phase_,velocity_,gait_);
}

bool Motion::tick(Command command, uint32_t now) {
  if (command.toggleGait) selected_ = selected_ == Gait::Crawl ? Gait::Trot : Gait::Crawl;
  if (stage_ == Stage::Off || stage_ == Stage::Standing) gait_ = selected_;
  bool inJump = stage_ == Stage::JumpPreparing || stage_ == Stage::Jumping;
  if (!command.enabled || !command.jumpHeld) jumpQueued_ = false;
  else if (command.jumpPressed && !inJump) jumpQueued_ = true;
  if (!command.enabled || jumpQueued_) greet_ = false;
  bool moving = command.enabled && (command.stick.forward != 0 || command.stick.left != 0 || command.stick.turn != 0);
  if (command.enabled && command.wave && !inJump && !jumpQueued_ && stage_ != Stage::Waving && stage_ != Stage::Lowering)
    greet_ = true;
  time_ += Dt;
  switch (stage_) {
    case Stage::Off:
      if (!command.enabled) return false;
      enter(Stage::Starting);  // Supported robot begins at the pictured CAD zero.
      break;
    case Stage::Starting:
      target_ = blend(start_,stand(),time_/1.2f);
      if (time_ >= 1.2f) enter(Stage::Standing);
      break;
    case Stage::Standing:
      if (jumpQueued_) { jumpQueued_ = false; sequenceMs_ = 0; enter(Stage::JumpPreparing); }
      else if (greet_) { greet_ = false; sequenceMs_ = 0; enter(Stage::Waving); }
      else if (moving) { velocity_ = {}; phase_ = 0; enter(Stage::Walking); }
      break;
    case Stage::Walking:
      if (moving && !greet_ && !jumpQueued_ && gait_ == selected_) { walkStep(command.stick); break; }
      enter(Stage::Landing);
      // Continue only to the next four-foot support window.
      // fall through
    case Stage::Landing: {
      const Cycle& pattern = cycle(gait_);
      float groupPhase = phase_*pattern.groups;
      groupPhase -= floorf(groupPhase);
      if (groupPhase <= 1-pattern.groups*(1-pattern.duty)) { enter(Stage::Settling); break; }
      walkStep(velocity_);
      break;
    }
    case Stage::Settling:
      target_ = blend(start_,stand(),time_/.50f);
      if (time_ >= .50f) enter(Stage::Standing);
      break;
    case Stage::Waving:
      if (!command.enabled) {
        enter(Stage::Lowering);
        break;
      }
      sequenceMs_ += TickMs;
      target_ = wave(sequenceMs_*.001f);
      if (sequenceMs_ >= waveDurationMs()) enter(Stage::Standing);
      break;
    case Stage::JumpPreparing:
      if (!command.enabled || !command.jumpHeld) {
        enter(Stage::Settling);
        break;
      }
      sequenceMs_ += TickMs;
      if (sequenceMs_ < 1000) {
        target_ = jumpPose(45 + (JumpCrouch-45)*smooth(sequenceMs_/700.f));
        break;
      }
      launchMs_ = now;
      enter(Stage::Jumping);
      // Commit with the first push-off frame. Button releases cannot interrupt the catch.
      // fall through
    case Stage::Jumping: {
      uint32_t elapsed = now-launchMs_;
      if (elapsed >= 1100) { target_ = stand(); enter(Stage::Standing); }
      else target_ = jumpPose(jumpKnee(elapsed));
      break;
    }
    case Stage::Lowering:
      // Reverse the approach, centre a sweeping paw, or finish a descent already in progress.
      if (sequenceMs_ <= SweepStartMs) {
        sequenceMs_ -= TickMs;
      } else if (sequenceMs_ < SweepEndMs) {
        target_ = blend(start_,wavePose(Paw::Up),time_*1000/CentrePawMs);
        if (time_*1000 >= CentrePawMs) sequenceMs_ = SweepEndMs;
        break;
      } else {
        sequenceMs_ += TickMs;
      }
      target_ = wave(sequenceMs_*.001f);
      if (sequenceMs_ <= 0 || sequenceMs_ >= waveDurationMs()) enter(Stage::Standing);
      break;
  }
  return true;
}
}  // namespace r4
