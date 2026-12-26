#include "../include/R4Motion.h"
#include "../include/R4Kinematics.h"
#include <math.h>

namespace r4 {
namespace {
constexpr float Dt = TickMs / 1000.0f;
constexpr float Pi = 3.14159265359f;
constexpr float FootSpan = 0.18611f;

struct Cycle {
  float period, duty;
  int groups;
  float offsets[LegCount];
  float stepLength, liftHeight, baseLift;
  float swingMargin, liftPow;
};

// Tuned against realistic lidded R4 MuJoCo sim (2.35 kg, TPU socks, 100 kHz I2C, 49.82 Hz PCA,
// 12 ms servo delay, 1.0 deg backlash, 8 A PSU droop, noisy 100 Hz MPU6050).
constexpr Cycle Crawl = {
  2.20f, 0.792f, 4, {0.50f, 0.00f, 0.75f, 0.25f},
  0.110f, 0.040f, -0.006f, 0.0f, 2.0f
};
constexpr Cycle Trot = {
  1.25f, 0.78f, 2, {0.00f, 0.50f, 0.50f, 0.00f},
  0.096f, 0.036f, 0.0f, 0.08f, 2.0f
};
// Transverse gallop with front-first forward order (mirrored to rear-first when reversing).
constexpr Cycle Gallop = {
  0.78f, 0.70f, 4, {0.00f, 0.16f, 0.42f, 0.58f},
  0.094f, 0.030f, -0.004f, 0.06f, 1.3f
};

// Optimal McGhee-Frank trailing-to-leading crawl orders per cardinal direction (0=+X, 1=+Y, 2=-X, 3=-Y).
constexpr float CrawlOrders[4][LegCount] = {
  {0.50f, 0.00f, 0.75f, 0.25f},
  {0.00f, 0.25f, 0.50f, 0.75f},
  {0.25f, 0.75f, 0.00f, 0.50f},
  {0.25f, 0.00f, 0.75f, 0.50f},
};
constexpr float GallopTurnOffsets[LegCount] = {0.00f, 0.50f, 0.50f, 0.00f};
constexpr float GallopReverseOffsets[LegCount] = {0.42f, 0.58f, 0.00f, 0.16f};

const Cycle& cycle(Gait gait) {
  if (gait == Gait::Trot) return Trot;
  if (gait == Gait::Gallop) return Gallop;
  return Crawl;
}

const float* activeOffsets(Gait gait, int dir) {
  if (gait == Gait::Crawl) {
    int d = (dir >= 0 && dir < 4) ? dir : 0;
    return CrawlOrders[d];
  }
  if (gait == Gait::Gallop) {
    if (dir == 1) return GallopTurnOffsets;
    if (dir == 2) return GallopReverseOffsets;
  }
  return cycle(gait).offsets;
}

int pickCrawlDir(Stick stick) {
  if (hypotf(stick.forward, stick.left) < 0.05f) return 0;
  float ang = atan2f(stick.left, stick.forward);
  if (fabsf(ang) <= Pi * 0.25f) return 0;
  if (ang > Pi * 0.25f && ang <= Pi * 0.75f) return 1;
  if (fabsf(ang) > Pi * 0.75f) return 2;
  return 3;
}

float smooth(float t) {
  t = fmaxf(0.0f, fminf(1.0f, t));
  return t * t * (3.0f - 2.0f * t);
}

// Zero horizontal velocity and acceleration at lift-off and touchdown to cut scuffing/slip.
float cycloid(float u) {
  u = fmaxf(0.0f, fminf(1.0f, u));
  return u - sinf(2.0f * Pi * u) / (2.0f * Pi);
}

Pose blend(const Pose& a, const Pose& b, float t) {
  Pose out;
  float weight = smooth(t);
  for (int i = 0; i < JointCount; ++i) out.deg[i] = a.deg[i] + weight * (b.deg[i] - a.deg[i]);
  return out;
}

bool allFeetStance(float phase, Gait gait, int dir) {
  const Cycle& p = cycle(gait);
  const float* off = activeOffsets(gait, dir);
  for (int i = 0; i < LegCount; ++i) {
    float f = phase + off[i];
    f -= floorf(f);
    if (f >= p.duty) return false;
  }
  return true;
}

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

Pose crouched(float footShiftX, float footShiftY, float lift = 0.028f) {
  Pose p;
  for (int leg = 0; leg < LegCount; ++leg)
    legTarget(p, leg, footShiftX, footShiftY, lift);
  return p;
}

Pose wavePose(Paw paw) {
  static const Pose low = crouched(0.0f, 0.0f, 0.028f), brace = crouched(0.044f, 0.044f, 0.028f);
  if (paw == Paw::Stand) return stand();
  if (paw == Paw::Crouch) return low;
  if (paw == Paw::Brace) return brace;
  Pose p = brace;
  // The three planted legs keep the brace while the front-left paw turns shin up.
  p.deg[0] = paw == Paw::SweepLeft ? -15.0f : (paw == Paw::SweepRight ? 15.0f : 0.0f);
  p.deg[1] = paw == Paw::Lift ? -70.0f : -67.0f;
  p.deg[2] = paw == Paw::Lift ? 60.0f : -63.0f;
  return p;
}

// Dance choreography: playful ~9.5 s routine (bounce, sway/twist, FL/FR paw taps, play-bow & wag).
enum class DanceStep {
  Stand, BounceDown, BounceUp,
  SwayLeft, SwayRight,
  Crouch,
  BraceFL, PreLiftFL, UpFL, TapFL_A, TapFL_B,
  BraceFR, PreLiftFR, UpFR, TapFR_A, TapFR_B,
  Bow, BowWagL, BowWagR
};
struct DanceWaypoint { int endMs; DanceStep pose; };
constexpr int DanceFlUpStartMs = 4750, DanceFlUpEndMs = 7790;
constexpr int DanceFrUpStartMs = 8840, DanceFrUpEndMs = 11880;
constexpr int DanceLowerMs = 650, DanceStandMs = 600;
constexpr DanceWaypoint Routine[] = {
  {400, DanceStep::BounceDown},
  {750, DanceStep::BounceUp},
  {1100, DanceStep::BounceDown},
  {1450, DanceStep::Stand},
  {1950, DanceStep::SwayLeft},
  {2500, DanceStep::SwayRight},
  {3050, DanceStep::SwayLeft},
  {3550, DanceStep::SwayRight},
  {3900, DanceStep::Crouch},
  {4500, DanceStep::BraceFL},
  {DanceFlUpStartMs, DanceStep::BraceFL},
  {5350, DanceStep::PreLiftFL},
  {6150, DanceStep::UpFL},
  {6590, DanceStep::TapFL_A},
  {7030, DanceStep::TapFL_B},
  {7290, DanceStep::UpFL},
  {DanceFlUpEndMs, DanceStep::PreLiftFL},
  {8090, DanceStep::BraceFL},
  {8340, DanceStep::Crouch},
  {8590, DanceStep::BraceFR},
  {DanceFrUpStartMs, DanceStep::BraceFR},
  {9440, DanceStep::PreLiftFR},
  {10240, DanceStep::UpFR},
  {10680, DanceStep::TapFR_A},
  {11120, DanceStep::TapFR_B},
  {11380, DanceStep::UpFR},
  {DanceFrUpEndMs, DanceStep::PreLiftFR},
  {12180, DanceStep::BraceFR},
  {12480, DanceStep::Crouch},
  {12880, DanceStep::Bow},
  {13130, DanceStep::BowWagL},
  {13380, DanceStep::BowWagR},
  {13630, DanceStep::Bow},
  {14080, DanceStep::Stand}
};

Pose bodyGroovePose(float shiftY, float rollLift, float yawDeg) {
  Pose p;
  float yawRad = yawDeg * (Pi / 180.0f);
  float cy = cosf(yawRad), sy = sinf(yawRad);
  for (int leg = 0; leg < LegCount; ++leg) {
    float x0 = MountX[leg] * FootSpan, y0 = MountY[leg] * FootSpan;
    float x = x0 * cy - y0 * sy, y = x0 * sy + y0 * cy;
    float zLift = 0.014f + (MountY[leg] > 0.0f ? rollLift : -rollLift);
    legTarget(p, leg, x - x0, (y - y0) + shiftY, zLift);
  }
  return p;
}

Pose bowPose(float rearShiftY) {
  Pose p;
  for (int leg = 0; leg < LegCount; ++leg) {
    bool front = leg < 2;
    legTarget(p, leg, 0.0f, front ? 0.0f : rearShiftY, front ? 0.036f : -0.008f);
  }
  return p;
}

Pose dancePoseStep(DanceStep step) {
  static const Pose st = stand();
  static const Pose bounceDown = crouched(0.0f, 0.0f, 0.032f);
  static const Pose bounceUp = crouched(0.0f, 0.0f, -0.008f);
  static const Pose swayL = bodyGroovePose(-0.026f, 0.012f, 10.0f);
  static const Pose swayR = bodyGroovePose(0.026f, -0.012f, -10.0f);
  static const Pose low = crouched(0.0f, 0.0f, 0.028f);
  static const Pose braceFL = crouched(0.044f, 0.044f, 0.028f);
  static const Pose braceFR = crouched(0.044f, -0.044f, 0.028f);
  static const Pose bow = bowPose(0.0f);
  static const Pose bowL = bowPose(0.016f);
  static const Pose bowR = bowPose(-0.016f);

  switch (step) {
    case DanceStep::Stand: return st;
    case DanceStep::BounceDown: return bounceDown;
    case DanceStep::BounceUp: return bounceUp;
    case DanceStep::SwayLeft: return swayL;
    case DanceStep::SwayRight: return swayR;
    case DanceStep::Crouch: return low;
    case DanceStep::BraceFL: return braceFL;
    case DanceStep::PreLiftFL: {
      Pose p = braceFL;
      p.deg[0] = 0.0f; p.deg[1] = -70.0f; p.deg[2] = 60.0f;
      return p;
    }
    case DanceStep::UpFL:
    case DanceStep::TapFL_A:
    case DanceStep::TapFL_B: {
      Pose p = braceFL;
      p.deg[0] = step == DanceStep::TapFL_A ? -15.0f : (step == DanceStep::TapFL_B ? 15.0f : 0.0f);
      p.deg[1] = -67.0f; p.deg[2] = -63.0f;
      return p;
    }
    case DanceStep::BraceFR: return braceFR;
    case DanceStep::PreLiftFR: {
      Pose p = braceFR;
      p.deg[3] = 0.0f; p.deg[4] = -70.0f; p.deg[5] = 60.0f;
      return p;
    }
    case DanceStep::UpFR:
    case DanceStep::TapFR_A:
    case DanceStep::TapFR_B: {
      Pose p = braceFR;
      p.deg[3] = step == DanceStep::TapFR_A ? 15.0f : (step == DanceStep::TapFR_B ? -15.0f : 0.0f);
      p.deg[4] = -67.0f; p.deg[5] = -63.0f;
      return p;
    }
    case DanceStep::Bow: return bow;
    case DanceStep::BowWagL: return bowL;
    case DanceStep::BowWagR: return bowR;
  }
  return st;
}

Pose uniformPose(float pitchDeg, float kneeDeg) {
  Pose p{};
  for (int i = 0; i < JointCount; i += 3) {
    p.deg[i + 1] = pitchDeg;
    p.deg[i + 2] = kneeDeg;
  }
  return p;
}

constexpr int OppLeg[LegCount] = {3, 2, 1, 0};
constexpr int AdjLeg[LegCount][2] = {{1, 2}, {0, 3}, {0, 3}, {1, 2}};

Pose cornerPose(int c, float cp, float ck, float ap, float ak, float op, float ok) {
  Pose p{};
  p.deg[3 * c + 1] = cp;
  p.deg[3 * c + 2] = ck;
  int opp = OppLeg[c];
  p.deg[3 * opp + 1] = op;
  p.deg[3 * opp + 2] = ok;
  for (int k = 0; k < 2; ++k) {
    int a = AdjLeg[c][k];
    p.deg[3 * a + 1] = ap;
    p.deg[3 * a + 2] = ak;
  }
  return p;
}

Pose legPose(Pose base, int leg, float pitchDeg, float kneeDeg) {
  base.deg[3 * leg + 1] = pitchDeg;
  base.deg[3 * leg + 2] = kneeDeg;
  return base;
}

float imuTiltDeg(ImuState imu) {
  float c = fmaxf(-1.0f, fminf(1.0f, cosf(imu.rollRad) * cosf(imu.pitchRad)));
  return acosf(c) * (180.0f / Pi);
}
}  // namespace

Pose stand() {
  Pose p{};
  for (int i = 0; i < JointCount; i += 3) { p.deg[i+1] = -27; p.deg[i+2] = 45; }
  return p;
}

Pose levelPose(float liftMeters, float yawRad) {
  Pose p;
  float cy = cosf(yawRad), sy = sinf(yawRad);
  for (int leg = 0; leg < LegCount; ++leg) {
    float x0 = MountX[leg] * FootSpan, y0 = MountY[leg] * FootSpan;
    float x = x0 * cy - y0 * sy, y = x0 * sy + y0 * cy;
    legTarget(p, leg, x - x0, y - y0, liftMeters);
  }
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

Pose gaitPose(float phase, Stick command, Gait gait, int crawlDir) {
  const Cycle& pattern = cycle(gait);
  const float* off = activeOffsets(gait, crawlDir);
  float duty = pattern.duty;
  float stride[LegCount], lift[LegCount];
  float leftCmd = gait == Gait::Gallop ? 0.5f * command.left : command.left;
  float demand = hypotf(command.forward, leftCmd) + fabsf(command.turn);
  float mag = fminf(1.0f, demand);
  float stepLength = pattern.stepLength / fmaxf(1.0f, demand);
  float baseLift = pattern.baseLift * smooth(mag);
  float shiftX = 0.0f, shiftY = 0.0f;

  for (int i = 0; i < LegCount; ++i) {
    float f = phase + off[i];
    f -= floorf(f);
    float swing = fmaxf(0.0f, (f - duty) / (1.0f - duty));
    if (f < duty) {
      stride[i] = 0.5f - f / duty;
    } else if (pattern.swingMargin > 0.0f) {
      float ux = (swing - pattern.swingMargin) / (1.0f - 2.0f * pattern.swingMargin);
      stride[i] = -0.5f + smooth(ux);
    } else {
      stride[i] = -0.5f + cycloid(swing);
    }
    if (gait == Gait::Trot) {
      float sine = sinf(Pi * swing);
      lift[i] = baseLift + pattern.liftHeight * mag * sine * sine;
      continue;
    }
    if (gait == Gait::Gallop) {
      float sine = sinf(Pi * swing);
      float zSwing = sine > 0.0f ? powf(sine, pattern.liftPow) : 0.0f;
      lift[i] = baseLift + pattern.liftHeight * mag * zSwing;
      continue;
    }
    // Crawl: transfer load before toe-off; gently shorten the swing leg as its load falls.
    constexpr float TransferCentre = Crawl.duty + (1.0f - Crawl.duty) / 2.0f - 0.014f;
    float distance = f - TransferCentre;
    distance -= floorf(distance + 0.5f);
    float z = distance / 0.124f;
    float transfer = mag * expf(-0.5f * z * z);
    float heightPhase = f - duty + 0.007f;
    heightPhase -= floorf(heightPhase);
    float sine = sinf(Pi * fminf(1.0f, heightPhase / (1.0f - duty + 0.006f)));
    lift[i] = baseLift + pattern.liftHeight * mag * sine * sine + 0.0035f * transfer;
    shiftX += MountX[i] * 0.018f * transfer;
    shiftY += MountY[i] * 0.018f * transfer;
  }

  Pose p;
  for (int i = 0; i < LegCount; ++i) {
    float dx = command.forward - command.turn * MountY[i];
    float dy = leftCmd + command.turn * MountX[i];
    legTarget(p, i, shiftX + stepLength * dx * stride[i], shiftY + stepLength * dy * stride[i], lift[i]);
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

int danceDurationMs() { return Routine[sizeof(Routine)/sizeof(Routine[0])-1].endMs; }

Pose dance(float seconds) {
  const float elapsedMs = 1000.0f * seconds;
  DanceStep previous = DanceStep::Stand;
  int startMs = 0;
  for (const auto& point : Routine) {
    if (elapsedMs <= point.endMs)
      return blend(dancePoseStep(previous), dancePoseStep(point.pose), float(elapsedMs - startMs) / (point.endMs - startMs));
    previous = point.pose;
    startMs = point.endMs;
  }
  return stand();
}

int recoveryDurationMs(RecoveryKind kind) {
  if (kind == RecoveryKind::Belly) return 4000;
  if (kind == RecoveryKind::Outward) return 4900;
  if (kind == RecoveryKind::Inward) return 13750;
  return 0;
}

RecoveryKind classifyRecovery(ImuState imu, int& corner) {
  corner = 0;
  if (!imu.ready || !imu.valid) return RecoveryKind::Belly;
  float tilt = imuTiltDeg(imu);
  if (tilt > TiltCutoffDeg) return RecoveryKind::None;
  if (tilt < 15.0f) return RecoveryKind::Belly;
  float best = -1e6f;
  for (int i = 0; i < LegCount; ++i) {
    float score = MountX[i] * imu.pitchRad - MountY[i] * imu.rollRad;
    if (score > best) {
      best = score;
      corner = i;
    }
  }
  return tilt < 38.0f ? RecoveryKind::Outward : RecoveryKind::Inward;
}

Pose recoveryPose(RecoveryKind kind, int corner, const Pose& start, float seconds) {
  if (corner < 0 || corner >= LegCount) corner = 0;
  const Pose st = stand();
  const float ms = seconds * 1000.0f;
  auto eval = [&](const int* durs, const Pose* poses, int count) -> Pose {
    float elapsed = 0.0f;
    Pose prev = start;
    for (int i = 0; i < count; ++i) {
      if (ms <= elapsed + durs[i]) return blend(prev, poses[i], (ms - elapsed) / durs[i]);
      elapsed += durs[i];
      prev = poses[i];
    }
    return poses[count - 1];
  };
  if (kind == RecoveryKind::Belly) {
    static const int durs[] = {1000, 1200, 1200, 600};
    const Pose poses[] = {uniformPose(-62, 84), uniformPose(-42, 72), st, st};
    return eval(durs, poses, 4);
  }
  if (kind == RecoveryKind::Outward) {
    static const int durs[] = {700, 850, 850, 950, 950, 600};
    const Pose poses[] = {
      legPose(uniformPose(-34, 58), corner, -56, -74),
      legPose(uniformPose(-28, 48), corner, -34, -22),
      legPose(st, corner, -14, 0),
      uniformPose(-42, 70),
      st,
      st,
    };
    return eval(durs, poses, 6);
  }
  if (kind == RecoveryKind::Inward) {
    const int a1 = AdjLeg[corner][0], a2 = AdjLeg[corner][1], opp = OppLeg[corner];
    static const int durs[] = {1700, 900, 900, 900, 900, 900, 900, 1000, 1150, 1000, 950, 950, 600};
    const Pose p0 = legPose(uniformPose(-72, -72), corner, 0, 82);
    const Pose m1 = legPose(p0, a1, -80, 0), t1 = legPose(p0, a1, -74, 82);
    const Pose m2 = legPose(t1, a2, -80, 0), t2 = legPose(t1, a2, -74, 82);
    const Pose m3 = legPose(t2, opp, -80, 0), t3 = legPose(t2, opp, -74, 82);
    const Pose poses[] = {
      p0, m1, t1, m2, t2, m3, t3,
      cornerPose(corner, -74, 82, -50, 74, -74, 82),
      cornerPose(corner, -74, 82, -18, 30, -74, 82),
      cornerPose(corner, -68, 82, -18, 30, -74, 82),
      uniformPose(-42, 70),
      st,
      st,
    };
    return eval(durs, poses, 13);
  }
  return start;
}

void Motion::queueRecovery(RecoveryKind kind, int corner) {
  queuedRecovery_ = kind;
  queuedCorner_ = (corner >= 0 && corner < LegCount) ? corner : 0;
}

void Motion::setCapabilities(bool levelReady, bool gallopReady, bool danceReady) {
  levelReady_ = levelReady;
  gallopReady_ = gallopReady;
  danceReady_ = danceReady;
}

void Motion::setWalkYawAssist(bool crawl, bool trot, bool gallop) {
  crawlYawAssist_ = crawl;
  trotYawAssist_ = trot;
  gallopYawAssist_ = gallop;
}

bool Motion::gaitAvailable(Gait g, bool imuReady) const {
  if (g == Gait::Gallop) return gallopReady_;
  if (g == Gait::Level) return imuReady && levelReady_;
  return true;
}

bool Motion::yawAssistEnabled(Gait g) const {
  if (g == Gait::Crawl) return crawlYawAssist_;
  if (g == Gait::Trot) return trotYawAssist_;
  if (g == Gait::Gallop) return gallopYawAssist_;
  return false;
}

void Motion::enter(Stage next) { stage_ = next; time_ = 0; start_ = target_; }

void Motion::walkStep(Stick command) {
  velocity_.forward += 0.10f * (command.forward - velocity_.forward);
  velocity_.left += 0.10f * (command.left - velocity_.left);
  velocity_.turn += 0.10f * (command.turn - velocity_.turn);
  phase_ += Dt / cycle(gait_).period;
  phase_ -= floorf(phase_);
  target_ = gaitPose(phase_, velocity_, gait_, crawlDir_);
}

bool Motion::tick(Command command, uint32_t now, ImuState imu) {
  constexpr int ModeCount = 4;
  for (uint8_t step = 0; step < command.toggleGait; ++step) {
    for (int attempt = 0; attempt < ModeCount; ++attempt) {
      Gait next = static_cast<Gait>((int(selected_) + 1) % ModeCount);
      selected_ = next;
      if (gaitAvailable(next, imu.ready)) break;
    }
  }
  if (!gaitAvailable(selected_, imu.ready)) selected_ = Gait::Crawl;
  if (stage_ == Stage::Off || stage_ == Stage::Standing) {
    if (gait_ != selected_) walkYawErr_ = 0.0f;
    gait_ = selected_;
  }
  bool inJump = stage_ == Stage::JumpPreparing || stage_ == Stage::Jumping;
  if (!command.enabled || !command.jumpHeld) jumpQueued_ = false;
  else if (command.jumpPressed && !inJump) jumpQueued_ = true;
  if (!command.enabled || jumpQueued_) { greet_ = false; danceQueued_ = false; }
  bool moving = command.enabled && (command.stick.forward != 0 || command.stick.left != 0 || command.stick.turn != 0);
  if (command.enabled && command.wave && !inJump && !jumpQueued_ &&
      stage_ != Stage::Waving && stage_ != Stage::Lowering &&
      stage_ != Stage::Dancing && stage_ != Stage::DanceAborting) {
    greet_ = true;
    danceQueued_ = false;
  }
  if (command.enabled && command.dance && danceReady_ && !inJump && !jumpQueued_ &&
      stage_ != Stage::Waving && stage_ != Stage::Lowering &&
      stage_ != Stage::Dancing && stage_ != Stage::DanceAborting) {
    danceQueued_ = true;
    greet_ = false;
  }
  if (time_ < 100.0f) time_ += Dt;
  if (stage_ != Stage::Off && stage_ != Stage::Starting && stage_ != Stage::TiltCutoff) {
    if (imu.ready && imu.valid && imuTiltDeg(imu) > TiltCutoffDeg) tiltCutoffMs_ += TickMs;
    else tiltCutoffMs_ = 0;
    if (tiltCutoffMs_ >= TiltCutoffDwellMs) {
      greet_ = false; danceQueued_ = false; jumpQueued_ = false; walkYawErr_ = 0.0f;
      queuedRecovery_ = RecoveryKind::None; recoveryKind_ = RecoveryKind::None;
      tiltCutoffMs_ = 0; uprightMs_ = 0; cutoffRearmed_ = !command.enabled;
      enter(Stage::TiltCutoff);
    }
  } else {
    tiltCutoffMs_ = 0;
  }
  const bool canRecover = stage_ == Stage::Standing || stage_ == Stage::Walking ||
                          stage_ == Stage::Landing || stage_ == Stage::Settling ||
                          stage_ == Stage::Levelling;
  if (canRecover && command.enabled && (command.recover || queuedRecovery_ != RecoveryKind::None)) {
    int corner = 0;
    RecoveryKind kind = queuedRecovery_;
    if (kind == RecoveryKind::None || kind == RecoveryKind::Auto) {
      kind = classifyRecovery(imu, corner);
    } else {
      corner = queuedCorner_;
    }
    queuedRecovery_ = RecoveryKind::None;
    if (kind != RecoveryKind::None) {
      greet_ = false; danceQueued_ = false; jumpQueued_ = false; velocity_ = {}; phase_ = 0; walkYawErr_ = 0.0f;
      recoveryKind_ = kind; recoveryCorner_ = corner; sequenceMs_ = 0;
      if (selected_ == Gait::Level) { selected_ = Gait::Crawl; gait_ = Gait::Crawl; }
      enter(Stage::Recovering);
    }
  } else if (stage_ != Stage::TiltCutoff && !canRecover && queuedRecovery_ != RecoveryKind::None && stage_ != Stage::Off) {
    queuedRecovery_ = RecoveryKind::None;
  }
  switch (stage_) {
    case Stage::Off:
      if (!command.enabled) return false;
      enter(Stage::Starting);  // Supported robot begins at the pictured CAD zero.
      break;
    case Stage::Starting:
      target_ = blend(start_, stand(), time_ / 1.2f);
      if (time_ >= 1.2f) enter(Stage::Standing);
      break;
    case Stage::Standing:
      walkYawErr_ = 0.0f;
      if (gait_ == Gait::Level) {
        levelRoll_ = 0; levelPitch_ = 0; levelYaw_ = 0;
        cmdRoll_ = 0; cmdPitch_ = 0; cmdYaw_ = 0;
        yawErr_ = 0; levelBlendTime_ = 0;
        rollActive_ = false; pitchActive_ = false; yawActive_ = false;
        targetLift_ = LevelDefaultLift; effectiveLift_ = LevelDefaultLift;
        greet_ = false; danceQueued_ = false; jumpQueued_ = false;
        enter(Stage::Levelling);
      } else if (jumpQueued_) { jumpQueued_ = false; sequenceMs_ = 0; enter(Stage::JumpPreparing); }
      else if (greet_) { greet_ = false; sequenceMs_ = 0; enter(Stage::Waving); }
      else if (danceQueued_) { danceQueued_ = false; sequenceMs_ = 0; enter(Stage::Dancing); }
      else if (moving) {
        velocity_ = {};
        phase_ = 0;
        walkYawErr_ = 0.0f;
        if (gait_ == Gait::Gallop) {
          if (hypotf(command.stick.forward, command.stick.left) < 0.05f) crawlDir_ = 1;
          else crawlDir_ = command.stick.forward < 0.0f ? 2 : 0;
        } else {
          crawlDir_ = pickCrawlDir(command.stick);
        }
        enter(Stage::Walking);
      }
      break;
    case Stage::Walking:
      if (moving && !greet_ && !danceQueued_ && !jumpQueued_ && gait_ == selected_) {
        Stick cmd = command.stick;
        if (gait_ == Gait::Gallop) cmd.turn *= 0.55f;
        if (yawAssistEnabled(gait_) && imu.ready && imu.valid &&
            fabsf(command.stick.turn) < 0.02f && hypotf(cmd.forward, cmd.left) > 0.08f) {
          constexpr float DeadbandRad = 0.8f * Pi / 180.0f;
          float yr = fabsf(imu.yawRateRad) > DeadbandRad ? imu.yawRateRad : 0.0f;
          walkYawErr_ = fmaxf(-0.35f, fminf(0.35f, walkYawErr_ + yr * Dt));
          float kp = gait_ == Gait::Gallop ? 2.8f : 1.0f;
          float kd = gait_ == Gait::Gallop ? 0.35f : 0.14f;
          cmd.turn = fmaxf(-0.35f, fminf(0.35f, -kp * walkYawErr_ - kd * yr));
        } else {
          walkYawErr_ = 0.0f;
        }
        walkStep(cmd);
        break;
      }
      walkYawErr_ = 0.0f;
      enter(Stage::Landing);
      // fall through
    case Stage::Landing: {
      if (gait_ == Gait::Gallop) {
        // Gallop duty < 0.75 has no guaranteed 4-foot stance at full stride: smoothly ramp down.
        velocity_.forward *= 0.88f;
        velocity_.left *= 0.88f;
        velocity_.turn *= 0.88f;
        float speed = hypotf(velocity_.forward, velocity_.left) + fabsf(velocity_.turn);
        if (speed < 0.08f || time_ >= cycle(gait_).period) {
          velocity_ = {};
          enter(Stage::Settling);
          break;
        }
        phase_ += Dt / cycle(gait_).period;
        phase_ -= floorf(phase_);
        target_ = gaitPose(phase_, velocity_, gait_, crawlDir_);
        break;
      }
      if (allFeetStance(phase_, gait_, crawlDir_) || time_ >= cycle(gait_).period) {
        enter(Stage::Settling);
        break;
      }
      walkStep(velocity_);
      break;
    }
    case Stage::Settling:
      target_ = blend(start_, stand(), time_ / 0.50f);
      if (time_ >= 0.50f) enter(Stage::Standing);
      break;
    case Stage::Waving:
      if (!command.enabled) {
        enter(Stage::Lowering);
        break;
      }
      sequenceMs_ += TickMs;
      target_ = wave(sequenceMs_ * 0.001f);
      if (sequenceMs_ >= waveDurationMs()) enter(Stage::Standing);
      break;
    case Stage::Dancing:
      if (!command.enabled) {
        enter(Stage::DanceAborting);
        break;
      }
      sequenceMs_ += TickMs;
      target_ = dance(sequenceMs_ * 0.001f);
      if (sequenceMs_ >= danceDurationMs()) enter(Stage::Standing);
      break;
    case Stage::DanceAborting: {
      const bool flUp = sequenceMs_ > DanceFlUpStartMs && sequenceMs_ < DanceFlUpEndMs;
      const bool frUp = sequenceMs_ > DanceFrUpStartMs && sequenceMs_ < DanceFrUpEndMs;
      if (flUp || frUp) {
        const float ms = time_ * 1000.0f;
        const Pose preLift = dancePoseStep(flUp ? DanceStep::PreLiftFL : DanceStep::PreLiftFR);
        const Pose brace = dancePoseStep(flUp ? DanceStep::BraceFL : DanceStep::BraceFR);
        if (ms < 320.0f) {
          target_ = blend(start_, preLift, ms / 320.0f);
        } else if (ms < DanceLowerMs) {
          target_ = blend(preLift, brace, (ms - 320.0f) / (DanceLowerMs - 320.0f));
        } else if (ms < DanceLowerMs + DanceStandMs) {
          target_ = blend(brace, stand(), (ms - DanceLowerMs) / DanceStandMs);
        } else {
          target_ = stand();
          enter(Stage::Standing);
        }
      } else {
        target_ = blend(start_, stand(), time_ / (DanceStandMs * 0.001f));
        if (time_ >= DanceStandMs * 0.001f) enter(Stage::Standing);
      }
      break;
    }
    case Stage::JumpPreparing:
      if (!command.enabled || !command.jumpHeld) {
        enter(Stage::Settling);
        break;
      }
      sequenceMs_ += TickMs;
      if (sequenceMs_ < 1000) {
        target_ = jumpPose(45 + (JumpCrouch - 45) * smooth(sequenceMs_ / 700.f));
        break;
      }
      launchMs_ = now;
      enter(Stage::Jumping);
      // Commit with the first push-off frame. Button releases cannot interrupt the catch.
      // fall through
    case Stage::Jumping: {
      uint32_t elapsed = now - launchMs_;
      if (elapsed >= 1100) { target_ = stand(); enter(Stage::Standing); }
      else target_ = jumpPose(jumpKnee(elapsed));
      break;
    }
    case Stage::Lowering:
      // Reverse the approach, centre a sweeping paw, or finish a descent already in progress.
      if (sequenceMs_ <= SweepStartMs) {
        sequenceMs_ -= TickMs;
      } else if (sequenceMs_ < SweepEndMs) {
        target_ = blend(start_, wavePose(Paw::Up), time_ * 1000 / CentrePawMs);
        if (time_ * 1000 >= CentrePawMs) sequenceMs_ = SweepEndMs;
        break;
      } else {
        sequenceMs_ += TickMs;
      }
      target_ = wave(sequenceMs_ * 0.001f);
      if (sequenceMs_ <= 0 || sequenceMs_ >= waveDurationMs()) enter(Stage::Standing);
      break;
    case Stage::Levelling: {
      greet_ = false; danceQueued_ = false; jumpQueued_ = false;
      if (selected_ != Gait::Level) {
        gait_ = selected_;
        enter(Stage::Settling);
        break;
      }
      constexpr float HeightRate = 0.040f;
      targetLift_ = fmaxf(LevelLiftMin, fminf(LevelLiftMax, targetLift_ - command.stick.forward * HeightRate * Dt));
      if (!imu.valid) break;
      levelBlendTime_ += Dt;

      constexpr float WakeRad = 1.5f * Pi / 180.0f;
      constexpr float SettleRad = 0.4f * Pi / 180.0f;
      constexpr float SmallRad = 1.5f * Pi / 180.0f;
      constexpr float LargeRad = 6.0f * Pi / 180.0f;
      constexpr float MaxTiltRad = 0.24f;
      auto axisError = [&](float angle, bool& active, float wake, float settle) -> float {
        float mag = fabsf(angle);
        if (!active) {
          if (mag > wake) active = true;
          else return 0.0f;
        } else if (mag < settle) {
          active = false;
          return 0.0f;
        }
        return angle - copysignf(settle, angle);
      };
      float rollErr = axisError(imu.rollRad, rollActive_, WakeRad, SettleRad);
      float pitchErr = axisError(imu.pitchRad, pitchActive_, WakeRad, SettleRad);
      float tRoll = smooth((fabsf(rollErr) - SmallRad) / (LargeRad - SmallRad));
      float tPitch = smooth((fabsf(pitchErr) - SmallRad) / (LargeRad - SmallRad));
      float kpRoll = 0.05f + 0.07f * tRoll, kiRoll = 1.2f + 1.2f * tRoll;
      float kpPitch = 0.05f + 0.07f * tPitch, kiPitch = 1.2f + 1.2f * tPitch;
      float maxStepRoll = (0.30f + 0.30f * tRoll) * Dt;
      float maxStepPitch = (0.30f + 0.30f * tPitch) * Dt;

      float nextRoll = fmaxf(-MaxTiltRad, fminf(MaxTiltRad, levelRoll_ + kiRoll * rollErr * Dt));
      float nextPitch = fmaxf(-MaxTiltRad, fminf(MaxTiltRad, levelPitch_ + kiPitch * pitchErr * Dt));
      float rawRoll = fmaxf(-MaxTiltRad, fminf(MaxTiltRad, nextRoll + kpRoll * rollErr));
      float rawPitch = fmaxf(-MaxTiltRad, fminf(MaxTiltRad, nextPitch + kpPitch * pitchErr));
      cmdRoll_ += fmaxf(-maxStepRoll, fminf(maxStepRoll, rawRoll - cmdRoll_));
      cmdPitch_ += fmaxf(-maxStepPitch, fminf(maxStepPitch, rawPitch - cmdPitch_));

      constexpr float YawRateDeadband = 1.2f * Pi / 180.0f;
      constexpr float YawActiveDeadband = 0.6f * Pi / 180.0f;
      constexpr float WakeYaw = 2.0f * Pi / 180.0f;
      constexpr float SettleYaw = 0.6f * Pi / 180.0f;
      constexpr float SmallYaw = 2.0f * Pi / 180.0f;
      constexpr float LargeYaw = 7.0f * Pi / 180.0f;
      float activeDeadband = yawActive_ ? YawActiveDeadband : YawRateDeadband;
      float yawRate = fabsf(imu.yawRateRad) > activeDeadband ? imu.yawRateRad : 0.0f;
      float nextYawErr = fmaxf(-0.45f, fminf(0.45f, yawErr_ + yawRate * Dt));
      bool yawAtRail = (cmdYaw_ >= LevelMaxYawRad - 1e-4f && yawRate > 0.0f) ||
                       (cmdYaw_ <= -LevelMaxYawRad + 1e-4f && yawRate < 0.0f);
      if (!yawAtRail || fabsf(nextYawErr) < fabsf(yawErr_)) yawErr_ = nextYawErr;
      float yawErrAdj = axisError(yawErr_, yawActive_, WakeYaw, SettleYaw);
      float tYaw = smooth((fabsf(yawErrAdj) - SmallYaw) / (LargeYaw - SmallYaw));
      float kpYaw = 0.06f + 0.08f * tYaw, kiYaw = 1.2f + 1.2f * tYaw;
      float maxStepYaw = (0.35f + 0.35f * tYaw) * Dt;
      float nextYaw = fmaxf(-LevelMaxYawRad, fminf(LevelMaxYawRad, levelYaw_ + kiYaw * yawErrAdj * Dt));
      float rawYaw = fmaxf(-LevelMaxYawRad, fminf(LevelMaxYawRad, nextYaw + kpYaw * yawErrAdj));
      cmdYaw_ += fmaxf(-maxStepYaw, fminf(maxStepYaw, rawYaw - cmdYaw_));
      if (fabsf(rawYaw - cmdYaw_) < 1e-4f || fabsf(nextYaw) <= fabsf(levelYaw_)) levelYaw_ = nextYaw;

      float cy = cosf(cmdYaw_), sy = sinf(cmdYaw_);
      float d[LegCount], dMin = 1e6f, dMax = -1e6f;
      for (int i = 0; i < LegCount; ++i) {
        d[i] = FootSpan * (MountY[i] * cmdRoll_ - MountX[i] * cmdPitch_);
        if (d[i] < dMin) dMin = d[i];
        if (d[i] > dMax) dMax = d[i];
      }
      const bool rollFree = fabsf(rawRoll - cmdRoll_) < 1e-4f || fabsf(nextRoll) <= fabsf(levelRoll_);
      const bool pitchFree = fabsf(rawPitch - cmdPitch_) < 1e-4f || fabsf(nextPitch) <= fabsf(levelPitch_);
      constexpr float Stroke = LevelLiftMax - LevelLiftMin;
      if (dMax - dMin > Stroke) {
        float scale = Stroke / (dMax - dMin);
        dMin = 1e6f; dMax = -1e6f;
        for (int i = 0; i < LegCount; ++i) {
          d[i] *= scale;
          if (d[i] < dMin) dMin = d[i];
          if (d[i] > dMax) dMax = d[i];
        }
        if (rollFree && fabsf(nextRoll) <= fabsf(levelRoll_)) levelRoll_ = nextRoll;
        if (pitchFree && fabsf(nextPitch) <= fabsf(levelPitch_)) levelPitch_ = nextPitch;
      } else {
        if (rollFree) levelRoll_ = nextRoll;
        if (pitchFree) levelPitch_ = nextPitch;
      }
      effectiveLift_ = fmaxf(LevelLiftMin - dMin, fminf(LevelLiftMax - dMax, targetLift_));
      Pose desired;
      for (int i = 0; i < LegCount; ++i) {
        float x0 = MountX[i] * FootSpan, y0 = MountY[i] * FootSpan;
        float x2 = x0 * cy - y0 * sy, y2 = x0 * sy + y0 * cy;
        float lift = fmaxf(LevelLiftMin, fminf(LevelLiftMax, effectiveLift_ + d[i]));
        legTarget(desired, i, x2 - x0, y2 - y0, lift);
      }
      target_ = levelBlendTime_ < 0.40f ? blend(start_, desired, levelBlendTime_ / 0.40f) : desired;
      break;
    }
    case Stage::Recovering:
      greet_ = false; danceQueued_ = false; jumpQueued_ = false; queuedRecovery_ = RecoveryKind::None;
      if (!command.enabled) break;
      sequenceMs_ += TickMs;
      target_ = recoveryPose(recoveryKind_, recoveryCorner_, start_, sequenceMs_ * 0.001f);
      if (sequenceMs_ >= recoveryDurationMs(recoveryKind_)) {
        recoveryKind_ = RecoveryKind::None;
        enter(Stage::Standing);
      }
      break;
    case Stage::TiltCutoff:
      greet_ = false; danceQueued_ = false; jumpQueued_ = false; queuedRecovery_ = RecoveryKind::None;
      if (!command.enabled) cutoffRearmed_ = true;
      if (imu.ready && imu.valid && imuTiltDeg(imu) < TiltRecoverDeg) {
        if (uprightMs_ < TiltUprightDwellMs) uprightMs_ += TickMs;
      } else {
        uprightMs_ = 0;
      }
      if (cutoffRearmed_ && uprightMs_ >= TiltUprightDwellMs && command.enabled) {
        recoveryKind_ = RecoveryKind::None;
        tiltCutoffMs_ = 0; uprightMs_ = 0; cutoffRearmed_ = false;
        if (selected_ == Gait::Level) { selected_ = Gait::Crawl; gait_ = Gait::Crawl; }
        enter(Stage::Starting);
      }
      break;
  }
  return true;
}
}  // namespace r4
