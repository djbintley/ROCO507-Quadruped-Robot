#include "../include/R4Robot.h"
#include <Arduino.h>
#include <Bluepad32.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace r4 {
namespace {
ControllerPtr active = nullptr;
ControllerPtr candidates[BP32_MAX_CONTROLLERS]{};
bool connectionChanged = false;
const char* const Legs[] = {"FL","FR","RL","RR"};
const char* const Axes[] = {"YAW","PITCH","KNEE"};
const char* gaitName(Gait gait) {
  if (gait == Gait::Trot) return "trot";
  if (gait == Gait::Gallop) return "gallop";
  if (gait == Gait::Level) return "level";
  return "crawl";
}

void connected(ControllerPtr pad) {
  int index = pad->index();
  if (index >= 0 && index < BP32_MAX_CONTROLLERS) candidates[index] = pad;
  Serial.println("Bluetooth device connected; waiting for gamepad data.");
}
void disconnected(ControllerPtr pad) {
  for (auto& candidate : candidates) if (candidate == pad) candidate = nullptr;
  if (pad == active) { active = nullptr; connectionChanged = true; Serial.println("Gamepad disconnected."); }
}

int named(const char* text, const char* const* names, int count) {
  for (int i = 0; i < count; ++i) if (!strcasecmp(text,names[i])) return i;
  return -1;
}
bool number(const char* text, float& out) {
  char* end;
  out = strtof(text,&end);
  return end != text && *end == 0 && isfinite(out);
}
void show(int id, const Joint& j) {
  Serial.printf("%s %-5s ch=%d low=%g deg/%d zero=%d high=%g deg/%d\n",
                Legs[id/3],Axes[id%3],j.channel,j.lowDeg,j.lowTicks,j.zeroTicks,j.highDeg,j.highTicks);
}
void help() {
  Serial.println("STATUS | SHOW | OFF | DRIVE | IMUZERO | EDIT | SELECT FL YAW 0 | JOG +/-1..5");
  Serial.println("MARK ZERO | MARK LOW <negative deg> | MARK HIGH <positive deg> | STORE | SAVE | CANCEL");
  Serial.println("RECOVER [AUTO|BELLY|OUT|IN] [FL|FR|RL|RR]");
}
}  // namespace

void Robot::busFault() {
  busReady_ = false; drive_ = false; edit_ = false; pad_.reset();
  Serial.println("PCA fault latched. Outputs unknown. Support chassis, isolate servo power, check bus and reset.");
}
void Robot::halt() {
  drive_ = false; motion_ = Motion{}; pad_.reset();
  if (busReady_ && !pca_.off()) busFault();
}
bool Robot::checkWorkspace() {
  jumpReady_ = false;
  levelReady_ = false;
  recoveryReady_ = false;
  gallopReady_ = false;
  danceReady_ = false;
  if (!validProfile(profile_)) return false;
  auto fitsSilent = [this](const Pose& pose) {
    for (int i = 0; i < JointCount; ++i) {
      float a = pose.deg[i];
      if (!(a >= profile_.joints[i].lowDeg && a <= profile_.joints[i].highDeg)) return false;
    }
    return true;
  };
  auto fits = [this](const Pose& pose) {
    for (int i = 0; i < JointCount; ++i) {
      float a = pose.deg[i];
      if (!(a >= profile_.joints[i].lowDeg && a <= profile_.joints[i].highDeg)) {
        Serial.printf("Drive inhibited: %s %s needs %.2f deg. Check mechanical travel.\n",Legs[i/3],Axes[i%3],a);
        return false;
      }
    }
    return true;
  };
  // All wave waypoints land on 10 ms boundaries, including the return to stand.
  for (int ms = 0; ms <= waveDurationMs(); ms += 10) if (!fits(wave(ms*.001f))) return false;
  auto fitsCycle = [&](Stick stick, Gait g, int dir, bool quiet) {
    for (int s = 0; s < 64; ++s) {
      Pose p = gaitPose(s/64.f,stick,g,dir);
      if (!(quiet ? fitsSilent(p) : fits(p))) return false;
    }
    return true;
  };
  auto fitsCore = [&](Stick stick) {
    for (int dir = 0; dir < 4; ++dir) {
      if (!fitsCycle(stick,Gait::Crawl,dir,false)) return false;
    }
    return fitsCycle(stick,Gait::Trot,0,false);
  };
  if (!fitsCore({0,0,1}) || !fitsCore({0,0,-1})) return false;
  for (int d = 0; d < 32; ++d) {
    float angle = d*6.2831853f/32;
    float x = cosf(angle), y = sinf(angle);
    if (!fitsCore({x,y,0})) return false;
    if (d%4 == 0 && (!fitsCore({x,y,1}) || !fitsCore({x,y,-1}))) return false;
  }
  gallopReady_ = true;
  for (int dir : {0, 1, 2}) {
    if (!fitsCycle({0,0,1},Gait::Gallop,dir,true) || !fitsCycle({0,0,-1},Gait::Gallop,dir,true))
      gallopReady_ = false;
  }
  for (int d = 0; d < 32 && gallopReady_; ++d) {
    float angle = d*6.2831853f/32;
    float x = cosf(angle), y = sinf(angle);
    int dir = x < 0.0f ? 2 : 0;
    if (!fitsCycle({x,y,0},Gait::Gallop,dir,true)) gallopReady_ = false;
    if (d%4 == 0 && (!fitsCycle({x,y,1},Gait::Gallop,dir,true) || !fitsCycle({x,y,-1},Gait::Gallop,dir,true)))
      gallopReady_ = false;
  }
  if (!gallopReady_) Serial.println("Gallop unavailable: the saved profile does not cover its full stride.");
  danceReady_ = true;
  for (int ms = 0; ms <= danceDurationMs() && danceReady_; ms += 20) {
    if (!fitsSilent(dance(ms*.001f))) danceReady_ = false;
  }
  if (!danceReady_) Serial.println("Dance unavailable: the saved profile does not cover all dance poses.");
  // Jump pitch and knee move monotonically between these two calibrated poses.
  uint16_t ticks[16];
  jumpReady_ = makeFrame(profile_,jumpPose(JumpCrouch),ticks) && makeFrame(profile_,jumpPose(JumpExtension),ticks);
  if (!jumpReady_) Serial.println("Jump unavailable: the saved profile does not cover its full crouch and extension.");
  levelReady_ = makeFrame(profile_,levelPose(LevelLiftMin,-LevelMaxYawRad),ticks) &&
                makeFrame(profile_,levelPose(LevelLiftMin,LevelMaxYawRad),ticks) &&
                makeFrame(profile_,levelPose(LevelLiftMax,-LevelMaxYawRad),ticks) &&
                makeFrame(profile_,levelPose(LevelLiftMax,LevelMaxYawRad),ticks);
  if (!levelReady_) Serial.println("Level unavailable: the saved profile does not cover its full height stroke.");
  recoveryReady_ = true;
  const Pose st = stand();
  for (RecoveryKind kind : {RecoveryKind::Belly, RecoveryKind::Outward, RecoveryKind::Inward}) {
    int corners = kind == RecoveryKind::Belly ? 1 : LegCount;
    int durMs = recoveryDurationMs(kind);
    for (int c = 0; c < corners && recoveryReady_; ++c) {
      for (int ms = 0; ms <= durMs; ms += 50) {
        if (!makeFrame(profile_, recoveryPose(kind, c, st, ms * 0.001f), ticks)) {
          recoveryReady_ = false;
          break;
        }
      }
    }
  }
  if (!recoveryReady_) Serial.println("Recovery unavailable: the saved profile does not cover all recovery poses.");
  motion_.setCapabilities(levelReady_, gallopReady_, danceReady_);
  return true;
}
void Robot::begin() {
  BP32.setup(connected,disconnected);
  BP32.enableVirtualDevice(false);
  busReady_ = pca_.begin();
  if (!busReady_) busFault();
  else if (!imu_.begin()) Serial.println("MPU6050 not found; Level mode inhibited.");
  usable_ = loadProfile(profile_) && checkWorkspace();
  drive_ = busReady_ && usable_;
  Serial.println(drive_ ? "R4 ready. Support at CAD zero for first enable." :
                          "R4 drive inhibited. Use STATUS and HELP.");
  lastTick_ = millis();
}

void Robot::command(char* text) {
  char* args[5];
  int n = 0;
  char* state = nullptr;
  for (char* token = strtok_r(text," \t",&state); token; token = strtok_r(nullptr," \t",&state)) {
    if (n == 5) { help(); return; }
    args[n++] = token;
  }
  if (!n) return;
  auto is = [&](const char* word, int count) { return n == count && !strcasecmp(args[0],word); };
  if (is("HELP",1)) { help(); return; }
  if (is("STATUS",1)) {
    Stick s = pad_.stick();
    const ImuState& imu = imu_.state();
    const char* imuStatus = !imu.ready ? "off" : (imu.valid ? "ok" : "stale");
    constexpr float RadToDeg = 180.0f / 3.14159265359f;
    Serial.printf("PCA=%s profile=%s drive=%d edit=%d fresh=%d L2=%d X=%d Circle=%d Square=%d Triangle=%d R1=%d forward=%.2f left=%.2f turn=%.2f stage=%d gait=%s selected=%s jump=%s gallop=%s dance=%s imu=%s roll=%.1f pitch=%.1f level=%s recovery=%s height=%.0f\n",
      busReady_?"ok":"fault",usable_?"ready":"inhibited",drive_,edit_,pad_.fresh(millis()),pad_.l2(),pad_.cross(),pad_.circle(),pad_.square(),pad_.triangle(),pad_.r1(),
      s.forward,s.left,s.turn,int(motion_.stage()),gaitName(motion_.gait()),gaitName(motion_.selected()),jumpReady_?"ready":"inhibited",
      gallopReady_?"ready":"inhibited",danceReady_?"ready":"inhibited",
      imuStatus,imu.rollRad*RadToDeg,imu.pitchRad*RadToDeg,(levelReady_ && imu.ready)?"ready":"inhibited",recoveryReady_?"ready":"inhibited",motion_.effectiveHeightMm());
    return;
  }
  if (is("SHOW",1)) {
    const Profile& p = edit_ ? draft_ : profile_;
    for (int i = 0; i < JointCount; ++i) show(i,p.joints[i]);
    return;
  }
  if (is("OFF",1) || is("CANCEL",1)) {
    halt(); edit_ = false; joint_ = -1;
    if (busReady_) Serial.println("Outputs off. DRIVE enables gamepad control. Unsaved edits discarded.");
    return;
  }
  if (!busReady_) { Serial.println("PCA fault. Check bus and reset."); return; }
  if (is("DRIVE",1)) {
    if (edit_ || !usable_) { Serial.println("Finish calibration before DRIVE."); return; }
    if (!drive_) {
      motion_ = Motion{};
      motion_.setCapabilities(levelReady_, gallopReady_, danceReady_);
      pad_.reset();
      drive_ = true;
    }
    Serial.println("Drive enabled. Support at CAD zero before first L2.");
    return;
  }
  if (is("IMUZERO",1)) {
    Stage st = motion_.stage();
    bool stationary = st == Stage::Off || st == Stage::Standing || st == Stage::Levelling || st == Stage::TiltCutoff;
    if (edit_ || !imu_.ready() || !stationary) { Serial.println("IMU not ready, editing, or robot moving."); return; }
    bool ok = imu_.calibrateBias();
    uint32_t now = millis();
    if (ok) imu_.poll(now, true);
    lastTick_ = now;
    midImuPolled_ = false;
    Serial.println(ok ? "IMU gyro bias calibrated." : "IMU calibration failed; keep robot still.");
    return;
  }
  if (n >= 1 && n <= 3 && !strcasecmp(args[0],"RECOVER")) {
    if (edit_ || !drive_ || !recoveryReady_) { Serial.println("Recovery unavailable (check DRIVE and profile)."); return; }
    RecoveryKind kind = RecoveryKind::Auto;
    int leg = 0;
    if (n >= 2) {
      if (!strcasecmp(args[1],"AUTO") && n == 2) kind = RecoveryKind::Auto;
      else if (!strcasecmp(args[1],"BELLY") && n == 2) kind = RecoveryKind::Belly;
      else if (!strcasecmp(args[1],"OUT") && n == 3) { kind = RecoveryKind::Outward; leg = named(args[2],Legs,4); }
      else if (!strcasecmp(args[1],"IN") && n == 3) { kind = RecoveryKind::Inward; leg = named(args[2],Legs,4); }
      else { help(); return; }
      if (leg < 0) { help(); return; }
    }
    motion_.queueRecovery(kind, leg);
    Serial.println("Recovery queued. Hold L2 to execute.");
    return;
  }
  if (is("EDIT",1)) {
    if (edit_) { Serial.println("Already editing."); return; }
    halt();
    if (!busReady_) return;
    draft_ = profile_; edit_ = true; joint_ = -1;
    Serial.println("Editing. Support the robot. SELECT energises one channel at 351 counts."); return;
  }
  if (!edit_) { Serial.println("Use EDIT for calibration or HELP for commands."); return; }
  if (is("SAVE",1)) {
    if (joint_ >= 0) { Serial.println("STORE the selected joint first."); return; }
    if (!validProfile(draft_)) { Serial.println("Need 12 valid joints with unique channels. Use SHOW."); return; }
    if (!saveProfile(draft_)) { Serial.println("Save/verification failed. Drive remains disabled."); return; }
    profile_ = draft_; edit_ = false; usable_ = checkWorkspace();
    Serial.println(usable_ ? "Saved and verified. Use DRIVE when supported at CAD zero." :
                            "Saved. Drive inhibited by measured working limits."); return;
  }
  float value;
  if (is("SELECT",4)) {
    int leg = named(args[1],Legs,4), axis = named(args[2],Axes,3);
    if (leg < 0 || axis < 0 || !number(args[3],value) || value < 0 || value > 15 || truncf(value)!=value) {
      Serial.println("SELECT <FL/FR/RL/RR> <YAW/PITCH/KNEE> <0..15>"); return;
    }
    joint_ = 3*leg+axis; selected_ = Joint{}; selected_.channel = int(value); ticks_ = CentreTicks;
    if (!pca_.one(selected_.channel,ticks_)) { busFault(); return; }
    show(joint_,selected_); return;
  }
  if (joint_ < 0) { Serial.println("SELECT a supported joint first."); return; }
  if (is("JOG",2) && number(args[1],value) && fabsf(value) <= 5 && value != 0 && truncf(value)==value) {
    int next = ticks_+int(value);
    if (next < MinBenchTicks || next > MaxBenchTicks) { Serial.println("Bench pulse bound reached."); return; }
    if (!pca_.one(selected_.channel,next)) { busFault(); return; }
    ticks_ = next; Serial.printf("Count %d\n",ticks_); return;
  }
  if (is("MARK",2) && !strcasecmp(args[1],"ZERO")) { selected_.zeroTicks = ticks_; }
  else if (is("MARK",3) && number(args[2],value) && !strcasecmp(args[1],"LOW") && value < 0) {
    selected_.lowTicks = ticks_; selected_.lowDeg = value;
  } else if (is("MARK",3) && number(args[2],value) && !strcasecmp(args[1],"HIGH") && value > 0) {
    selected_.highTicks = ticks_; selected_.highDeg = value;
  } else if (is("STORE",1)) {
    if (!validJoint(selected_,joint_%3)) { Serial.println("Check signed angles, pulse order and CAD limits."); return; }
    if (!pca_.off()) { busFault(); return; }
    draft_.joints[joint_] = selected_; show(joint_,selected_); joint_ = -1; return;
  } else { help(); return; }
  show(joint_,selected_);
}

void Robot::serial() {
  for (int i = 0; i < 32 && Serial.available(); ++i) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (overflow_) Serial.println("Command too long; discarded.");
      else { line_[length_] = 0; command(line_); }
      length_ = 0; overflow_ = false;
    } else if (length_ < sizeof(line_)-1) line_[length_++] = c;
    else overflow_ = true;
  }
}

void Robot::update() {
  bool updated = BP32.update();
  uint32_t now = millis();
  if (updated && !active) {
    for (auto candidate : candidates) {
      if (candidate && candidate->isConnected() && candidate->hasData() && candidate->isGamepad()) {
        active = candidate;
        connectionChanged = true;
        Serial.println("Gamepad connected. Centre both sticks, release L2, then hold L2.");
        break;
      }
    }
  }
  if (connectionChanged) { pad_.reset(); connectionChanged = false; }
  if (updated && active && active->isConnected() && active->hasData() && active->isGamepad())
    pad_.report(now,active->axisX(),active->axisY(),active->axisRX(),active->l2(),active->a(),active->b(),active->x(),active->y(),active->r1());
  serial();
  uint32_t sinceTick = now - lastTick_;
  if (busReady_ && !edit_ && imu_.ready() && !midImuPolled_ &&
      sinceTick >= static_cast<uint32_t>(ImuTickMs) && sinceTick < static_cast<uint32_t>(TickMs)) {
    imu_.poll(now, true);
    midImuPolled_ = true;
  }
  if (sinceTick < static_cast<uint32_t>(TickMs)) return;
  lastTick_ += static_cast<uint32_t>(TickMs);
  if (now - lastTick_ > 100u) lastTick_ = now;
  midImuPolled_ = false;
  if (busReady_ && !edit_ && imu_.ready()) imu_.poll(now, true);
  Command cmd = pad_.take(now);
  if (!jumpReady_) cmd.jumpPressed = false;
  if (!danceReady_) cmd.dance = false;
  if (!recoveryReady_) {
    cmd.recover = false;
    motion_.queueRecovery(RecoveryKind::None);
  }
  ImuState imu = imu_.state();
  motion_.setCapabilities(levelReady_, gallopReady_, danceReady_);
  if (!drive_ || !motion_.tick(cmd,now,imu)) return;
  uint16_t ticks[16];
  if (!makeFrame(profile_,motion_.target(),ticks)) {
    // Preserve the last complete pose while the operator supports the chassis.
    drive_ = false; usable_ = false;
    Serial.println("Pose outside calibration. Last frame held. Support chassis, OFF, inspect calibration.");
    return;
  }
  if (!pca_.send(ticks)) busFault();
}
}  // namespace r4
