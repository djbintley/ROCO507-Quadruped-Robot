#include "../include/R4Servo.h"
#include <math.h>
#include <stddef.h>

namespace r4 {
namespace {
bool bench(int tick) { return tick >= MinBenchTicks && tick <= MaxBenchTicks; }

uint32_t checksum(const SavedProfile& saved) {
  const auto* bytes = reinterpret_cast<const unsigned char*>(&saved);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < offsetof(SavedProfile,checksum); ++i)
    hash = (hash ^ bytes[i])*16777619u;
  return hash;
}
}  // namespace

bool validJoint(const Joint& j, int axis) {
  float cad = axis == 0 ? 80.f : 90.f;
  return j.channel >= 0 && j.channel < 16 && j.lowDeg >= -cad && j.lowDeg < 0 &&
         j.highDeg > 0 && j.highDeg <= cad && bench(j.lowTicks) && bench(j.zeroTicks) &&
         bench(j.highTicks) && (j.lowTicks-j.zeroTicks)*(j.highTicks-j.zeroTicks) < 0;
}

bool validProfile(const Profile& profile) {
  uint16_t used = 0;
  for (int i = 0; i < JointCount; ++i) {
    const Joint& j = profile.joints[i];
    if (!validJoint(j,i%3) || (used & (1u << j.channel))) return false;
    used |= 1u << j.channel;
  }
  return true;
}

SavedProfile encode(const Profile& profile) {
  SavedProfile s{1,profile,0};
  s.checksum = checksum(s);
  return s;
}
bool decode(const SavedProfile& saved, Profile& out) {
  if (saved.version != 1 || checksum(saved) != saved.checksum || !validProfile(saved.profile))
    return false;
  out = saved.profile;
  return true;
}

bool makeFrame(const Profile& profile, const Pose& pose, uint16_t (&ticks)[16]) {
  if (!validProfile(profile)) return false;
  for (auto& tick : ticks) tick = OffTicks;
  for (int i = 0; i < JointCount; ++i) {
    float angle = pose.deg[i];
    const Joint& j = profile.joints[i];
    if (!isfinite(angle) || angle < j.lowDeg || angle > j.highDeg) return false;
    float slope = angle < 0 ? (j.lowTicks-j.zeroTicks)/j.lowDeg : (j.highTicks-j.zeroTicks)/j.highDeg;
    ticks[j.channel] = lroundf(j.zeroTicks + angle*slope);
  }
  return true;
}
}  // namespace r4
