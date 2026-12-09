#pragma once

#include "R4Motion.h"

namespace r4 {
constexpr uint16_t CentreTicks = 351, MinBenchTicks = 198, MaxBenchTicks = 499;
constexpr uint16_t OffTicks = 4096;
struct Joint {
  int16_t channel = -1;
  int16_t lowTicks = 0, zeroTicks = 0, highTicks = 0;
  float lowDeg = 0, highDeg = 0;
};
struct Profile { Joint joints[JointCount]; };
struct SavedProfile {
  uint32_t version;
  Profile profile;
  uint32_t checksum;
};
bool validJoint(const Joint& joint, int axis);
bool validProfile(const Profile& profile);
SavedProfile encode(const Profile& profile);
bool decode(const SavedProfile& saved, Profile& out);
bool makeFrame(const Profile& profile, const Pose& pose, uint16_t (&ticks)[16]);
}  // namespace r4
