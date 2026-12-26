#include "../include/R4Kinematics.h"
#include <math.h>

namespace r4 {
// Solve in the yaw-axis frame. +X is forward, +Y is left. The normal stance
// uses the positive-knee branch of the two equal-length links.
void legTarget(Pose& pose, int leg, float forward, float left, float lift) {
  constexpr float Rad = 3.14159265359f/180.0f;
  constexpr float Link = 0.130f, Offset = 0.065f, Drop = 0.042f;
  // Precomputed from standing pose (-29.5 deg hip pitch, +43 deg knee -> +13.5 deg shin).
  constexpr float StandRadius = 0.098667166f;
  constexpr float StandZ = -0.281554330f;
  float x = StandRadius*MountX[leg] + forward, y = StandRadius*MountY[leg] + left;
  float xyNorm = hypotf(x, y);
  float reach = xyNorm - Offset, down = -(StandZ + lift) - Drop;
  float cosine = (reach*reach + down*down)/(2*Link*Link) - 1.0f;
  float knee = acosf(fmaxf(-1.0f, fminf(1.0f, cosine)));
  float yaw = xyNorm > 1e-4f
      ? atan2f(MountX[leg]*y - MountY[leg]*x, MountX[leg]*x + MountY[leg]*y)
      : 0.0f;
  float* joint = &pose.deg[3*leg];
  joint[0] = yaw/Rad;
  joint[1] = (atan2f(-reach, down) - knee/2.0f)/Rad;
  joint[2] = knee/Rad;
}
}
