#include "../include/R4Kinematics.h"
#include <math.h>

namespace r4 {
// Solve in the yaw-axis frame. +X is forward, +Y is left. The normal stance
// uses the positive-knee branch of the two equal-length links.
void legTarget(Pose& pose, int leg, float forward, float left, float lift) {
  constexpr float Rad = 3.14159265359f/180;
  constexpr float Link = .130f, Offset = .065f, Drop = .042f;
  const float radius = Offset - Link*(sinf(-27*Rad) + sinf(18*Rad));
  const float standZ = -Drop - Link*(cosf(-27*Rad) + cosf(18*Rad));
  float x = radius*MountX[leg] + forward, y = radius*MountY[leg] + left;
  float reach = hypotf(x,y) - Offset, down = -(standZ + lift) - Drop;
  float cosine = (reach*reach + down*down)/(2*Link*Link) - 1;
  float knee = acosf(fmaxf(-1, fminf(1, cosine)));
  float yaw = atan2f(MountX[leg]*y - MountY[leg]*x, MountX[leg]*x + MountY[leg]*y);
  float* joint = &pose.deg[3*leg];
  joint[0] = yaw/Rad;
  joint[1] = (atan2f(-reach,down) - knee/2)/Rad;
  joint[2] = knee/Rad;
}
}
