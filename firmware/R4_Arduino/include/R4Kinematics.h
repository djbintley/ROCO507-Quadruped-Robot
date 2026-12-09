#pragma once
#include "R4Motion.h"

namespace r4 {
constexpr float Diagonal = .70710678119f;
constexpr float MountX[] = {Diagonal, Diagonal, -Diagonal, -Diagonal};
constexpr float MountY[] = {Diagonal, -Diagonal, Diagonal, -Diagonal};
// Foot displacement in metres from the nominal stance, in body coordinates.
void legTarget(Pose& pose, int leg, float forward, float left, float lift);
}
