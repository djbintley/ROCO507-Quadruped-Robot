// R4: hold L2 to drive, tap Circle to cycle crawl/trot/gallop/level, X to wave, R1 to dance, hold Square to jump.
// The R4 motion controller is in src/R4Motion.cpp.
#ifdef QUADRUPED_R2
#include "include/Robot.h"
Robot robot;
#else
#include "include/R4Robot.h"
r4::Robot robot;
#endif

void setup() {
  Serial.begin(115200);
#ifndef QUADRUPED_R2
  Serial.println("R4 motion: L2 drive, Circle crawl/trot/gallop/level, X wave, R1 dance, hold Square to jump.");
#endif
  robot.begin();
}

void loop() {
  robot.update();
}
