#include <Arduino.h>
#include "posture.h"
#include "leg_kinematics.h"
#include "gait.h"
#include "calibration.h"

void setup()
{
  postureInit();
  standPosture();
  calibrationInit();
}

void loop()
{
  calibrationLoop();
}