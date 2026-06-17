#ifndef LEG_KINEMATICS_H
#define LEG_KINEMATICS_H

#include <math.h>
#include "posture.h"

// ─────────────────────────────────────────────
//  Leg geometry (mm)
// ─────────────────────────────────────────────
#define THIGH_LEN 100.0f
#define SHIN_LEN 100.0f

// ─────────────────────────────────────────────
//  Neutral foot position used as IK origin
//  x=0   : foot directly below hip (no forward/back)
//  y=-140: slightly less than full extension for safe standing
// ─────────────────────────────────────────────
#define NEUTRAL_X 0.0f
#define NEUTRAL_Y -140.0f

// ─────────────────────────────────────────────
//  IK result (hip pitch + knee in degrees)
// ─────────────────────────────────────────────
struct IKResult
{
    float hipAngle;  // degrees, relative to vertical
    float kneeAngle; // degrees, joint bend
    bool valid;      // false if target is unreachable
};

// ─────────────────────────────────────────────
//  solveIK()
//  x : forward(+) / backward(-) mm from hip
//  y : downward(-) mm from hip  (always negative for floor)
//
//  Returns angles in the "right-side" convention:
//    hipAngle  : increasing = forward
//    kneeAngle : increasing = foot up (knee bends)
//  Left-side correction is applied in setLegIK()
// ─────────────────────────────────────────────
IKResult solveIK(float x, float y)
{
    IKResult result = {0, 0, false};

    float L2 = x * x + y * y;
    float L = sqrtf(L2);

    // Reachability check
    float maxReach = THIGH_LEN + SHIN_LEN - 1.0f;
    float minReach = fabsf(THIGH_LEN - SHIN_LEN) + 1.0f;
    if (L > maxReach || L < minReach)
        return result;

    // Knee angle (law of cosines)
    float cosKnee = (L2 - THIGH_LEN * THIGH_LEN - SHIN_LEN * SHIN_LEN) / (2.0f * THIGH_LEN * SHIN_LEN);
    cosKnee = constrain(cosKnee, -1.0f, 1.0f);
    float kneeRad = acosf(cosKnee); // 0 = fully straight, PI = fully bent

    // Hip angle (angle of leg vector + correction for thigh triangle)
    float alpha = atan2f(x, -y);
    float cosAlpha2 = (THIGH_LEN * THIGH_LEN + L2 - SHIN_LEN * SHIN_LEN) / (2.0f * THIGH_LEN * L);
    cosAlpha2 = constrain(cosAlpha2, -1.0f, 1.0f);
    float beta = acosf(cosAlpha2);

    float hipRad = alpha + beta;

    result.hipAngle = hipRad * 180.0f / M_PI;
    result.kneeAngle = kneeRad * 180.0f / M_PI;
    result.valid = true;

    return result;
}

// ─────────────────────────────────────────────
//  Precompute IK at neutral so we can delta from it
// ─────────────────────────────────────────────
IKResult neutralIK;
bool neutralIKReady = false;

void computeNeutralIK()
{
    neutralIK = solveIK(NEUTRAL_X, NEUTRAL_Y);
    neutralIKReady = true;
}

// ─────────────────────────────────────────────
//  setLegIK()
//  Applies IK result to a leg's hp + knee joints.
//  rightSide=true  : FR or RR
//  rightSide=false : FL or RL
//
//  The delta from neutral IK is added to homeAngle,
//  so the robot starts from its calibrated stand pose.
//  Direction flip for left side is handled here.
// ─────────────────────────────────────────────
void setLegIK(Leg &leg, float x, float y, bool rightSide)
{
    if (!neutralIKReady)
        computeNeutralIK();

    IKResult ik = solveIK(x, y);
    if (!ik.valid)
        return;

    float dHip = ik.hipAngle - neutralIK.hipAngle;
    float dKnee = ik.kneeAngle - neutralIK.kneeAngle;

    int hipTarget, kneeTarget;

    if (rightSide)
    {
        hipTarget = leg.hp.homeAngle + (int)dHip;
        kneeTarget = leg.knee.homeAngle + (int)dKnee;
    }
    else
    {
        hipTarget = leg.hp.homeAngle - (int)dHip;
        kneeTarget = leg.knee.homeAngle - (int)dKnee;
    }

    setJoint(leg.hp, hipTarget);
    setJoint(leg.knee, kneeTarget);
}

#endif