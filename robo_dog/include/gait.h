#ifndef GAIT_H
#define GAIT_H

#include "posture.h"
#include "leg_kinematics.h"

// ─────────────────────────────────────────────
//  Gait parameters
// ─────────────────────────────────────────────
#define GAIT_LIFT_Y -80.0f
#define GAIT_FLOOR_Y -140.0f
#define GAIT_STEP_X 60.0f // walking forward step size
#define GAIT_STEPS 40
#define GAIT_DELAY_MS 1
#define RL_LIFT_BOOST 25 // extra mm lift for RL — tune as needed

#define ROTATE_HAB_DEG 20 // HAB sweep — tune up for more rotation

bool isCrouching = false;

int savedFR_hp, savedFR_knee;
int savedRR_hp, savedRR_knee;
int savedFL_hp, savedFL_knee;
int savedRL_hp, savedRL_knee;

void setCrouch(bool on)
{
    if (on && !isCrouching)
    {
        // Save current homeAngle before overwriting
        savedFR_hp = FR.hp.homeAngle;
        savedFR_knee = FR.knee.homeAngle;
        savedRR_hp = RR.hp.homeAngle;
        savedRR_knee = RR.knee.homeAngle;
        savedFL_hp = FL.hp.homeAngle;
        savedFL_knee = FL.knee.homeAngle;
        savedRL_hp = RL.hp.homeAngle;
        savedRL_knee = RL.knee.homeAngle;

        // Apply crouch offsets directly to homeAngle
        FR.knee.homeAngle = savedFR_knee + 22;
        RR.knee.homeAngle = savedRR_knee - 2;
        FL.knee.homeAngle = savedFL_knee - 28;
        RL.knee.homeAngle = savedRL_knee - 30;

        FR.hp.homeAngle = savedFR_hp - 18;
        RR.hp.homeAngle = savedRR_hp - 34;
        FL.hp.homeAngle = savedFL_hp + 19;
        RL.hp.homeAngle = savedRL_hp + 35;

        isCrouching = true;
    }
    else if (!on && isCrouching)
    {
        // Restore exact original values
        FR.hp.homeAngle = savedFR_hp;
        FR.knee.homeAngle = savedFR_knee;
        RR.hp.homeAngle = savedRR_hp;
        RR.knee.homeAngle = savedRR_knee;
        FL.hp.homeAngle = savedFL_hp;
        FL.knee.homeAngle = savedFL_knee;
        RL.hp.homeAngle = savedRL_hp;
        RL.knee.homeAngle = savedRL_knee;

        isCrouching = false;
    }

    // Physically move legs to new home position immediately
    setJoint(FR.hp, FR.hp.homeAngle);
    setJoint(FR.knee, FR.knee.homeAngle);
    setJoint(RR.hp, RR.hp.homeAngle);
    setJoint(RR.knee, RR.knee.homeAngle);
    setJoint(FL.hp, FL.hp.homeAngle);
    setJoint(FL.knee, FL.knee.homeAngle);
    setJoint(RL.hp, RL.hp.homeAngle);
    setJoint(RL.knee, RL.knee.homeAngle);
}

// ─────────────────────────────────────────────
//  moveFourLegs()
//  Moves all 4 legs simultaneously in one loop.
// ─────────────────────────────────────────────
void moveFourLegs(
    Leg &legA, bool rightA, float startXA, float startYA, float endXA, float endYA,
    Leg &legB, bool rightB, float startXB, float startYB, float endXB, float endYB,
    Leg &legC, bool rightC, float startXC, float startYC, float endXC, float endYC,
    Leg &legD, bool rightD, float startXD, float startYD, float endXD, float endYD)
{
    for (int i = 1; i <= GAIT_STEPS; i++)
    {
        float t = (float)i / (float)GAIT_STEPS;

        setLegIK(legA, startXA + t * (endXA - startXA), startYA + t * (endYA - startYA), rightA);
        setLegIK(legB, startXB + t * (endXB - startXB), startYB + t * (endYB - startYB), rightB);
        setLegIK(legC, startXC + t * (endXC - startXC), startYC + t * (endYC - startYC), rightC);
        setLegIK(legD, startXD + t * (endXD - startXD), startYD + t * (endYD - startYD), rightD);

        delay(GAIT_DELAY_MS);
    }
}

// ─────────────────────────────────────────────
//  trotStep()
//  Diagonal trot: FR+RL swing together, FL+RR swing together.
// ─────────────────────────────────────────────
void trotStep()
{
    computeNeutralIK();

    float half = GAIT_STEP_X / 2.0f;

    // ── Phase A1 — FR+RL lift, FL+RR push first half ──
    moveFourLegs(
        FR, true, 0.0f, GAIT_FLOOR_Y, 0.0f, GAIT_LIFT_Y,                  // FR lifts up
        RL, false, 0.0f, GAIT_FLOOR_Y, 0.0f, GAIT_LIFT_Y - RL_LIFT_BOOST, // RL lifts up
        FL, false, GAIT_STEP_X, GAIT_FLOOR_Y, half, GAIT_FLOOR_Y,         // FL slides back
        RR, true, GAIT_STEP_X, GAIT_FLOOR_Y, half, GAIT_FLOOR_Y           // RR slides back
    );

    // ── Phase A2 — FR+RL swing forward+lower, FL+RR push second half ──
    moveFourLegs(
        FR, true, 0.0f, GAIT_LIFT_Y, GAIT_STEP_X, GAIT_FLOOR_Y,  // FR forward + down
        RL, false, 0.0f, GAIT_LIFT_Y, GAIT_STEP_X, GAIT_FLOOR_Y, // RL forward + down
        FL, false, half, GAIT_FLOOR_Y, 0.0f, GAIT_FLOOR_Y,       // FL slides rest
        RR, true, half, GAIT_FLOOR_Y, 0.0f, GAIT_FLOOR_Y         // RR slides rest
    );

    // ── Phase B1 — FL+RR lift, FR+RL push first half ──
    moveFourLegs(
        FL, false, 0.0f, GAIT_FLOOR_Y, 0.0f, GAIT_LIFT_Y,        // FL lifts up
        RR, true, 0.0f, GAIT_FLOOR_Y, 0.0f, GAIT_LIFT_Y,         // RR lifts up
        FR, true, GAIT_STEP_X, GAIT_FLOOR_Y, half, GAIT_FLOOR_Y, // FR slides back
        RL, false, GAIT_STEP_X, GAIT_FLOOR_Y, half, GAIT_FLOOR_Y // RL slides back
    );

    // ── Phase B2 — FL+RR swing forward+lower, FR+RL push second half ──
    moveFourLegs(
        FL, false, 0.0f, GAIT_LIFT_Y, GAIT_STEP_X, GAIT_FLOOR_Y, // FL forward + down
        RR, true, 0.0f, GAIT_LIFT_Y, GAIT_STEP_X, GAIT_FLOOR_Y,  // RR forward + down
        FR, true, half, GAIT_FLOOR_Y, 0.0f, GAIT_FLOOR_Y,        // FR slides rest
        RL, false, half, GAIT_FLOOR_Y, 0.0f, GAIT_FLOOR_Y        // RL slides rest
    );
}

// ─────────────────────────────────────────────
//  rotateStep()
//  Spin in place. dir=1 → rotate LEFT, dir=-1 → rotate RIGHT
//  All 4 legs sweep HAB the same signed direction during ground phase.
// ─────────────────────────────────────────────
void rotateStep(int dir)
{
    computeNeutralIK();

    int habDeg = ROTATE_HAB_DEG * dir;

    // ── Phase A1 — FR+RL lift + reposition HAB to home in air
    //              FL+RR on ground: HAB sweeps ──
    for (int i = 1; i <= GAIT_STEPS; i++)
    {
        float t = (float)i / (float)GAIT_STEPS;

        setLegIK(FR, 0.0f, GAIT_FLOOR_Y + t * (GAIT_LIFT_Y - GAIT_FLOOR_Y), true);
        setJoint(FR.hab, FR.hab.currentAngle + (int)(t * (FR.hab.homeAngle - FR.hab.currentAngle)));

        setLegIK(RL, 0.0f, GAIT_FLOOR_Y + t * (GAIT_LIFT_Y - GAIT_FLOOR_Y), false);
        setJoint(RL.hab, RL.hab.currentAngle + (int)(t * (RL.hab.homeAngle - RL.hab.currentAngle)));

        // FL+RR on ground — same signed HAB sweep
        setJoint(FL.hab, FL.hab.homeAngle + (int)(t * habDeg));
        setJoint(RR.hab, RR.hab.homeAngle + (int)(t * habDeg));

        delay(GAIT_DELAY_MS);
    }

    // ── Phase A2 — FR+RL land at neutral, FL+RR hold ──
    for (int i = 1; i <= GAIT_STEPS; i++)
    {
        float t = (float)i / (float)GAIT_STEPS;

        setLegIK(FR, 0.0f, GAIT_LIFT_Y + t * (GAIT_FLOOR_Y - GAIT_LIFT_Y), true);
        setLegIK(RL, 0.0f, GAIT_LIFT_Y + t * (GAIT_FLOOR_Y - GAIT_LIFT_Y), false);

        delay(GAIT_DELAY_MS);
    }

    // ── Phase B1 — FL+RR lift + reposition HAB to home in air
    //              FR+RL on ground: HAB sweeps ──
    for (int i = 1; i <= GAIT_STEPS; i++)
    {
        float t = (float)i / (float)GAIT_STEPS;

        setLegIK(FL, 0.0f, GAIT_FLOOR_Y + t * (GAIT_LIFT_Y - GAIT_FLOOR_Y), false);
        setJoint(FL.hab, FL.hab.currentAngle + (int)(t * (FL.hab.homeAngle - FL.hab.currentAngle)));

        setLegIK(RR, 0.0f, GAIT_FLOOR_Y + t * (GAIT_LIFT_Y - GAIT_FLOOR_Y), true);
        setJoint(RR.hab, RR.hab.currentAngle + (int)(t * (RR.hab.homeAngle - RR.hab.currentAngle)));

        // FR+RL on ground — same signed HAB sweep
        setJoint(FR.hab, FR.hab.homeAngle + (int)(t * habDeg));
        setJoint(RL.hab, RL.hab.homeAngle + (int)(t * habDeg));

        delay(GAIT_DELAY_MS);
    }

    // ── Phase B2 — FL+RR land at neutral, FR+RL hold ──
    for (int i = 1; i <= GAIT_STEPS; i++)
    {
        float t = (float)i / (float)GAIT_STEPS;

        setLegIK(FL, 0.0f, GAIT_LIFT_Y + t * (GAIT_FLOOR_Y - GAIT_LIFT_Y), false);
        setLegIK(RR, 0.0f, GAIT_LIFT_Y + t * (GAIT_FLOOR_Y - GAIT_LIFT_Y), true);

        delay(GAIT_DELAY_MS);
    }
}

#endif