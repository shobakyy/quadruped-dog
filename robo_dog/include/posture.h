#ifndef POSTURE_H
#define POSTURE_H

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVOMIN 100
#define SERVOMAX 500
#define PWM_FREQ 50

// Structs

struct Joint
{
    uint8_t channel;
    int minAngle;
    int maxAngle;
    int homeAngle;
    int currentAngle;
};

struct Leg
{
    Joint hab;
    Joint hp;
    Joint knee;
};

// Leg definitions
// { channel, min, max, home, current }

Leg FR = {
    {2, 20, 120, 87, 87},
    {0, 30, 140, 70, 70},
    {1, 40, 150, 65, 65}};

Leg RR = {
    {10, 60, 160, 96, 96},
    {8, 30, 140, 75, 75},
    {9, 40, 150, 71, 71}};

Leg FL = {
    {14, 60, 160, 81, 81},
    {12, 40, 150, 85, 85},
    {13, 30, 140, 90, 90}};

Leg RL = {
    {6, 20, 120, 80, 80},
    {4, 40, 150, 90, 90},
    {5, 30, 140, 100, 100}};

// Core functions

int angleToPulse(int angle)
{
    return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

void setServo(uint8_t channel, int angle, int minAngle, int maxAngle)
{
    angle = constrain(angle, minAngle, maxAngle);
    pwm.setPWM(channel, 0, angleToPulse(angle));
}

void setJoint(Joint &j, int angle)
{
    angle = constrain(angle, j.minAngle, j.maxAngle);

    setServo(
        j.channel,
        angle,
        j.minAngle,
        j.maxAngle);

    j.currentAngle = angle;
}

// Init

void postureInit()
{
    Wire.begin(21, 22);

    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(PWM_FREQ);

    delay(10);
}

// standPosture

void standPosture()
{
    setJoint(FR.hab, FR.hab.homeAngle);
    setJoint(FR.hp, FR.hp.homeAngle);
    setJoint(FR.knee, FR.knee.homeAngle);

    setJoint(RR.hab, RR.hab.homeAngle);
    setJoint(RR.hp, RR.hp.homeAngle);
    setJoint(RR.knee, RR.knee.homeAngle);

    setJoint(FL.hab, FL.hab.homeAngle);
    setJoint(FL.hp, FL.hp.homeAngle);
    setJoint(FL.knee, FL.knee.homeAngle);

    setJoint(RL.hab, RL.hab.homeAngle);
    setJoint(RL.hp, RL.hp.homeAngle);
    setJoint(RL.knee, RL.knee.homeAngle);
}

#endif