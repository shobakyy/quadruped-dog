#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <WiFi.h>
#include <WebServer.h>
#include "posture.h"
#include "gait.h"

const char *AP_SSID = "RoboDog";
const char *AP_PASS = "12345678";

WebServer server(80);

volatile bool gaitRunning = false;
volatile bool rotateLeft = false;
volatile bool rotateRight = false;

struct ServoEntry
{
  const char *legName;
  const char *jointName;
  Joint *joint;
};

ServoEntry servoTable[] = {
    {"FR", "HAB", &FR.hab},
    {"FR", "HP", &FR.hp},
    {"FR", "KNEE", &FR.knee},
    {"RR", "HAB", &RR.hab},
    {"RR", "HP", &RR.hp},
    {"RR", "KNEE", &RR.knee},
    {"FL", "HAB", &FL.hab},
    {"FL", "HP", &FL.hp},
    {"FL", "KNEE", &FL.knee},
    {"RL", "HAB", &RL.hab},
    {"RL", "HP", &RL.hp},
    {"RL", "KNEE", &RL.knee},
};
const int SERVO_COUNT = 12;

#define HI_STEP_DELAY_MS 20
#define RESET_STEP_DELAY_MS 10

void moveThreeJoints(Joint &jA, int toA, Joint &jB, int toB, Joint &jC, int toC, int delayMs)
{
  int fromA = jA.currentAngle, fromB = jB.currentAngle, fromC = jC.currentAngle;
  int steps = max(max(abs(toA - fromA), abs(toB - fromB)), abs(toC - fromC));
  if (steps == 0)
    return;
  for (int i = 1; i <= steps; i++)
  {
    float t = (float)i / (float)steps;
    setJoint(jA, fromA + (int)(t * (toA - fromA)));
    setJoint(jB, fromB + (int)(t * (toB - fromB)));
    setJoint(jC, fromC + (int)(t * (toC - fromC)));
    delay(delayMs);
  }
}

void doHiPose()
{
  gaitRunning = false;
  moveThreeJoints(RR.hab, 96, RR.hp, 103, RR.knee, 133, HI_STEP_DELAY_MS);
  delay(200);
  moveThreeJoints(RL.hab, 80, RL.hp, 62, RL.knee, 30, HI_STEP_DELAY_MS);
  delay(200);
  moveThreeJoints(FR.hab, 20, FR.hp, 140, FR.knee, 100, HI_STEP_DELAY_MS);
}

void handleRoot()
{
  String html = R"rawhtml(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RoboDog</title>
<style>
  body { font-family: Arial, sans-serif; background:#1a1a1a; color:#fff; margin:0; padding:10px; }
  h1   { text-align:center; color:#00e5ff; margin-bottom:5px; }
  .leg { background:#2a2a2a; border-radius:10px; padding:12px; margin-bottom:12px; }
  .leg h2 { margin:0 0 10px 0; color:#ffaa00; font-size:1.1em; }
  .row { display:flex; align-items:center; margin-bottom:8px; gap:8px; }
  .label { width:50px; font-size:0.85em; color:#aaa; }
  input[type=range] { flex:1; accent-color:#00e5ff; }
  .val  { width:35px; text-align:right; font-size:0.85em; }
  .btns { display:flex; gap:10px; margin:16px 0; }
  .btn  { flex:1; padding:14px; border:none; border-radius:8px; font-size:1.1em; font-weight:bold; cursor:pointer; }
  .move { background:#00c853; color:#000; }
  .stop { background:#d50000; color:#fff; }
  .reset{ background:#555;    color:#fff; font-size:0.95em; }
  .hi   { background:#aa00ff; color:#fff; }
  .rotl { background:#0077ff; color:#fff; }
  .rotr { background:#ff6600; color:#fff; }
  .crouch  { background:#ffd600; color:#000; }
  .uncrouch{ background:#37474f; color:#fff; }
  .status { text-align:center; font-size:0.9em; color:#888; margin-top:8px; }
</style>
</head>
<body>
<h1>&#x1F436; RoboDog</h1>

<div class="btns">
  <button class="btn move" onclick="sendCmd('/move')">&#9654; MOVE</button>
  <button class="btn stop" onclick="sendCmd('/stop')">&#9646;&#9646; STOP</button>
</div>
<div class="btns">
  <button class="btn rotl"
    onmousedown="sendCmd('/rotateleft')"  onmouseup="sendCmd('/rotatestop')"
    ontouchstart="sendCmd('/rotateleft')" ontouchend="sendCmd('/rotatestop')">
    &#8634; ROT LEFT
  </button>
  <button class="btn rotr"
    onmousedown="sendCmd('/rotateright')"  onmouseup="sendCmd('/rotatestop')"
    ontouchstart="sendCmd('/rotateright')" ontouchend="sendCmd('/rotatestop')">
    &#8635; ROT RIGHT
  </button>
</div>
<div class="btns">
  <button class="btn crouch"   onclick="sendCmd('/crouch')">&#11015; Crouch</button>
  <button class="btn uncrouch" onclick="sendCmd('/uncrouch')">&#11014; Stand Tall</button>
</div>
<div class="btns">
  <button class="btn reset" onclick="sendCmd('/reset')">&#8635; Reset to Stand</button>
  <button class="btn hi"    onclick="sendCmd('/hi')">&#x1F43E; HI</button>
</div>
<div class="status" id="status">Ready</div>

)rawhtml";

  const char *legs[] = {"FR", "RR", "FL", "RL"};
  for (int l = 0; l < 4; l++)
  {
    html += "<div class='leg'><h2>" + String(legs[l]) + "</h2>";
    for (int i = 0; i < SERVO_COUNT; i++)
    {
      if (strcmp(servoTable[i].legName, legs[l]) != 0)
        continue;
      Joint *j = servoTable[i].joint;
      html += "<div class='row'>";
      html += "<span class='label'>" + String(servoTable[i].jointName) + "</span>";
      html += "<input type='range' min='" + String(j->minAngle) +
              "' max='" + String(j->maxAngle) +
              "' value='" + String(j->homeAngle) +
              "' oninput=\"this.nextElementSibling.textContent=this.value;setServo(" +
              String(i) + ",this.value)\">";
      html += "<span class='val'>" + String(j->homeAngle) + "</span>";
      html += "</div>";
    }
    html += "</div>";
  }

  html += R"rawhtml(
<script>
function setServo(id, angle) {
  fetch('/set?id=' + id + '&angle=' + angle);
}
function sendCmd(path) {
  fetch(path).then(r => r.text()).then(t => {
    document.getElementById('status').textContent = t;
  });
}
</script>
</body></html>
)rawhtml";

  server.send(200, "text/html", html);
}

void handleSet()
{
  if (!server.hasArg("id") || !server.hasArg("angle"))
  {
    server.send(400, "text/plain", "Missing args");
    return;
  }
  int id = server.arg("id").toInt();
  int angle = server.arg("angle").toInt();
  if (id < 0 || id >= SERVO_COUNT)
  {
    server.send(400, "text/plain", "Bad id");
    return;
  }
  Joint *j = servoTable[id].joint;
  angle = constrain(angle, j->minAngle, j->maxAngle);
  j->homeAngle = angle;
  setJoint(*j, angle);
  server.send(200, "text/plain", "OK");
}

void handleReset()
{
  gaitRunning = false;
  moveThreeJoints(FR.hab, 87, FR.hp, 70, FR.knee, 65, RESET_STEP_DELAY_MS);
  delay(150);
  moveThreeJoints(RR.hab, 96, RR.hp, 75, RR.knee, 71, RESET_STEP_DELAY_MS);
  delay(150);
  moveThreeJoints(FL.hab, 81, FL.hp, 85, FL.knee, 90, RESET_STEP_DELAY_MS);
  delay(150);
  moveThreeJoints(RL.hab, 80, RL.hp, 90, RL.knee, 100, RESET_STEP_DELAY_MS);

  FR.hab.homeAngle = 87;
  FR.hp.homeAngle = 70;
  FR.knee.homeAngle = 65;
  RR.hab.homeAngle = 96;
  RR.hp.homeAngle = 75;
  RR.knee.homeAngle = 71;
  FL.hab.homeAngle = 81;
  FL.hp.homeAngle = 85;
  FL.knee.homeAngle = 90;
  RL.hab.homeAngle = 80;
  RL.hp.homeAngle = 95;
  RL.knee.homeAngle = 100;

  server.send(200, "text/plain", "Back to stand");
}

void handleMove()
{
  gaitRunning = true;
  server.send(200, "text/plain", "Moving...");
}
void handleStop()
{
  gaitRunning = false;
  standPosture();
  server.send(200, "text/plain", "Stopped");
}

void handleRotateLeft()
{
  gaitRunning = false;
  rotateLeft = true;
  rotateRight = false;
  server.send(200, "text/plain", "Rotating left");
}
void handleRotateRight()
{
  gaitRunning = false;
  rotateRight = true;
  rotateLeft = false;
  server.send(200, "text/plain", "Rotating right");
}
void handleRotateStop()
{
  rotateLeft = false;
  rotateRight = false;
  standPosture();
  server.send(200, "text/plain", "Stopped");
}

void handleCrouch()
{
  setCrouch(true);
  server.send(200, "text/plain", "Crouch mode on");
}
void handleUncrouch()
{
  setCrouch(false);
  server.send(200, "text/plain", "Crouch mode off");
}

void handleHi()
{
  doHiPose();
  server.send(200, "text/plain", "Hi! \xF0\x9F\x90\xBE");
}

void calibrationInit()
{
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/set", handleSet);
  server.on("/reset", handleReset);
  server.on("/move", handleMove);
  server.on("/stop", handleStop);
  server.on("/rotateleft", handleRotateLeft);
  server.on("/rotateright", handleRotateRight);
  server.on("/rotatestop", handleRotateStop);
  server.on("/crouch", handleCrouch);
  server.on("/uncrouch", handleUncrouch);
  server.on("/hi", handleHi);
  server.begin();
}

void calibrationLoop()
{
  server.handleClient();
  if (gaitRunning)
    trotStep();
  if (rotateLeft)
    rotateStep(-1);
  if (rotateRight)
    rotateStep(1);
}

#endif