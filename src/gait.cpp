#include "gait.h"
#include <cmath>

GaitController::GaitController() {}

void GaitController::setMode(LocoMode m) { mode = m; }

const char *GaitController::modeName() const {
  switch (mode) {
  case LocoMode::IDLE:
    return "IDLE";
  case LocoMode::WALK_FWD:
    return "WALK FORWARD";
  case LocoMode::WALK_BWD:
    return "WALK BACKWARD";
  case LocoMode::ROT_LEFT:
    return "ROTATE LEFT";
  case LocoMode::ROT_RIGHT:
    return "ROTATE RIGHT";
  }
  return "";
}

// Tripod groups:
//   A (phase offset 0.0): FL=0, MR=3, RL=4
//   B (phase offset 0.5): FR=1, ML=2, RR=5
float GaitController::legOffset(int i) const {
  return (i == 0 || i == 3 || i == 4) ? 0.0f : 0.5f;
}

glm::vec3 GaitController::swingArc(const glm::vec3 &lo, const glm::vec3 &td,
                                   float t, float h) {
  float st = smoothStep(t);
  float lift = h * sinf(t * PI); // sinusoidal Y arc
  return glm::vec3(lerpf(lo.x, td.x, st), lerpf(lo.y, td.y, st) + lift,
                   lerpf(lo.z, td.z, st));
}

glm::vec3 GaitController::strideVec(const Hexapod &robot, int i) const {
  float cy = cosf(robot.yaw), sy = sinf(robot.yaw);

  switch (mode) {
  case LocoMode::IDLE:
    return glm::vec3(0.f);

  case LocoMode::WALK_FWD:
    // Forward in body frame is +X, rotated by yaw
    return glm::vec3(cy, 0.f, sy) * p.strideLen;

  case LocoMode::WALK_BWD:
    return glm::vec3(-cy, 0.f, -sy) * p.strideLen;

  case LocoMode::ROT_LEFT:
  case LocoMode::ROT_RIGHT: {
    // Tangential stride: each foot moves perpendicular to its radial direction
    glm::vec3 restW = robot.restFootWorld(i);
    glm::vec3 bc = glm::vec3(robot.pos.x, 0.f, robot.pos.z);
    glm::vec3 rad = restW - bc;
    rad.y = 0.f;
    float radius = glm::length(rad);
    if (radius < 0.01f)
      return glm::vec3(0.f);
    // CCW tangent for rotate-left, CW for rotate-right
    glm::vec3 tang = (mode == LocoMode::ROT_LEFT)
                         ? glm::normalize(glm::vec3(-rad.z, 0.f, rad.x))
                         : glm::normalize(glm::vec3(rad.z, 0.f, -rad.x));
    float arcLen = radius * degToRad(12.f); // ~12° rotation per step
    return tang * arcLen;
  }
  }
  return glm::vec3(0.f);
}

glm::vec3 GaitController::computeTarget(const Hexapod &robot, int i,
                                        float legPhase) {
  glm::vec3 rest = robot.restFootWorld(i);
  glm::vec3 sv = strideVec(robot, i);

  constexpr float swingDuty = 0.5f; // tripod: 50% swing / 50% stance

  glm::vec3 liftOff = rest - sv * 0.5f;
  glm::vec3 touchDown = rest + sv * 0.5f;
  liftOff.y = 0.f; // feet always on ground at Y=0 at start/end
  touchDown.y = 0.f;

  if (legPhase < swingDuty) {
    // SWING: foot leaves ground and arcs forward
    float t = legPhase / swingDuty;
    return swingArc(liftOff, touchDown, t, p.stepHeight);
  } else {
    // STANCE: foot on ground, slides backward (pushes body)
    float t = (legPhase - swingDuty) / (1.f - swingDuty);
    return glm::mix(touchDown, liftOff, t); // linear slide backward
  }
}

void GaitController::update(Hexapod &robot, float dt) {
  idleT += dt;

  if (mode == LocoMode::IDLE) {
    // Gentle breathing bob
    for (int i = 0; i < 6; i++) {
      glm::vec3 rw = robot.restFootWorld(i);
      rw.y = 0.02f * sinf(idleT * 1.5f + i * 0.5f); // tiny bob
      robot.legs[i].footTarget = rw;
    }
    robot.update(dt);
    return;
  }

  // Advance phase
  float effectiveCycle = p.cycleTime / p.speed;
  gPhase += dt / effectiveCycle;
  if (gPhase >= 1.f)
    gPhase -= 1.f;

  // Move body
  float bodySpeed = p.strideLen * p.speed / p.cycleTime;
  float cy = cosf(robot.yaw), sy = sinf(robot.yaw);
  switch (mode) {
  case LocoMode::WALK_FWD:
    robot.pos.x += cy * bodySpeed * dt;
    robot.pos.z += sy * bodySpeed * dt;
    break;
  case LocoMode::WALK_BWD:
    robot.pos.x -= cy * bodySpeed * dt;
    robot.pos.z -= sy * bodySpeed * dt;
    break;
  case LocoMode::ROT_LEFT:
    robot.yaw += p.speed * 0.7f * dt;
    break;
  case LocoMode::ROT_RIGHT:
    robot.yaw -= p.speed * 0.7f * dt;
    break;
  default:
    break;
  }

  // Compute foot targets per leg
  for (int i = 0; i < 6; i++) {
    float lp = gPhase + legOffset(i);
    if (lp >= 1.f)
      lp -= 1.f;
    robot.legs[i].footTarget = computeTarget(robot, i, lp);
  }

  robot.update(dt);
}
