#include "hexapod.h"
#include <cmath>

bool HexapodLeg::solveIK(const glm::vec3 &local) {
  tCoxa = atan2f(local.z, local.x);
  tCoxa = clampf(tCoxa, coxaLim.lo, coxaLim.hi);

  float horizReach = sqrtf(local.x * local.x + local.z * local.z) - coxaLen;
  if (horizReach < 0.01f)
    horizReach = 0.01f;
  float vert = local.y;

  float L1 = femurLen, L2 = tibiaLen;
  float dist = sqrtf(horizReach * horizReach + vert * vert);
  float maxR = L1 + L2, minR = fabsf(L1 - L2);
  dist = clampf(dist, minR * 1.001f, maxR * 0.999f);

  float cosT = (L1 * L1 + L2 * L2 - dist * dist) / (2.f * L1 * L2);
  cosT = clampf(cosT, -1.f, 1.f);
  tTibia = -(PI - acosf(cosT));
  tTibia = clampf(tTibia, tibiaLim.lo, tibiaLim.hi);

  float alpha = atan2f(vert, horizReach);
  float cosF = (L1 * L1 + dist * dist - L2 * L2) / (2.f * L1 * dist);
  cosF = clampf(cosF, -1.f, 1.f);
  tFemur = alpha + acosf(cosF);
  tFemur = clampf(tFemur, femurLim.lo, femurLim.hi);

  return true;
}

glm::vec3 HexapodLeg::fkLocal() const {
  float cc = cosf(coxa), sc = sinf(coxa);
  float H = coxaLen + femurLen * cosf(femur) + tibiaLen * cosf(femur + tibia);
  float V = femurLen * sinf(femur) + tibiaLen * sinf(femur + tibia);
  return glm::vec3(H * cc, V, H * sc);
}

void HexapodLeg::smooth(float dt, float rate) {
  float t = 1.f - expf(-rate * dt);
  coxa = lerpf(coxa, tCoxa, t);
  femur = lerpf(femur, tFemur, t);
  tibia = lerpf(tibia, tTibia, t);
}

void HexapodLeg::pushTrail(const glm::vec3 &pt) {
  trail.push_back(pt);
  if ((int)trail.size() > MAX_TRAIL)
    trail.erase(trail.begin());
}

// =============================================================================
// Hexapod
// =============================================================================

Hexapod::Hexapod() { init(); }

void Hexapod::init() {
  // Body dimensions
  float bx = bodyLen * 0.38f; // front/rear mount X offset
  float bz = bodyWid * 0.5f;  // side mount Z offset (half-width of body)

  // Anatomically correct layout (Y-up, robot faces +X):
  //   Left side:  +Z.  Right side: -Z.
  //   Mount angles in IK/FK convention (+X→+Z for positive angle):
  //     Front  legs: ±45°  (forward-outward diagonal)
  //     Middle legs: ±90°  (pure sideways)
  //     Rear   legs: ±135° (backward-outward diagonal)
  struct Cfg {
    float px, pz, angleDeg;
  };
  Cfg cfg[6] = {
      {bx, bz, 45.f},     // 0 FL – forward left
      {bx, -bz, -45.f},   // 1 FR – forward right
      {0.f, bz, 90.f},    // 2 ML – middle left
      {0.f, -bz, -90.f},  // 3 MR – middle right
      {-bx, bz, 135.f},   // 4 RL – rear left
      {-bx, -bz, -135.f}, // 5 RR – rear right
  };

  for (int i = 0; i < 6; i++) {
    legs[i].mountLocal = glm::vec3(cfg[i].px, 0.f, cfg[i].pz);
    legs[i].mountAngle = degToRad(cfg[i].angleDeg);

    // Rest foot: extend outward from mount along mountAngle direction,
    // reaching Y=0 from the mount at bodyHeight.
    // Comfortable horizontal reach: coxaLen + ~4.5 units beyond coxa.
    float outReach = legs[i].coxaLen + 4.5f;
    float ma = legs[i].mountAngle;

    // Body-local rest position (mount is at Y=0 in body frame):
    legs[i].restFoot =
        glm::vec3(cfg[i].px + outReach * cosf(ma),
                  -bodyHeight, // ground Y=0 relative to mount at bodyHeight
                  cfg[i].pz + outReach * sinf(ma));

    legs[i].footTarget = restFootWorld(i);

    // Reasonable starting joint angles for a downward-pointing leg
    legs[i].tCoxa = 0.f;
    legs[i].tFemur = degToRad(-20.f);
    legs[i].tTibia = degToRad(-100.f);
    legs[i].coxa = legs[i].tCoxa;
    legs[i].femur = legs[i].tFemur;
    legs[i].tibia = legs[i].tTibia;
    legs[i].trail.clear();
  }
}

glm::vec3 Hexapod::bodyCenter() const {
  return glm::vec3(pos.x, bodyHeight, pos.z);
}

glm::vec3 Hexapod::mountWorld(int i) const {
  const auto &leg = legs[i];
  float cy = cosf(yaw), sy = sinf(yaw);
  // Standard math rotation (X→+Z for positive angle)
  float mx = leg.mountLocal.x * cy - leg.mountLocal.z * sy;
  float mz = leg.mountLocal.x * sy + leg.mountLocal.z * cy;
  return glm::vec3(pos.x + mx, bodyHeight, pos.z + mz);
}

glm::vec3 Hexapod::restFootWorld(int i) const {
  const auto &leg = legs[i];
  float cy = cosf(yaw), sy = sinf(yaw);
  float rx = leg.restFoot.x * cy - leg.restFoot.z * sy;
  float rz = leg.restFoot.x * sy + leg.restFoot.z * cy;
  // Y is always 0 (ground) — adapts automatically when bodyHeight changes
  return glm::vec3(pos.x + rx, 0.f, pos.z + rz);
}

glm::vec3 Hexapod::footWorld(int i) const {
  glm::vec3 mw = mountWorld(i);
  glm::vec3 fl = legs[i].fkLocal();

  float totalAngle = yaw + legs[i].mountAngle;
  float ca = cosf(totalAngle), sa = sinf(totalAngle);
  // Standard math rotation: local (fl.x, fl.z) → world XZ
  float wx = fl.x * ca - fl.z * sa;
  float wz = fl.x * sa + fl.z * ca;
  return glm::vec3(mw.x + wx, mw.y + fl.y, mw.z + wz);
}

void Hexapod::update(float dt) {
  for (int i = 0; i < 6; i++) {
    glm::vec3 mw = mountWorld(i);
    glm::vec3 delta = legs[i].footTarget - mw;

    // Rotate delta into leg-local frame: undo body yaw + mount angle
    float invAngle = -(yaw + legs[i].mountAngle);
    float ca = cosf(invAngle), sa = sinf(invAngle);
    glm::vec3 local;
    local.x = delta.x * ca - delta.z * sa;
    local.z = delta.x * sa + delta.z * ca;
    local.y = delta.y;

    legs[i].solveIK(local);
    legs[i].smooth(dt);
    legs[i].pushTrail(footWorld(i));
  }
}
