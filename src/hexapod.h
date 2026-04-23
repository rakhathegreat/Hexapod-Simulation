#pragma once
#include "math_utils.h"
#include <vector>

// =============================================================================
// Coordinate system: Y-UP, right-handed
//   - World Y is up, ground at Y=0
//   - Body center at (pos.x, bodyHeight, pos.z)
//   - Leg mounts on the body sides at bodyHeight
//   - Feet target Y=0 (ground)
//
// Leg index convention:
//   0=FL  1=FR  2=ML  3=MR  4=RL  5=RR
//
// Tripod gait groups:
//   Group A (phase 0.0): FL(0), MR(3), RL(4)
//   Group B (phase 0.5): FR(1), ML(2), RR(5)
// =============================================================================

static const char *const LEG_NAME[6] = {"FL", "FR", "ML", "MR", "RL", "RR"};

// ---- IK joint constraints (radians) ----
struct Limits {
  float lo, hi;
};

struct HexapodLeg {
  // Segment lengths
  float coxaLen = 2.0f;
  float femurLen = 5.0f;
  float tibiaLen = 7.0f;

  // Current joint angles (radians) — smoothed
  float coxa = 0.0f;   // rotation around Y  (horizontal swing)
  float femur = 0.0f;  // rotation around Z  (pitch, positive=up)
  float tibia = -1.0f; // rotation around Z  (pitch relative to femur)

  // Target joint angles used by the IK
  float tCoxa = 0.0f;
  float tFemur = 0.0f;
  float tTibia = -1.0f;

  // Constraints
  Limits coxaLim = {degToRad(-60.f), degToRad(60.f)};
  Limits femurLim = {degToRad(-80.f), degToRad(80.f)};
  Limits tibiaLim = {degToRad(-140.f), degToRad(-15.f)};

  // Mount in body-local XZ (Y=0 relative to body center)
  glm::vec3 mountLocal; // local offset from body center
  float mountAngle;     // outward angle around Y (radians)

  // World-space target foot position (set by gait)
  glm::vec3 footTarget;

  // Default rest foot (world, updated each frame)
  glm::vec3 restFoot;

  // Trajectory trail
  std::vector<glm::vec3> trail;
  static constexpr int MAX_TRAIL = 240;

  // Solve IK given LOCAL foot target relative to mount point.
  // Returns true if reachable.
  bool solveIK(const glm::vec3 &localTarget);

  // Forward kinematics: foot position in leg-local frame
  // (local frame = mount as origin, +X = outward along mountAngle,
  //  +Y = up, +Z = lateral by right-hand rule)
  glm::vec3 fkLocal() const;

  // Smooth joint angles toward targets
  void smooth(float dt, float rate = 14.0f);

  // Append to foot trail
  void pushTrail(const glm::vec3 &pt);
};

struct Hexapod {
  // World-space position of body center on ground plane
  // (actual body center Y = bodyHeight)
  glm::vec3 pos = {0.f, 0.f, 0.f};
  float yaw = 0.f;         // rotation around world Y
  float bodyHeight = 5.0f; // body above ground

  float bodyLen = 8.0f;
  float bodyWid = 4.0f;

  HexapodLeg legs[6];

  Hexapod();
  void init();
  void update(float dt); // solve IK for all legs

  // Helpers
  glm::vec3 bodyCenter() const;         // (pos.x, bodyHeight, pos.z)
  glm::vec3 mountWorld(int i) const;    // world-space mount position
  glm::vec3 footWorld(int i) const;     // world-space foot via FK
  glm::vec3 restFootWorld(int i) const; // world-space rest foot position
};
