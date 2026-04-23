#pragma once
#include "hexapod.h"

enum class LocoMode { IDLE, WALK_FWD, WALK_BWD, ROT_LEFT, ROT_RIGHT };

struct GaitParams {
  float stepHeight = 2.5f; // how high feet lift (world Y)
  float strideLen = 5.0f;  // stride length on the ground
  float speed = 1.0f;      // cycle speed multiplier
  float cycleTime = 1.2f;  // base seconds per full gait cycle
};

class GaitController {
public:
  GaitController();

  void update(Hexapod &robot, float dt);

  void setMode(LocoMode m);
  LocoMode getMode() const { return mode; }
  const char *modeName() const;

  GaitParams &params() { return p; }
  const GaitParams &params() const { return p; }
  float phase() const { return gPhase; }

private:
  LocoMode mode = LocoMode::IDLE;
  GaitParams p;
  float gPhase = 0.f; // global cycle phase [0,1)
  float idleT = 0.f;

  // Phase offset per leg: 0.0 = Group A, 0.5 = Group B
  float legOffset(int i) const;

  // Compute world-space foot target for leg i at its current gait phase
  glm::vec3 computeTarget(const Hexapod &robot, int i, float legPhase);

  // Stride direction vector for a given leg (accounts for mode)
  glm::vec3 strideVec(const Hexapod &robot, int i) const;

  // Swing arc: smooth sinusoidal lift from liftOff to touchDown
  glm::vec3 swingArc(const glm::vec3 &lo, const glm::vec3 &td, float t,
                     float h);
};
