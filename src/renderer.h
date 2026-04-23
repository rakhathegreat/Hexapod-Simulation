#pragma once
#include "gait.h"
#include "hexapod.h"

struct Camera {
  float dist = 40.f;
  float azimuth = 220.f; // degrees
  float elev = 25.f;     // degrees
  glm::vec3 target = {0.f, 3.f, 0.f};
  float minDist = 5.f, maxDist = 150.f;
  float minElev = 2.f, maxElev = 88.f;
};

class Renderer {
public:
  bool showAxes = true;
  bool showTrails = true;
  bool showTargets = true;

  void init();
  void resize(int w, int h);
  void draw(const Hexapod &robot, const GaitController &gait);

  Camera &cam() { return camera; }

private:
  Camera camera;
  int W = 1024, H = 768;

  void applyCamera();
  void applyLighting();
  void drawGrid();
  void drawAxes(const glm::vec3 &origin, float sz);
  void drawBody(const Hexapod &robot);
  void drawLeg(const Hexapod &robot, int i);
  void drawTrails(const Hexapod &robot);
  void drawTargets(const Hexapod &robot);
  void drawHUD(const Hexapod &robot, const GaitController &gait);

  // Primitive helpers (no GLUT dependency)
  void sphere(float r, int sl = 10, int st = 10);
  void bone(float len, float thick);
  void quad2D(float x, float y, float w, float h);
};
