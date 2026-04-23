#include "renderer.h"
#include "stb_easy_font.h"
#include <GL/gl.h>
#include <GL/glu.h>
#include <cmath>
#include <cstdio>

// =============================================================================
// Initialization
// =============================================================================
void Renderer::init() {
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  glEnable(GL_LIGHT1);
  glEnable(GL_COLOR_MATERIAL);
  glEnable(GL_NORMALIZE);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
  glShadeModel(GL_SMOOTH);
  glClearColor(0.06f, 0.06f, 0.12f, 1.f);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glEnable(GL_LINE_SMOOTH);
  glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
}

void Renderer::resize(int w, int h) {
  W = w;
  H = h;
  if (h == 0)
    h = 1;
  glViewport(0, 0, w, h);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(45.0, (double)w / h, 0.3, 600.0);
  glMatrixMode(GL_MODELVIEW);
}

// =============================================================================
// Camera — Y-up spherical orbit
// NOTE: gluLookAt uses the standard math convention consistent with our IK/FK,
//       so no sign flip is needed for the camera.
// =============================================================================
void Renderer::applyCamera() {
  glLoadIdentity();
  float az = degToRad(camera.azimuth);
  float el = degToRad(camera.elev);
  float cx = camera.target.x + camera.dist * cosf(el) * sinf(az);
  float cy = camera.target.y + camera.dist * sinf(el);
  float cz = camera.target.z + camera.dist * cosf(el) * cosf(az);
  gluLookAt(cx, cy, cz, camera.target.x, camera.target.y, camera.target.z, 0.0,
            1.0, 0.0);
}

// =============================================================================
// Lighting
// =============================================================================
void Renderer::applyLighting() {
  float p0[] = {25.f, 50.f, 35.f, 0.f};
  float a0[] = {0.2f, 0.2f, 0.25f, 1.f};
  float d0[] = {0.85f, 0.85f, 0.8f, 1.f};
  glLightfv(GL_LIGHT0, GL_POSITION, p0);
  glLightfv(GL_LIGHT0, GL_AMBIENT, a0);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, d0);
  float p1[] = {-20.f, 30.f, -20.f, 0.f};
  float d1[] = {0.25f, 0.25f, 0.35f, 1.f};
  glLightfv(GL_LIGHT1, GL_POSITION, p1);
  glLightfv(GL_LIGHT1, GL_DIFFUSE, d1);
}

// =============================================================================
// Primitives
// =============================================================================
void Renderer::sphere(float r, int sl, int st) {
  for (int i = 0; i < st; i++) {
    float la0 = PI * (-0.5f + (float)i / st);
    float la1 = PI * (-0.5f + (float)(i + 1) / st);
    float y0 = sinf(la0) * r, r0 = cosf(la0) * r;
    float y1 = sinf(la1) * r, r1 = cosf(la1) * r;
    glBegin(GL_QUAD_STRIP);
    for (int j = 0; j <= sl; j++) {
      float lng = TWO_PI * (float)j / sl;
      float x = cosf(lng), z = sinf(lng);
      glNormal3f(x * cosf(la1), sinf(la1), z * cosf(la1));
      glVertex3f(x * r1, y1, z * r1);
      glNormal3f(x * cosf(la0), sinf(la0), z * cosf(la0));
      glVertex3f(x * r0, y0, z * r0);
    }
    glEnd();
  }
}

void Renderer::bone(float len, float thick) {
  float h = thick * 0.5f, h2 = h * 0.6f;
  glBegin(GL_QUADS);
  glNormal3f(0, 1, 0);
  glVertex3f(0, h, -h);
  glVertex3f(len, h2, -h2);
  glVertex3f(len, h2, h2);
  glVertex3f(0, h, h);
  glNormal3f(0, -1, 0);
  glVertex3f(0, -h, h);
  glVertex3f(len, -h2, h2);
  glVertex3f(len, -h2, -h2);
  glVertex3f(0, -h, -h);
  glNormal3f(0, 0, 1);
  glVertex3f(0, -h, h);
  glVertex3f(0, h, h);
  glVertex3f(len, h2, h2);
  glVertex3f(len, -h2, h2);
  glNormal3f(0, 0, -1);
  glVertex3f(0, h, -h);
  glVertex3f(0, -h, -h);
  glVertex3f(len, -h2, -h2);
  glVertex3f(len, h2, -h2);
  glNormal3f(1, 0, 0);
  glVertex3f(len, -h2, -h2);
  glVertex3f(len, -h2, h2);
  glVertex3f(len, h2, h2);
  glVertex3f(len, h2, -h2);
  glNormal3f(-1, 0, 0);
  glVertex3f(0, h, -h);
  glVertex3f(0, h, h);
  glVertex3f(0, -h, h);
  glVertex3f(0, -h, -h);
  glEnd();
}

void Renderer::quad2D(float x, float y, float w, float h) {
  glBegin(GL_QUADS);
  glVertex2f(x, y);
  glVertex2f(x + w, y);
  glVertex2f(x + w, y + h);
  glVertex2f(x, y + h);
  glEnd();
}

// =============================================================================
// World
// =============================================================================
void Renderer::drawGrid() {
  glDisable(GL_LIGHTING);
  float sz = 70.f, step = 4.f;
  glLineWidth(1.f);
  glBegin(GL_LINES);
  for (float i = -sz; i <= sz + 0.1f; i += step) {
    bool ax = fabsf(i) < 0.01f;
    glColor4f(ax ? 0.4f : 0.17f, ax ? 0.4f : 0.17f, ax ? 0.45f : 0.22f, 0.5f);
    glVertex3f(i, 0, -sz);
    glVertex3f(i, 0, sz);
    glVertex3f(-sz, 0, i);
    glVertex3f(sz, 0, i);
  }
  glEnd();
  glEnable(GL_LIGHTING);
}

void Renderer::drawAxes(const glm::vec3 &o, float sz) {
  glDisable(GL_LIGHTING);
  glLineWidth(2.5f);
  glBegin(GL_LINES);
  glColor3f(1.f, 0.15f, 0.15f);
  glVertex3f(o.x, o.y, o.z);
  glVertex3f(o.x + sz, o.y, o.z);
  glColor3f(0.15f, 1.f, 0.15f);
  glVertex3f(o.x, o.y, o.z);
  glVertex3f(o.x, o.y + sz, o.z);
  glColor3f(0.15f, 0.15f, 1.f);
  glVertex3f(o.x, o.y, o.z);
  glVertex3f(o.x, o.y, o.z + sz);
  glEnd();
  glLineWidth(1.f);
  glEnable(GL_LIGHTING);
}

// =============================================================================
// Robot body
// =============================================================================
void Renderer::drawBody(const Hexapod &robot) {
  glPushMatrix();
  glm::vec3 bc = robot.bodyCenter();
  glTranslatef(bc.x, bc.y, bc.z);

  // KEY FIX: OpenGL glRotatef(θ, 0,1,0) maps +X → -Z (opposite from math
  // convention). IK/FK use the math convention (+X → +Z for positive θ). To
  // match: negate the angle for all Y-axis rotations in the renderer.
  glRotatef(-radToDeg(robot.yaw), 0.f, 1.f, 0.f);

  // Body box
  glColor3f(0.15f, 0.42f, 0.75f);
  glPushMatrix();
  glScalef(robot.bodyLen, 1.5f, robot.bodyWid);
  float s = 0.5f;
  glBegin(GL_QUADS);
  glNormal3f(0, 1, 0);
  glVertex3f(-s, s, -s);
  glVertex3f(s, s, -s);
  glVertex3f(s, s, s);
  glVertex3f(-s, s, s);
  glNormal3f(0, -1, 0);
  glVertex3f(-s, -s, s);
  glVertex3f(s, -s, s);
  glVertex3f(s, -s, -s);
  glVertex3f(-s, -s, -s);
  glNormal3f(1, 0, 0);
  glVertex3f(s, -s, -s);
  glVertex3f(s, s, -s);
  glVertex3f(s, s, s);
  glVertex3f(s, -s, s);
  glNormal3f(-1, 0, 0);
  glVertex3f(-s, -s, s);
  glVertex3f(-s, s, s);
  glVertex3f(-s, s, -s);
  glVertex3f(-s, -s, -s);
  glNormal3f(0, 0, 1);
  glVertex3f(-s, -s, s);
  glVertex3f(s, -s, s);
  glVertex3f(s, s, s);
  glVertex3f(-s, s, s);
  glNormal3f(0, 0, -1);
  glVertex3f(-s, s, -s);
  glVertex3f(s, s, -s);
  glVertex3f(s, -s, -s);
  glVertex3f(-s, -s, -s);
  glEnd();
  glPopMatrix();

  // Forward indicator (small orange cone pointing in +X = robot forward)
  glColor3f(1.f, 0.5f, 0.1f);
  glPushMatrix();
  glTranslatef(robot.bodyLen * 0.5f, 0.f, 0.f);
  glRotatef(90.f, 0.f, 1.f, 0.f); // cone along +X (robot front)
  sphere(0.55f, 8, 6);
  glPopMatrix();

  if (showAxes)
    drawAxes(glm::vec3(0.f, 0.8f, 0.f), 3.f);
  glPopMatrix();
}

// =============================================================================
// Leg rendering
//
// Transform hierarchy (per leg):
//   1. Translate to body center
//   2. Rotate by -bodyYaw around Y  (negated to match IK math convention)
//   3. Translate to mount offset (body-local)
//   4. Rotate by -mountAngle around Y  (negated)
//   5. Draw coxa sphere
//   6. Rotate by -coxaAngle around Y  (negated)
//   7. Translate+draw coxa bone along +X
//   8. Rotate by femurAngle around Z  (no negation needed — Z convention
//   matches)
//   9. Translate+draw femur bone along +X
//  10. Rotate by tibiaAngle around Z
//  11. Translate+draw tibia bone along +X
//  12. Draw foot sphere
// =============================================================================
void Renderer::drawLeg(const Hexapod &robot, int i) {
  const auto &leg = robot.legs[i];
  glm::vec3 bc = robot.bodyCenter();

  glPushMatrix();
  glTranslatef(bc.x, bc.y, bc.z);
  glRotatef(-radToDeg(robot.yaw), 0.f, 1.f,
            0.f); // negated to match math convention

  glTranslatef(leg.mountLocal.x, leg.mountLocal.y, leg.mountLocal.z);
  glRotatef(-radToDeg(leg.mountAngle), 0.f, 1.f, 0.f); // negated

  // Coxa joint
  glColor3f(0.9f, 0.6f, 0.1f);
  sphere(0.42f, 10, 10);

  glRotatef(-radToDeg(leg.coxa), 0.f, 1.f, 0.f); // negated: coxa swings in XZ

  glColor3f(0.52f, 0.30f, 0.12f);
  bone(leg.coxaLen, 0.52f);
  glTranslatef(leg.coxaLen, 0.f, 0.f);

  // Femur joint
  glColor3f(0.85f, 0.52f, 0.1f);
  sphere(0.38f, 10, 10);

  // Femur rotation around Z: positive = up, negative = down (matches IK)
  glRotatef(radToDeg(leg.femur), 0.f, 0.f, 1.f);

  glColor3f(0.45f, 0.30f, 0.14f);
  bone(leg.femurLen, 0.46f);
  glTranslatef(leg.femurLen, 0.f, 0.f);

  // Tibia joint
  glColor3f(0.8f, 0.45f, 0.08f);
  sphere(0.32f, 10, 10);

  // Tibia rotation around Z (relative to femur frame)
  glRotatef(radToDeg(leg.tibia), 0.f, 0.f, 1.f);

  glColor3f(0.38f, 0.27f, 0.14f);
  bone(leg.tibiaLen, 0.36f);
  glTranslatef(leg.tibiaLen, 0.f, 0.f);

  // Foot tip
  glColor3f(1.f, 0.78f, 0.f);
  sphere(0.28f, 8, 8);

  glPopMatrix();
}

// =============================================================================
// Debug visuals
// =============================================================================
static const float LEG_COLORS[6][3] = {{1.f, 0.3f, 0.3f}, {0.3f, 1.f, 0.3f},
                                       {0.3f, 0.3f, 1.f}, {1.f, 1.f, 0.3f},
                                       {1.f, 0.3f, 1.f},  {0.3f, 1.f, 1.f}};

void Renderer::drawTrails(const Hexapod &robot) {
  if (!showTrails)
    return;
  glDisable(GL_LIGHTING);
  glLineWidth(1.5f);
  for (int i = 0; i < 6; i++) {
    const auto &tr = robot.legs[i].trail;
    if (tr.size() < 2)
      continue;
    glBegin(GL_LINE_STRIP);
    for (size_t j = 0; j < tr.size(); j++) {
      float a = (float)j / tr.size();
      glColor4f(LEG_COLORS[i][0], LEG_COLORS[i][1], LEG_COLORS[i][2],
                a * 0.75f);
      glVertex3f(tr[j].x, tr[j].y, tr[j].z);
    }
    glEnd();
  }
  glLineWidth(1.f);
  glEnable(GL_LIGHTING);
}

void Renderer::drawTargets(const Hexapod &robot) {
  if (!showTargets)
    return;
  glDisable(GL_LIGHTING);
  for (int i = 0; i < 6; i++) {
    glColor3fv(LEG_COLORS[i]);

    // Wireframe target sphere
    const auto &t = robot.legs[i].footTarget;
    glPushMatrix();
    glTranslatef(t.x, t.y, t.z);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    sphere(0.35f, 8, 8);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glPopMatrix();

    // FK foot (solid small)
    glm::vec3 fw = robot.footWorld(i);
    glPushMatrix();
    glTranslatef(fw.x, fw.y, fw.z);
    sphere(0.18f, 6, 6);
    glPopMatrix();

    // Line: target → FK foot
    glLineWidth(1.2f);
    glBegin(GL_LINES);
    glVertex3f(t.x, t.y, t.z);
    glVertex3f(fw.x, fw.y, fw.z);
    glEnd();

    // Line: mount → FK foot (shows leg direction)
    glm::vec3 mw = robot.mountWorld(i);
    glColor4f(LEG_COLORS[i][0], LEG_COLORS[i][1], LEG_COLORS[i][2], 0.35f);
    glBegin(GL_LINES);
    glVertex3f(mw.x, mw.y, mw.z);
    glVertex3f(fw.x, fw.y, fw.z);
    glEnd();
  }
  glLineWidth(1.f);
  glEnable(GL_LIGHTING);
}

// =============================================================================
// HUD — minimal single panel, top-left corner
// =============================================================================
void Renderer::drawHUD(const Hexapod &robot, const GaitController &gait) {
  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  glOrtho(0, W, 0, H, -1, 1);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();
  glDisable(GL_LIGHTING);
  glDisable(GL_DEPTH_TEST);

  const int S = 1;       // font scale (5x7 pixels per char)
  const float LH = 11.f; // line height
  const float px = 8.f;
  const float pw = 190.f;
  // Lines: 1 mode + 5 bars + 1 sep + 10 controls + 1 hint = 18
  const float ph = 18.f * LH + 10.f;
  const float py = (float)H - 8.f;

  // Background
  glColor4f(0.04f, 0.04f, 0.06f, 0.72f);
  quad2D(px, py - ph, pw, ph);

  float y = py - 5.f;
  float bx = px + 6.f;
  float bw = pw - 12.f;

  // Mode bar (colored background + label)
  float mc[5][3] = {{0.4f, 0.4f, 0.4f},
                    {0.1f, 0.8f, 0.38f},
                    {0.85f, 0.42f, 0.1f},
                    {0.22f, 0.52f, 1.f},
                    {1.f, 0.22f, 0.52f}};
  glColor3fv(mc[(int)gait.getMode()]);
  quad2D(bx, y - LH + 1.f, bw, LH - 2.f);
  stef_print(bx + 3.f, y - LH + 3.f, gait.modeName(), 0.f, 0.f, 0.f, S);
  y -= LH + 3.f;

  // Param bar helper
  auto bar = [&](const char *lbl, float frac, float r, float g, float b) {
    float lw = stef_width(lbl, S) + 4.f;
    stef_print(bx, y - LH + 3.f, lbl, 0.55f, 0.55f, 0.55f, S);
    glColor3f(0.1f, 0.1f, 0.14f);
    quad2D(bx + lw, y - LH + 2.f, bw - lw, LH - 4.f);
    glColor3f(r, g, b);
    quad2D(bx + lw, y - LH + 2.f, (bw - lw) * clampf(frac, 0.f, 1.f), LH - 4.f);
    y -= LH;
  };
  bar("SPD", gait.params().speed / 5.f, 0.2f, 0.8f, 0.4f);
  bar("STP", gait.params().stepHeight / 8.f, 0.8f, 0.55f, 0.1f);
  bar("STR", gait.params().strideLen / 15.f, 0.3f, 0.45f, 0.85f);
  bar("HGT", (robot.bodyHeight - 2.f) / 10.f, 0.6f, 0.25f, 0.85f);
  bar("PHS", gait.phase(), 0.8f, 0.25f, 0.45f);

  // Thin separator
  y -= 2.f;
  glColor4f(0.28f, 0.28f, 0.28f, 0.5f);
  quad2D(bx, y, bw, 1.f);
  y -= 4.f;

  // Controls
  auto ctrl = [&](const char *key, const char *desc) {
    stef_print(bx, y - LH + 3.f, key, 0.3f, 0.72f, 1.f, S);
    stef_print(bx + 52.f, y - LH + 3.f, desc, 0.58f, 0.58f, 0.58f, S);
    y -= LH;
  };
  ctrl("W / S", "Walk fwd / back");
  ctrl("A / D", "Rotate left / right");
  ctrl("SPACE", "Idle toggle");
  ctrl("+ / -", "Speed");
  ctrl("[ / ]", "Step height");
  ctrl(", / .", "Stride length");
  ctrl("UP/DN", "Body height");
  ctrl("T/X/F", "Trail/Axes/Targets");
  ctrl("R", "Reset");
  ctrl("ESC", "Quit");
  y -= 2.f;
  stef_print(bx, y - LH + 3.f, "Mouse: L-orbit  Scroll-zoom", 0.35f, 0.35f,
             0.35f, S);

  glEnable(GL_DEPTH_TEST);
  glEnable(GL_LIGHTING);
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);
  glPopMatrix();
}

// =============================================================================
// Main render entry
// =============================================================================
void Renderer::draw(const Hexapod &robot, const GaitController &gait) {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  camera.target = glm::vec3(robot.pos.x, robot.bodyHeight * 0.5f, robot.pos.z);
  applyCamera();
  applyLighting();

  drawGrid();
  if (showAxes)
    drawAxes(glm::vec3(0.f), 7.f);

  drawBody(robot);
  for (int i = 0; i < 6; i++)
    drawLeg(robot, i);

  drawTrails(robot);
  drawTargets(robot);
  drawHUD(robot, gait);
}
