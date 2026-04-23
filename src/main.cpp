#include "gait.h"
#include "hexapod.h"
#include "renderer.h"

#include <GLFW/glfw3.h>
#include <cstdio>
#include <cstdlib>

// ---- Global state ----
static Hexapod robot;
static GaitController gait;
static Renderer renderer;

static double lastMouseX = 0, lastMouseY = 0;
static bool lmbDown = false, rmbDown = false;
static double lastTime = 0.0;
static GLFWwindow *gWin = nullptr; // for per-frame key polling

// ---- Input ----
static void onKey(GLFWwindow *win, int key, int /*scan*/, int action,
                  int /*mod*/) {
  if (action != GLFW_PRESS && action != GLFW_REPEAT)
    return;

  auto &p = gait.params();
  switch (key) {
  case GLFW_KEY_ESCAPE:
    glfwSetWindowShouldClose(win, GLFW_TRUE);
    break;

  // Locomotion
  case GLFW_KEY_SPACE:
    gait.setMode(gait.getMode() == LocoMode::IDLE ? LocoMode::WALK_FWD
                                                  : LocoMode::IDLE);
    break;
  case GLFW_KEY_W:
    gait.setMode(LocoMode::WALK_FWD);
    break;
  case GLFW_KEY_S:
    gait.setMode(LocoMode::WALK_BWD);
    break;
  case GLFW_KEY_A:
    gait.setMode(LocoMode::ROT_LEFT);
    break;
  case GLFW_KEY_D:
    gait.setMode(LocoMode::ROT_RIGHT);
    break;
  case GLFW_KEY_1:
    gait.setMode(LocoMode::IDLE);
    break;

  // Speed
  case GLFW_KEY_EQUAL:
    p.speed = clampf(p.speed + 0.2f, 0.2f, 5.f);
    break;
  case GLFW_KEY_MINUS:
    p.speed = clampf(p.speed - 0.2f, 0.2f, 5.f);
    break;

  // Step height
  case GLFW_KEY_RIGHT_BRACKET:
    p.stepHeight = clampf(p.stepHeight + 0.3f, 0.3f, 8.f);
    break;
  case GLFW_KEY_LEFT_BRACKET:
    p.stepHeight = clampf(p.stepHeight - 0.3f, 0.3f, 8.f);
    break;

  // Stride length
  case GLFW_KEY_PERIOD:
    p.strideLen = clampf(p.strideLen + 0.5f, 1.f, 15.f);
    break;
  case GLFW_KEY_COMMA:
    p.strideLen = clampf(p.strideLen - 0.5f, 1.f, 15.f);
    break;

  // Body height — handled per-frame via key polling (see main loop)
  case GLFW_KEY_UP:
  case GLFW_KEY_DOWN:
    break;

  // Toggles
  case GLFW_KEY_T:
    renderer.showTrails = !renderer.showTrails;
    break;
  case GLFW_KEY_X:
    renderer.showAxes = !renderer.showAxes;
    break;
  case GLFW_KEY_F:
    renderer.showTargets = !renderer.showTargets;
    break;

  // Reset
  case GLFW_KEY_R:
    robot.pos = {0, 0, 0};
    robot.yaw = 0.f;
    robot.bodyHeight = 5.f;
    robot.init();
    gait.setMode(LocoMode::IDLE);
    for (int i = 0; i < 6; i++)
      robot.legs[i].trail.clear();
    break;
  }
}

static void onMouse(GLFWwindow *win, int btn, int act, int /*mod*/) {
  lmbDown = (btn == GLFW_MOUSE_BUTTON_LEFT && act == GLFW_PRESS);
  rmbDown = (btn == GLFW_MOUSE_BUTTON_RIGHT && act == GLFW_PRESS);
  glfwGetCursorPos(win, &lastMouseX, &lastMouseY);
}

static void onCursor(GLFWwindow * /*win*/, double x, double y) {
  double dx = x - lastMouseX, dy = y - lastMouseY;
  lastMouseX = x;
  lastMouseY = y;
  auto &c = renderer.cam();
  if (lmbDown) {
    c.azimuth += (float)dx * 0.3f;
    c.elev += (float)dy * 0.3f;
    c.elev = clampf(c.elev, c.minElev, c.maxElev);
  }
  if (rmbDown) {
    c.dist += (float)dy * 0.25f;
    c.dist = clampf(c.dist, c.minDist, c.maxDist);
  }
}

static void onScroll(GLFWwindow * /*win*/, double /*dx*/, double dy) {
  auto &c = renderer.cam();
  c.dist -= (float)dy * 2.f;
  c.dist = clampf(c.dist, c.minDist, c.maxDist);
}

static void onFramebuffer(GLFWwindow * /*win*/, int w, int h) {
  renderer.resize(w, h);
}

// ---- Main ----
int main(int /*argc*/, char ** /*argv*/) {
  if (!glfwInit()) {
    fprintf(stderr, "GLFW init failed\n");
    return -1;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
  glfwWindowHint(GLFW_SAMPLES, 4);

  GLFWwindow *win = glfwCreateWindow(
      1024, 768, "Hexapod Robot Simulation — GLFW + OpenGL", nullptr, nullptr);
  if (!win) {
    fprintf(stderr, "Window creation failed\n");
    glfwTerminate();
    return -1;
  }

  gWin = win;
  glfwMakeContextCurrent(win);
  glfwSwapInterval(1);

  glfwSetKeyCallback(win, onKey);
  glfwSetMouseButtonCallback(win, onMouse);
  glfwSetCursorPosCallback(win, onCursor);
  glfwSetScrollCallback(win, onScroll);
  glfwSetFramebufferSizeCallback(win, onFramebuffer);

  int fw, fh;
  glfwGetFramebufferSize(win, &fw, &fh);
  renderer.init();
  renderer.resize(fw, fh);

  lastTime = glfwGetTime();

  while (!glfwWindowShouldClose(win)) {
    double now = glfwGetTime();
    float dt = (float)(now - lastTime);
    lastTime = now;
    if (dt > 0.05f)
      dt = 0.05f;

    // Realtime body height: smooth continuous adjustment while key held
    const float bhRate = 3.0f; // units per second
    if (glfwGetKey(gWin, GLFW_KEY_UP) == GLFW_PRESS)
      robot.bodyHeight = clampf(robot.bodyHeight + bhRate * dt, 2.f, 12.f);
    if (glfwGetKey(gWin, GLFW_KEY_DOWN) == GLFW_PRESS)
      robot.bodyHeight = clampf(robot.bodyHeight - bhRate * dt, 2.f, 12.f);

    gait.update(robot, dt);
    renderer.draw(robot, gait);

    glfwSwapBuffers(win);
    glfwPollEvents();
  }

  glfwDestroyWindow(win);
  glfwTerminate();
  return 0;
}
