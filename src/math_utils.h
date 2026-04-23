#pragma once
// Thin GLM wrapper providing constants and helpers used throughout the project.
// GLM is downloaded automatically by CMake FetchContent — IDE may show errors
// for these includes until after the first cmake run.

#define GLM_ENABLE_EXPERIMENTAL
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

constexpr float PI = 3.14159265358979323846f;
constexpr float TWO_PI = 2.0f * PI;

inline float degToRad(float d) { return glm::radians(d); }
inline float radToDeg(float r) { return glm::degrees(r); }
inline float clampf(float v, float lo, float hi) {
  return std::max(lo, std::min(hi, v));
}
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float smoothStep(float t) {
  t = clampf(t, 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}
