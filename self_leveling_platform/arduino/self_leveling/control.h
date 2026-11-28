#pragma once
#include <math.h>

namespace leveling {
constexpr float dt = 0.02f; // 50 Hz nominal model sample time
constexpr int samples = 750; // 15 seconds
inline float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
struct Gains { float kp, ki, kd; };
inline Gains gains(int mode) {
  if (mode == 0) return {1.8f, 0.0f, 0.0f};
  if (mode == 1) return {1.8f, 2.5f, 0.0f};
  return {1.8f, 2.5f, 0.30f};
}
inline const char* modeName(int mode) { return mode == 0 ? "P" : (mode == 1 ? "PI" : "PID"); }
inline float terrain(int k) {
  if (k < 100) return 0;
  if (k < 300) return 12;
  if (k < 500) return -8;
  return 0;
}
struct PID {
  Gains g; float integral = 0, last = 0, derivative = 0;
  explicit PID(Gains gains_) : g(gains_) {}
  float update(float angle) {
    const float error = -angle; // desired global angle is zero
    // Differentiate the measurement and smooth the derivative.
    const float rawD = -(angle - last) / dt;
    derivative += 0.25f * (rawD - derivative);
    last = angle;
    const float candidate = integral + g.ki * error * dt;
    const float u = g.kp * error + candidate + g.kd * derivative;
    // Conditional integration: do not accumulate error into saturation.
    if ((u <= 25 && u >= -25) || (u > 25 && error < 0) || (u < -25 && error > 0))
      integral = candidate;
    return clamp(g.kp * error + integral + g.kd * derivative, -25, 25);
  }
};
struct Row { float time, base, angle, measured, filtered, command; };
struct Experiment {
  PID controller;
  float relative = 0, velocity = 0, filtered = 0;
  explicit Experiment(int mode) : controller(gains(mode)) {}
  Row step(int k) {
    const float t = k * dt;
    const float base = terrain(k);
    const float angle = base + relative;
    // Deterministic synthetic angle sensor noise (not real IMU data).
    const float measured = angle + 0.25f * sinf(17.0f * t) + 0.12f * sinf(43.0f * t);
    filtered += 0.45f * (measured - filtered);
    const float command = controller.update(filtered);
    // Illustrative second-order actuator tracking relative angle command.
    // q'' + 2*zeta*wn*q' + wn^2*q = wn^2*u
    constexpr float wn = 7.0f, zeta = 0.75f;
    velocity += dt * (wn * wn * (command - relative) - 2 * zeta * wn * velocity);
    relative += dt * velocity;
    return {t, base, angle, measured, filtered, command};
  }
};
}
