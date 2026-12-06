#pragma once
#include <math.h>
#include <stdint.h>

struct BodyCommand { int x_mm_s, y_mm_s, yaw_mrad_s; };
constexpr float TURN_ARM_M = 0.165f;
constexpr uint32_t COMMAND_TIMEOUT_MS = 300;
constexpr int MAX_TRANSLATION_MM_S = 700;
constexpr int MAX_YAW_MRAD_S = 1800;
// Mecanum diagonal translation at 700 mm/s needs sqrt(2)*700 at two wheels.
constexpr float MAX_WHEEL_MM_S = 1000.0f;
constexpr float MAX_WHEEL_ACCEL_MM_S2 = 900.0f;

inline bool validCommand(BodyCommand v) {
  constexpr int limit = MAX_TRANSLATION_MM_S;
  return v.x_mm_s >= -limit && v.x_mm_s <= limit && v.y_mm_s >= -limit && v.y_mm_s <= limit &&
         v.yaw_mrad_s >= -MAX_YAW_MRAD_S && v.yaw_mrad_s <= MAX_YAW_MRAD_S &&
         v.x_mm_s*v.x_mm_s + v.y_mm_s*v.y_mm_s <= limit*limit;
}
inline bool isZero(BodyCommand v) { return !v.x_mm_s && !v.y_mm_s && !v.yaw_mrad_s; }

// Viewed from above, x is forward, y is left and positive yaw is counterclockwise.
// A positive wheel speed is the same rolling direction as a straight forward drive.
inline void mixWheels(BodyCommand v, float out[4]) {
  const float x = v.x_mm_s;
  const float y = v.y_mm_s;
  const float turn = v.yaw_mrad_s * TURN_ARM_M;
  out[0] = x - y - turn;  // M1, front left, slide wheel 1
  out[1] = x + y - turn;  // M2, rear left, slide wheel 3
  out[2] = x + y + turn;  // M3, front right, slide wheel 2
  out[3] = x - y + turn;  // M4, rear right, slide wheel 4

  float peak = MAX_WHEEL_MM_S;
  for (int i=0; i<4; ++i) peak = fmaxf(peak, fabsf(out[i]));
  for (int i=0; i<4; ++i) out[i] *= MAX_WHEEL_MM_S / peak;
}
inline bool commandFresh(uint32_t now, uint32_t last) { return now - last < COMMAND_TIMEOUT_MS; }
