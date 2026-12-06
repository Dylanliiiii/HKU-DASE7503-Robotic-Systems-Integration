#include "pid.h"

// [A:运动控制] 位置式 PID; 输出饱和时停止同方向积分(抗饱和)
float pid_step(PIDState& pid, float target, float meas, float dt, float out_max) {
  float err = target - meas;
  float d   = (dt > 0.0f) ? (err - pid.prev_err) / dt : 0.0f;
  pid.prev_err = err;

  float out = pid.kp * err + pid.ki * pid.integral + pid.kd * d;

  // 抗积分饱和: 输出未饱和或误差在把输出拉回限幅内时才积分
  if (out > -out_max && out < out_max) {
    pid.integral += err * dt;
    out = pid.kp * err + pid.ki * pid.integral + pid.kd * d;
  }
  if (out >  out_max) out =  out_max;
  if (out < -out_max) out = -out_max;
  return out;
}
