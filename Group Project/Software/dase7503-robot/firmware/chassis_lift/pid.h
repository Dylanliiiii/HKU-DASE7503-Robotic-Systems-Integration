#pragma once

// [A:运动控制] 单轮速度 PID(位置式 + 抗积分饱和)
struct PIDState {
  float kp, ki, kd;
  float integral;
  float prev_err;
};

// target/meas 单位 rad/s, 输出 -out_max ~ +out_max
float pid_step(PIDState& pid, float target, float meas, float dt, float out_max);
