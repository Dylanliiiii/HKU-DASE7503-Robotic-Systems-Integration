#pragma once
#include <Arduino.h>

// [A:运动控制] 四路直流电机驱动(双 PWM 引脚 H 桥, 25KHz)
// 与厂商 bdc_motor 语义一致: 正转=PWM A / 反转=PWM B / 刹车=双高 / 滑行=双低
bool motors_init();
void motor_brake(uint8_t i);

// i: 0~3 = M1~M4;  power: -1.0 ~ 1.0 (正=车体前进方向, 已含 MOTOR_DIR 与死区)
void motor_set_power(uint8_t i, float power);
void motors_set_all(const float power[4]);
void motors_stop(bool brake);
