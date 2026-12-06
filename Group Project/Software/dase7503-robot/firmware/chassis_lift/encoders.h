#pragma once
#include <Arduino.h>

// [A:运动控制] 四路正交编码器读取(中断 + 4倍频解码表)
// 计数在 ISR 中累加; 控制任务用 encoders_poll() 取累计值。
void encoders_init();

// 返回 4 路累计计数(不清零, 内部 int64 累加, 单位: 计数)
void encoders_poll(int64_t out_accum[4]);
