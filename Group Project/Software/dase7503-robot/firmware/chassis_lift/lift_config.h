#pragma once
#include <stdint.h>

// Working positions selected on the assembled robot, 2026-11-23.
// These are pulse widths, not measured heights or a guarantee of physical arrival.
constexpr uint16_t LIFT_UP_US = 1200;
constexpr uint16_t LIFT_DOWN_US = 2500;
constexpr uint32_t LIFT_DURATION_MS = 2000;
constexpr uint32_t LIFT_PERIOD_US = 20000;
constexpr unsigned LIFT_FRAMES = LIFT_DURATION_MS / 20;
static_assert(LIFT_FRAMES > 0 && LIFT_FRAMES <= 250 && LIFT_DURATION_MS % 20 == 0);
static_assert(LIFT_UP_US >= 1000 && LIFT_UP_US <= 2500);
static_assert(LIFT_DOWN_US >= 1000 && LIFT_DOWN_US <= 2500);

