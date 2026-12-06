#pragma once
#include <stdint.h>
bool lift_pulse_init();
bool lift_pulse_start(uint16_t width_us);
bool lift_pulse_finished();
bool lift_pulse_stop();

