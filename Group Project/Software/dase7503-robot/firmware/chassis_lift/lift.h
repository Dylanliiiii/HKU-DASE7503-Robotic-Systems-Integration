#pragma once
#include <stdint.h>

// All calls run on the Arduino loop task. An estimate is never physical feedback.
bool lift_init(uint32_t boot_id);
// True means the drive is disabled with zero command/targets; no encoder dwell.
void lift_tick(uint32_t now, bool chassis_drive_stopped);
bool lift_active();
bool lift_faulted();
void lift_stop(const char* reason);
void lift_status();
bool lift_command(const char* line);

