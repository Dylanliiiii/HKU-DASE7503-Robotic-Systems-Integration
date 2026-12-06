#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "lift.h"
#include "lift_config.h"
#include "lift_pulse.h"

static uint32_t boot_id, request_id;
static bool active, fault, drive_idle, complete;
static uint16_t pulse_us;
static const char* phase = "idle";
static const char* target = "none";
static const char* estimate = "unknown";
static const char* source = "unknown";
static const char* error = "none";
static const char* operation = "NONE";

bool lift_init(uint32_t boot) {
  boot_id = boot; request_id = 0; active = false; complete = false; drive_idle = false;
  pulse_us = 0; phase = "idle"; target = "none"; estimate = source = "unknown";
  error = "none"; operation = "NONE";
  fault = !lift_pulse_init();
  if (fault) { phase = "fault"; error = "init_failed"; }
  return !fault;
}
bool lift_active() { return active; }
bool lift_faulted() { return fault; }
static bool holding() { return complete && pulse_us == LIFT_UP_US; }
static bool recoverable_fault() {
  return !strcmp(error, "global_stop") || !strcmp(error, "cancelled");
}

void lift_status() {
  Serial.printf("LIFT STATE boot=%lu id=%lu phase=%s target=%s estimate=%s source=%s "
                "complete=%u verified=0 fault=%u pulse_us=%u duration_ms=%lu error=%s\n",
                (unsigned long)boot_id, (unsigned long)request_id, phase, target, estimate, source,
                complete, fault, pulse_us, (unsigned long)LIFT_DURATION_MS, error);
}
static void fail(const char* reason, bool stopped = false) {
  const bool low_ok = lift_pulse_stop();
  active = false; fault = true; complete = false; estimate = source = "unknown";
  phase = stopped ? "stopped" : "fault"; error = low_ok ? reason : "output_stop_failed";
  lift_status();
}
void lift_stop(const char* reason) {
  // Shared chassis STOP must preserve an established hold on a raised load.
  if (active) fail(reason, true);
}
void lift_tick(uint32_t, bool drive_stopped) {
  // This is the drive command/output state, not an encoder settling estimate.
  // STOP updates it synchronously, so a following lift request needs no dwell.
  drive_idle = drive_stopped;
  if (!active) return;
  if (!drive_idle) { fail("chassis_motion"); return; }
  if (lift_pulse_finished()) {
    // UP enters the queued hold. DOWN finishes with the signal low.
    active = false; complete = true; phase = "complete"; estimate = target; source = "timed";
    lift_status();
  }
}
static void refused(uint32_t id, const char* why) {
  Serial.printf("LIFT REFUSED id=%lu reason=%s\n", (unsigned long)id, why);
}
static bool parse_id(const char* text, uint32_t& id) {
  if (!*text) return false;
  uint64_t value = 0;
  for (const char* p = text; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
    value = value * 10 + (*p - '0');
    if (value > UINT32_MAX) return false;
  }
  id = static_cast<uint32_t>(value);
  return id != 0;
}
bool lift_command(const char* line) {
  if (strncmp(line, "LIFT ", 5)) return false;
  if (!strcmp(line, "LIFT STATUS")) { lift_status(); return true; }
  if (!strcmp(line, "LIFT STOP")) {
    if (active || holding()) fail("cancelled", true);
    else lift_status();
    return true;
  }
  char action[12], number[12], extra;
  uint32_t id = 0;
  if (sscanf(line + 5, "%11s %11s %c", action, number, &extra) != 2 || !parse_id(number, id)) {
    lift_stop("malformed_command"); refused(0, "malformed_command"); return true;
  }
  if (!strcmp(action, "KEEP")) {
    // Accepted for host protocol compatibility; no keepalive deadline.
    return true;
  }
  if (strcmp(action, "UP") && strcmp(action, "DOWN") && strcmp(action, "INIT") && strcmp(action, "RESET")) {
    lift_stop("unknown_command"); refused(id, "unknown_command"); return true;
  }
  if (id == request_id && !strcmp(action, operation)) { lift_status(); return true; }
  if (id <= request_id) { refused(id, "stale_request"); return true; }
  if (!strcmp(action, "RESET")) {
    if (!fault || !recoverable_fault()) { refused(id, "recoverable_fault_required"); return true; }
    if (active || !drive_idle) {
      refused(id, "chassis_not_stopped"); return true;
    }
    // RESET never starts PWM and never claims a physical platform position.
    if (!lift_pulse_stop()) { error = "output_stop_failed"; lift_status(); return true; }
    request_id = id; operation = "RESET"; active = fault = complete = false;
    pulse_us = 0; phase = "idle"; target = "none"; estimate = source = "unknown"; error = "none";
    lift_status(); return true;
  }
  if (fault) { refused(id, "reboot_required"); return true; }
  if (active) { refused(id, "busy"); return true; }
  if (!drive_idle) {
    refused(id, "chassis_not_stopped"); return true;
  }
  if (holding()) {
    if (!strcmp(action, "INIT")) { refused(id, "lower_before_initializing"); return true; }
    if (!strcmp(action, "UP")) { request_id = id; lift_status(); return true; }
  }
  if (strcmp(action, "INIT") && !strcmp(estimate, "unknown")) {
    refused(id, "initialize_low_required"); return true;
  }
  request_id = id; complete = false; error = "none";
  if (!strcmp(action, "INIT")) {
    operation = "INIT"; phase = "assumed"; target = estimate = "down";
    source = "manual"; pulse_us = 0; lift_status(); return true;
  }
  operation = !strcmp(action, "UP") ? "UP" : "DOWN";
  target = !strcmp(action, "UP") ? "up" : "down";
  pulse_us = !strcmp(action, "UP") ? LIFT_UP_US : LIFT_DOWN_US;
  estimate = source = "unknown"; phase = "moving"; active = true;
  if (!lift_pulse_start(pulse_us)) { fail("output_start_failed"); return true; }
  lift_status();
  return true;
}
