// Actual sketch/parser/state machine with fake GPIO, RMT endpoint, wheels and clock.
// No serial device or physical actuator is opened by this executable.
#include <cassert>
#include <iostream>
#include "../chassis_lift/chassis_lift.ino"
#include "../chassis_lift/lift_pulse.h"
#include "../chassis_lift/lift_config.h"

uint32_t fake_now;
FakeSerial Serial;
static unsigned starts, stops, last_width;
static bool output_done, start_ok = true;
static int64_t encoder_samples[4]{};
bool motors_init() { return true; }
void motors_stop(bool) {}
void motors_set_all(const float[4]) {}
void encoders_init() {}
void encoders_poll(int64_t out[4]) { for (int i=0; i<4; ++i) out[i]=encoder_samples[i]; }
float pid_step(PIDState&, float, float, float, float) { return 0; }
bool lift_pulse_init() { return true; }
bool lift_pulse_start(uint16_t width) { ++starts; last_width=width; output_done=false; return start_ok; }
bool lift_pulse_finished() { return output_done; }
bool lift_pulse_stop() { ++stops; return true; }

static void tick(uint32_t now, bool done=false, uint32_t mv=7400, bool stationary=true) {
  fake_now=now; output_done=done; battery_mv=mv; lift_tick(now,stationary);
}
static void boot() {
  fake_now=0; starts=stops=last_width=0; output_done=false; start_ok=true;
  fault=false;
  for (float& wheel_speed : speed) wheel_speed=0;
  for (int64_t& sample : encoder_samples) sample=0;
  for (int64_t& sample : counts) sample=0;
  setup(); Serial.text.clear();
  tick(0); tick(600);
  assert(!lift_active() && !lift_faulted() && starts==0);
}
static void init_up() {
  handle("LIFT INIT 1"); assert(starts==0);
  handle("LIFT UP 2"); assert(lift_active() && starts==1 && last_width==1200);
}
static void contains(const char* text) {
  if (Serial.text.find(text)==std::string::npos) {
    std::cerr << "Expected serial output: " << text << "\nActual: " << Serial.text;
    assert(false);
  }
}
static void finish_motion(uint32_t started, uint32_t id) {
  const std::string keep = "LIFT KEEP " + std::to_string(id);
  for (uint32_t elapsed=200; elapsed<2000; elapsed+=200) {
    tick(started+elapsed); handle(keep.c_str()); assert(lift_active());
  }
  tick(started+2000, true);
  assert(!lift_active() && !lift_faulted());
}

int main() {
  // Body and wheel ceilings agree; vector checks and stop watchdog remain.
  assert(validCommand({700,0,0}) && validCommand({0,-700,0}));
  assert(validCommand({0,0,1800}) && validCommand({0,0,-1800}));
  assert(!validCommand({701,0,0}) && !validCommand({0,0,1801}));
  assert(!validCommand({500,500,0}));
  float limited[4]; mixWheels({700,0,1800},limited);
  for(float wheel:limited) assert(fabsf(wheel)<=1000.001f);
  mixWheels({700,0,0},limited);
  for(float wheel:limited) assert(fabsf(wheel-700.f)<.001f);
  mixWheels({494,494,0},limited);
  assert(fabsf(limited[1]-988.f)<.001f && fabsf(limited[2]-988.f)<.001f);
  assert(!commandFresh(300,0));
  // The real sketch reaches a 700 mm/s straight target within 0.78 s;
  // the old 480 mm/s² wheel ramp would need 1.46 s. No physical motor here.
  boot(); handle("V 700 0 0");
  for (uint32_t now=610; now<=1380; now+=10) {
    fake_now=now; handle("V 700 0 0");
    float before=target[0]; control(now,10);
    assert(target[0]-before<=9.001f);
  }
  for(float wheel:target) assert(fabsf(wheel-700.f)<.001f);
  handle("STOP"); assert(chassis_drive_stopped());
  // Startup and STOP followed by INIT/UP in the same UART batch, with no dwell.
  boot(); fake_now=0; setup(); Serial.text.clear();
  handle("V 100 0 0"); assert(moving);
  handle("LIFT INIT 1"); contains("chassis_not_stopped"); assert(starts==0);
  speed[0]=220; speed[1]=-180; speed[2]=45; speed[3]=-30;
  handle("STOP"); handle("LIFT INIT 1"); handle("LIFT UP 2");
  assert(fake_now==0 && starts==1 && lift_active() && !lift_faulted());
  fake_now=1; lift_tick(fake_now,chassis_drive_stopped());
  assert(lift_active() && !lift_faulted()); // Residual filtered speeds cannot abort it.
  finish_motion(0,2);
  handle("STOP"); handle("LIFT DOWN 3");
  assert(fake_now==2000 && starts==2 && lift_active());
  // A genuine non-stopped drive/fault state during lift still reports failure.
  fault=true; lift_tick(fake_now,chassis_drive_stopped());
  assert(lift_faulted() && !lift_active()); contains("error=chassis_motion");

  boot(); handle("LIFT UP 1"); contains("initialize_low_required"); assert(starts==0);
  handle("LIFT INIT 1"); contains("source=manual complete=0 verified=0"); assert(starts==0);
  handle("LIFT UP 2"); assert(starts==1);
  handle("LIFT UP 2"); assert(starts==1); // Duplicate request never repeats motion.
  handle("LIFT DOWN 3"); contains("reason=busy"); assert(starts==1);
  handle("V 100 0 0"); assert(!moving && lift_active());
  finish_motion(600, 2);
  contains("phase=complete target=up estimate=up source=timed complete=1 verified=0");
  tick(8000); // An established hold outlasts the motion keepalive.
  handle("LIFT INIT 3"); contains("lower_before_initializing");
  handle("LIFT UP 3"); assert(starts==1 && stops==0);
  // A velocity followed by lift in the same UART batch cannot bypass the interlock.
  handle("V 100 0 0"); assert(moving);
  handle("LIFT DOWN 4"); contains("chassis_not_stopped"); assert(starts==1 && stops==0);
  handle("STOP"); assert(!moving && stops==0);
  // No tick, 500 ms delay, or measured wheel-zero confirmation after STOP.
  speed[0]=250; speed[1]=-90;
  handle("LIFT DOWN 4"); assert(starts==2 && last_width==2500 && lift_active());
  fake_now=8001; lift_tick(fake_now,chassis_drive_stopped());
  assert(lift_active() && !lift_faulted());
  finish_motion(8000, 4);
  contains("phase=complete target=down estimate=down source=timed complete=1 verified=0");
  handle("LIFT UP 5"); assert(starts==3 && last_width==1200 && lift_active());
  handle("STOP"); assert(!lift_active() && lift_faulted() && stops==1);
  contains("phase=stopped target=up estimate=unknown source=unknown complete=0");
  handle("LIFT INIT 6"); contains("reboot_required"); assert(starts==3);

  boot(); init_up(); finish_motion(600, 2);
  handle("LIFT STOP"); assert(lift_faulted() && !lift_active() && stops==1);
  contains("phase=stopped target=up estimate=unknown source=unknown complete=0");

  boot(); init_up(); tick(1351); tick(12000); // No KEEP or output deadline.
  assert(lift_active() && !lift_faulted());
  tick(12001,true); assert(!lift_active() && !lift_faulted());
  boot(); init_up(); tick(700,false,6000);
  assert(lift_active() && !lift_faulted()); // Voltage does not stop an active lift.
  boot(); init_up(); tick(700,false,7400,false);
  assert(!lift_active() && lift_faulted()); contains("error=chassis_motion");
  boot(); init_up(); tick(700,true);
  assert(!lift_active() && !lift_faulted()); // Actual completion event is authoritative.
  boot(); init_up();
  for (uint32_t now=800; now<=5800; now+=200) { tick(now); handle("LIFT KEEP 2"); }
  assert(lift_active() && !lift_faulted());
  handle("LIFT STOP"); assert(!lift_active() && lift_faulted());
  boot(); handle("LIFT INIT 1"); start_ok=false; handle("LIFT UP 2");
  assert(lift_faulted() && stops==1); contains("error=output_start_failed");
  boot(); handle("LIFT INIT -1"); handle("LIFT INIT 4294967296");
  assert(starts==0); contains("malformed_command");
  boot(); init_up(); handle("LIFT UP 2 extra");
  assert(lift_faulted() && stops==1);
  boot(); init_up(); handle("LIFT STOP"); assert(lift_faulted() && !lift_active());
  for (uint32_t mv : {6400u,6000u,0u}) {
    boot(); tick(600,false,mv); init_up();
    for (uint32_t now=800; now<600+LIFT_DURATION_MS; now+=200) {
      tick(now,false,mv); handle("LIFT KEEP 2"); assert(lift_active() && !lift_faulted());
    }
    tick(600+LIFT_DURATION_MS,true,mv); assert(!lift_active() && !lift_faulted());
    handle("LIFT DOWN 3"); assert(lift_active() && last_width==2500);
    handle("STOP"); assert(lift_faulted() && !lift_active());
    boot(); tick(600,false,mv); handle("V 100 0 0"); assert(moving);
    fake_now=610; control(fake_now,10); assert(moving);
    fake_now=1000; control(fake_now,10); assert(!moving); // Watchdog remains active.
  }
  boot(); init_up(); handle("STOP");
  const unsigned starts_before_reset=starts;
  speed[0]=220; // RESET after STOP also needs no wheel-speed settling delay.
  handle("LIFT RESET 3"); assert(!lift_faulted() && !lift_active() && starts==starts_before_reset);
  contains("id=3 phase=idle target=none estimate=unknown source=unknown");
  handle("LIFT RESET 3"); assert(starts==starts_before_reset); // Duplicate reset is idempotent.
  handle("LIFT UP 4"); contains("initialize_low_required"); assert(starts==starts_before_reset);
  handle("LIFT INIT 5"); handle("LIFT UP 6"); assert(lift_active() && starts==starts_before_reset+1);
  boot(); init_up(); tick(1351); handle("LIFT RESET 3");
  assert(lift_active() && !lift_faulted()); contains("recoverable_fault_required");
  boot(); handle("LIFT INIT 1"); start_ok=false; handle("LIFT UP 2"); handle("LIFT RESET 3");
  assert(lift_faulted()); contains("recoverable_fault_required");
  boot(); init_up(); finish_motion(600,2); handle("LIFT RESET 3");
  assert(!lift_faulted() && stops==0); contains("recoverable_fault_required");
  // Missing/reversed encoder progress does not synthesize a board fault.
  boot();
  for (uint32_t now=600; now<=5000; now+=100) {
    fake_now=now; handle("V 100 0 0"); control(now,10);
    assert(moving && !fault);
  }
  encoder_samples[0]=400; encoder_samples[1]=400;
  fake_now=5100; handle("V 100 0 0"); control(fake_now,10);
  assert(moving && !fault);
  fake_now=5500; control(fake_now,10); assert(!moving && !fault);
  handle("V 100 0 0"); assert(moving && !fault); // Stream-loss stop is not latched.
  handle("STOP"); assert(!moving && !fault);
  boot(); status(); contains("enc=0,0,0,0 boot="); contains("drive_fault=0");
  std::cout << "PASS: boot, manual init, exact endpoints, duplicate/busy requests, both interlocks, "
               "immediate STOP-to-lift with residual encoder speed, explicit stop, no lift deadline, "
               "voltage telemetry only, actual output completion, hardware API failure, "
               "no encoder stall fault, nonlatched stream-loss stop, malformed input, reboot\n";
}
