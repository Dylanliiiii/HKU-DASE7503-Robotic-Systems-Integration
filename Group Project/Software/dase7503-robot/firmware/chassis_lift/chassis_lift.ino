// Receives a continuous body-velocity stream from the Raspberry Pi via USB.
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_random.h>
#include "lift.h"
#include "config.h"
#include "encoders.h"
#include "motors.h"
#include "pid.h"
#include "velocity.h"

static BodyCommand cmd{};
static bool ready, moving, fault;
static uint32_t last_command, battery_mv;
static uint32_t board_boot_id;
static int64_t previous[4]{}, counts[4]{};
static uint32_t started_at[4]{};
static float target[4]{}, speed[4]{};
static int direction[4]{};
static PIDState pid[4];

static void stop_drive() {
  cmd = {};
  moving = false;
  if (ready) motors_stop(false);
  digitalWrite(PIN_LED, LOW);
  for (int i=0; i<4; ++i) { target[i]=0; direction[i]=0; pid[i]={0.06f,0.15f,0,0,0}; }
}
static uint32_t battery() {
  // Voltage is telemetry only; software does not gate or stop motion by voltage.
  uint32_t sum=0;
  for (int i=0; i<8; ++i) sum+=analogReadMilliVolts(PIN_BATTERY);
  return sum*403/800;
}
static void control(uint32_t now, uint32_t dt_ms) {
  encoders_poll(counts);
  const float dt=0.001f*dt_ms;
  for (int i=0; i<4; ++i) {
    float sample=(counts[i]-previous[i])*ENCODER_SIGN[i]*MM_PER_COUNT/dt;
    previous[i]=counts[i];
    speed[i] += .35f*(sample-speed[i]);
  }
  if (!moving) return;
  // Transport loss clears the old velocity without latching a wheel fault.
  // A later fresh V command can resume; this is not a mission deadline.
  if (!commandFresh(now,last_command)) { stop_drive(); return; }
  float goal[4], power[4]{};
  mixWheels(cmd,goal);
  for (int i=0; i<4; ++i) {
    const float before=target[i];
    const float step=MAX_WHEEL_ACCEL_MM_S2*dt;
    target[i] += fmaxf(-step,fminf(step,goal[i]-before));
    if (target[i]*before<0) target[i]=0;
    const int sign=(target[i]>3.0f)-(target[i]<-3.0f);
    if (sign!=direction[i]) {
      direction[i]=sign;
      started_at[i]=now;
      pid[i]={.06f,.15f,0,0,0};
    }
    if (!sign) continue;
    const float magnitude=fabsf(target[i]);
    const float ff=.18f+.18f*fminf(magnitude/60.0f,1.45f);
    const float fb=pid_step(pid[i],magnitude/(WHEEL_DIAMETER_MM*.5f),
                            speed[i]*sign/(WHEEL_DIAMETER_MM*.5f),dt,.60f);
    float effort=fmaxf(0,fminf(.70f,ff+fb));
    if (now-started_at[i]<=145 && fabsf(speed[i])<12) effort=fmaxf(.50f,effort);
    power[i]=sign*effort;
  }
  motors_set_all(power);
}
static bool chassis_drive_stopped() {
  if (!ready || moving || fault || !isZero(cmd)) return false;
  // STOP clears moving/cmd/targets immediately. Filtered encoder speed can
  // retain the previous motion after motor output is off; it is telemetry,
  // not an extra lift waiting condition or an active-lift fault trigger.
  for (int i=0; i<4; ++i) if (target[i]!=0) return false;
  return true;
}
static void status() {
  Serial.printf("STATE mv=%lu active=%d fault=%d cmd=%d,%d,%d t=%.0f,%.0f,%.0f,%.0f "
                "speed=%.0f,%.0f,%.0f,%.0f s1=%d enc=%lld,%lld,%lld,%lld boot=%lu drive_fault=%d\n",(unsigned long)battery_mv,moving,fault || lift_faulted(),
                cmd.x_mm_s,cmd.y_mm_s,cmd.yaw_mrad_s,target[0],target[1],target[2],target[3],
                speed[0],speed[1],speed[2],speed[3],gpio_get_level(GPIO_NUM_8),
                (long long)(counts[0]*ENCODER_SIGN[0]), (long long)(counts[1]*ENCODER_SIGN[1]),
                (long long)(counts[2]*ENCODER_SIGN[2]), (long long)(counts[3]*ENCODER_SIGN[3]),
                (unsigned long)board_boot_id,fault);
  lift_status();
}
static void handle(const char* line) {
  if (!strcmp(line,"ID")) { Serial.println(ready?"DASE7503-PI-KEYS-5 READY":"DASE7503-PI-KEYS-5 FAULT"); return; }
  if (!strcmp(line,"STATUS")) { status(); return; }
  if (!strcmp(line,"STOP")) { stop_drive(); lift_stop("global_stop"); fault=false; return; }
  lift_tick(millis(),chassis_drive_stopped());
  if (lift_command(line)) return;
  char kind[6], extra; BodyCommand v{};
  if (sscanf(line,"%5s %d %d %d %c",kind,&v.x_mm_s,&v.y_mm_s,&v.yaw_mrad_s,&extra)!=4 ||
      !validCommand(v)) { stop_drive(); lift_stop("malformed_command"); return; }
  if (!strcmp(kind,"PLAN")) {
    float w[4]; mixWheels(v,w);
    Serial.printf("PLAN %d %d %d -> %.1f %.1f %.1f %.1f\n",v.x_mm_s,v.y_mm_s,v.yaw_mrad_s,w[0],w[1],w[2],w[3]);
    return;
  }
  if (strcmp(kind,"V") || isZero(v)) { stop_drive(); if (isZero(v)) fault=false; return; }
  if (!ready || fault || lift_active() || lift_faulted()) { stop_drive(); return; }
  cmd=v; moving=true; last_command=millis(); digitalWrite(PIN_LED,HIGH);
}
void setup() {
  pinMode(8, OUTPUT); digitalWrite(8, LOW); // Unused S1 stays inactive.
  board_boot_id = esp_random();
  const bool lift_ready = lift_init(board_boot_id);
  pinMode(PIN_LED,OUTPUT);
  const bool motors_ready=motors_init(); ready=motors_ready && lift_ready; encoders_init(); encoders_poll(previous);
  Serial.begin(115200); analogSetPinAttenuation(PIN_BATTERY,ADC_11db);
  battery_mv=battery(); stop_drive();
}
void loop() {
  static uint32_t last_step, last_battery, last_status;
  static char line[52]; static size_t used=0; static bool discard=false;
  const uint32_t now=millis();
  if (now-last_battery>=40) { battery_mv=battery(); last_battery=now; }
  if (now-last_step>=10) { control(now,now-last_step); last_step=now; }
  lift_tick(now,chassis_drive_stopped());
  for (int budget=0; budget<100 && Serial.available(); ++budget) {
    const int c=Serial.read();
    if (c=='\r') continue;
    if (c=='\n') {
      line[used]=0;
      if (discard) { stop_drive(); lift_stop("malformed_command"); } else handle(line);
      used=0; discard=false;
    } else if (c<32 || c>126 || used>=sizeof(line)-1) discard=true;
    else if (!discard) line[used++]=static_cast<char>(c);
  }
  if (now-last_status>=200) { status(); last_status=now; }
  delay(1);
}
