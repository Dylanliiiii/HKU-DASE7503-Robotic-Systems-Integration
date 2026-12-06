#include "motors.h"
#include "config.h"

// [A:运动控制]
static const uint8_t PIN_A[4] = {PIN_M1_A, PIN_M2_A, PIN_M3_A, PIN_M4_A};
static const uint8_t PIN_B[4] = {PIN_M1_B, PIN_M2_B, PIN_M3_B, PIN_M4_B};
static const float   DIR[4]   = {MOTOR_DIR_M1, MOTOR_DIR_M2, MOTOR_DIR_M3, MOTOR_DIR_M4};

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  // arduino-esp32 core 3.x: ledc 按引脚操作
  static bool pwm_init_pin(uint8_t pin, int ch) { (void)ch; return ledcAttach(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS); }
  static void pwm_write_pin(uint8_t pin, int ch, uint32_t duty) { (void)ch; ledcWrite(pin, duty); }
#else
  // arduino-esp32 core 2.x: ledc 按通道操作
  static bool pwm_init_pin(uint8_t pin, int ch) { if (!ledcSetup(ch, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS)) return false; ledcAttachPin(pin, ch); return true; }
  static void pwm_write_pin(uint8_t pin, int ch, uint32_t duty) { (void)pin; ledcWrite(ch, duty); }
#endif

static const int CH_A[4] = {0, 2, 4, 6};   // LEDC 通道 0~7
static const int CH_B[4] = {1, 3, 5, 7};
static const uint32_t DUTY_MAX = (1u << MOTOR_PWM_RES_BITS) - 1;

bool motors_init() {
  for (int i = 0; i < 4; ++i) {
    pinMode(PIN_A[i], OUTPUT);
    pinMode(PIN_B[i], OUTPUT);
    digitalWrite(PIN_A[i], LOW);
    digitalWrite(PIN_B[i], LOW);
  }
  bool ready = true;
  for (int i = 0; i < 4; i++) {
    ready &= pwm_init_pin(PIN_A[i], CH_A[i]);
    ready &= pwm_init_pin(PIN_B[i], CH_B[i]);
    pwm_write_pin(PIN_A[i], CH_A[i], 0);   // 上电必须输出 0
    pwm_write_pin(PIN_B[i], CH_B[i], 0);
  }
  return ready;
}

// 占空比映射: 非零指令叠加死区, 保证微弱指令也能克服静摩擦启动
static inline uint32_t duty_with_deadzone(float mag) {
  float dz = MOTOR_DEADZONE * DUTY_MAX;
  float d  = dz + mag * (DUTY_MAX - dz);
  if (d > (float)DUTY_MAX) d = DUTY_MAX;
  return (uint32_t)(d + 0.5f);
}

void motor_set_power(uint8_t i, float power) {
  if (i > 3) return;
  power *= DIR[i];
  if (power >  1.0f) power =  1.0f;
  if (power < -1.0f) power = -1.0f;

  if (power > 0.001f) {                    // 正转
    pwm_write_pin(PIN_A[i], CH_A[i], duty_with_deadzone(power));
    pwm_write_pin(PIN_B[i], CH_B[i], 0);
  } else if (power < -0.001f) {            // 反转
    pwm_write_pin(PIN_A[i], CH_A[i], 0);
    pwm_write_pin(PIN_B[i], CH_B[i], duty_with_deadzone(-power));
  } else {                                 // 停止(滑行)
    pwm_write_pin(PIN_A[i], CH_A[i], 0);
    pwm_write_pin(PIN_B[i], CH_B[i], 0);
  }
}

void motors_set_all(const float power[4]) {
  for (int i = 0; i < 4; i++) motor_set_power(i, power[i]);
}

void motor_brake(uint8_t i) {
  if (i >= 4) return;
  pwm_write_pin(PIN_A[i], CH_A[i], DUTY_MAX);
  pwm_write_pin(PIN_B[i], CH_B[i], DUTY_MAX);
}

void motors_stop(bool brake) {
  for (int i = 0; i < 4; i++) {
    if (brake) {
      motor_brake(i);
    } else {
      pwm_write_pin(PIN_A[i], CH_A[i], 0);          // 双低 = 滑行
      pwm_write_pin(PIN_B[i], CH_B[i], 0);
    }
  }
}
