#include "encoders.h"
#include "config.h"
#include "soc/gpio_struct.h"

// [A:运动控制] 正交解码状态表: 索引 = (上次AB << 2) | 本次AB
// 序列 00->01->11->10->00 计 +1(反向计 -1), 双跳变计 0(容错)
static const int8_t QDELTA[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

struct EncState {
  uint8_t pinA, pinB;
  volatile int32_t count;
  uint8_t last;
};

static EncState   g_enc[4];
static int64_t    g_accum[4];
static int32_t    g_last_read[4];
static portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;

static inline int IRAM_ATTR fast_read(uint8_t pin) {
  if (pin < 32) return (GPIO.in >> pin) & 1;          // GPIO0-31
  return (GPIO.in1.val >> (pin - 32)) & 1;            // GPIO32-48
}

static void IRAM_ATTR enc_isr(void* arg) {
  EncState* e = (EncState*)arg;
  uint8_t st = (fast_read(e->pinA) << 1) | fast_read(e->pinB);
  e->count += QDELTA[(e->last << 2) | st];
  e->last = st;
}

void encoders_init() {
  const uint8_t pinsA[4] = {PIN_M1_EA, PIN_M2_EA, PIN_M3_EA, PIN_M4_EA};
  const uint8_t pinsB[4] = {PIN_M1_EB, PIN_M2_EB, PIN_M3_EB, PIN_M4_EB};
  for (int i = 0; i < 4; i++) {
    g_enc[i].pinA  = pinsA[i];
    g_enc[i].pinB  = pinsB[i];
    g_enc[i].count = 0;
    pinMode(pinsA[i], INPUT);
    pinMode(pinsB[i], INPUT);
    g_enc[i].last = (fast_read(pinsA[i]) << 1) | fast_read(pinsB[i]);
    attachInterruptArg(digitalPinToInterrupt(pinsA[i]), enc_isr, &g_enc[i], CHANGE);
    attachInterruptArg(digitalPinToInterrupt(pinsB[i]), enc_isr, &g_enc[i], CHANGE);
  }
}

void encoders_poll(int64_t out_accum[4]) {
  for (int i = 0; i < 4; i++) {
    int32_t now;
    portENTER_CRITICAL(&g_enc_mux);
    now = g_enc[i].count;
    portEXIT_CRITICAL(&g_enc_mux);
    // int32 差值展开成 int64 累计(即使 ISR 计数回绕也正确)
    g_accum[i] += (int64_t)(now - g_last_read[i]);
    g_last_read[i] = now;
    out_accum[i] = g_accum[i];
  }
}
