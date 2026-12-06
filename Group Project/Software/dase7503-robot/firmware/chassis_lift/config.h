#pragma once

// Yahboom ESP32-S3 wiring, in order M1 front left, M2 rear left,
// M3 front right, M4 rear right. On this car M2 physically ran backwards
// during the forward trial, so invert both its drive and its encoder axis.
#define PIN_M1_A 4
#define PIN_M1_B 5
#define PIN_M1_EA 6
#define PIN_M1_EB 7
#define PIN_M2_A 15
#define PIN_M2_B 16
#define PIN_M2_EA 47
#define PIN_M2_EB 48
#define PIN_M3_A 9
#define PIN_M3_B 10
#define PIN_M3_EA 11
#define PIN_M3_EB 12
#define PIN_M4_A 13
#define PIN_M4_B 14
#define PIN_M4_EA 1
#define PIN_M4_EB 2
#define MOTOR_DIR_M1 (-1)
#define MOTOR_DIR_M2 (-1)
#define MOTOR_DIR_M3 1
#define MOTOR_DIR_M4 1
#define MOTOR_PWM_FREQ_HZ 25000
#define MOTOR_PWM_RES_BITS 8
#define MOTOR_DEADZONE 0.30f

constexpr int ENCODER_SIGN[4] = {-1, -1, 1, 1};
constexpr int PIN_SERVO_LIFT = 21; // S2, verified on the replacement ESP32-S3 board
constexpr int PIN_LED = 45;
constexpr int PIN_BATTERY = 3;
constexpr float WHEEL_DIAMETER_MM = 65.0f;
constexpr float COUNTS_PER_WHEEL_TURN = 1040.0f;
constexpr float MM_PER_COUNT = WHEEL_DIAMETER_MM * 3.1415926536f / COUNTS_PER_WHEEL_TURN;
