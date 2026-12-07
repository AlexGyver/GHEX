#pragma once
// pins
#define GHEX_VSENS 35

#define GHEX_M1A 23
#define GHEX_M1B 32
#define GHEX_M2A 33
#define GHEX_M2B 25
#define GHEX_M3A 26
#define GHEX_M3B 27
#define GHEX_M4A 4
#define GHEX_M4B 16
#define GHEX_M5A 17
#define GHEX_M5B 5
#define GHEX_M6A 18
#define GHEX_M6B 19

#define GHEX_CLK 14
#define GHEX_MISO 12
#define GHEX_MOSI 13
#define GHEX_CS 15

#define GHEX_SCL 22
#define GHEX_SDA 21

#define GHEX_GPS_RX 1
#define GHEX_GPS_TX 3

// divider
#define GHEX_VREF 3.3
#define GHEX_DIV_R1 10000
#define GHEX_DIV_R2 (4700 / 2)

// time
#define PID_PRD 5
#define MOTION_PRD 10

// motors
constexpr bool motRev[] = {1, 1, 1, 0, 0, 0};
const int ticks_deadzone = 10;
const int min_pwm = 25;
const int max_pwm = 60;
const int hall_pwm = 80;
const float home_deg = 90 - 10;

// encoders
#define GHEX_OUTPUT_RPM 178UL
#define GHEX_GEAR_RATIO 56UL
#define GHEX_CPR (11UL * 4)
#define GHEX_ENC_SAMPLES 2
#define GHEX_SPI_FREQ 8000000

static constexpr int32_t GHEX_ENC_CPR = GHEX_GEAR_RATIO * GHEX_CPR;

static constexpr int32_t GHEX_OUTPUT_DEG_S = GHEX_OUTPUT_RPM * 6;

// частота квадратурных переходов
static constexpr int32_t GHEX_ENC_MAX_EDGE_HZ = GHEX_OUTPUT_RPM * GHEX_ENC_CPR / 60UL;

// период опроса
static constexpr int32_t GHEX_ENC_POLL_PRD = 1000000ul / GHEX_ENC_MAX_EDGE_HZ / GHEX_ENC_SAMPLES;

// halls
#define GHEX_HALL_ZONE 200
static constexpr int32_t GHEX_HALL_TIME = 60000ul * GHEX_HALL_ZONE / (GHEX_ENC_CPR * GHEX_OUTPUT_RPM);