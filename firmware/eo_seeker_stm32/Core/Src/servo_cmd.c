#include "servo_cmd.h"

/* PCA9685 실측 캘리브레이션 (firmware/measurements/20261228_eo22_pca9685_pulse.sr)
 * 1 tick = 4.782us, 2.275 tick/deg  ->  10.879 us/deg */
#define US_PER_DEG_X1000   10879
#define NEUTRAL_CDEG        9000
#define CDEG_MIN               0
#define CDEG_MAX           18000

#define PAN_NEUTRAL_US      1540
#define PAN_MIN_US           689   /* 오른쪽 한계 (tick 144) */
#define PAN_MAX_US          2391   /* 왼쪽 한계  (tick 500) */
#define TILT_NEUTRAL_US     1755
#define TILT_MIN_US         1038   /* 위쪽 한계  (tick 217) */
#define TILT_MAX_US         1994   /* 아래쪽 한계 (tick 417) */

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* 중립 기준 각도 차(0.01°) → µs 차. 입력을 먼저 0~180°로 제한해 곱셈 오버플로를 막음 */
static int32_t delta_us(int32_t cdeg)
{
    int32_t d = clamp_i32(cdeg, CDEG_MIN, CDEG_MAX) - NEUTRAL_CDEG;
    return (d * US_PER_DEG_X1000) / 100000;   /* 0으로 버림, 오차 1µs 미만 */
}

/* 팬: 각도 증가 = 오른쪽 = µs 감소 (Pi ServoOutput invert=true와 같은 방향) */
uint16_t ServoCmd_PanToUs(int32_t pan_cdeg)
{
    return (uint16_t)clamp_i32(PAN_NEUTRAL_US - delta_us(pan_cdeg), PAN_MIN_US, PAN_MAX_US);
}

/* 틸트: 각도 증가 = 아래쪽 = µs 증가 */
uint16_t ServoCmd_TiltToUs(int32_t tilt_cdeg)
{
    return (uint16_t)clamp_i32(TILT_NEUTRAL_US + delta_us(tilt_cdeg), TILT_MIN_US, TILT_MAX_US);
}
