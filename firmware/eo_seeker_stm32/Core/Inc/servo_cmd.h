#ifndef SERVO_CMD_H
#define SERVO_CMD_H

#include <stdint.h>
#include "FreeRTOS.h"

/* 목표 각도 명령 (D4). 단위 0.01° — 9000 = 90.00° = 중립 */
typedef struct {
    int32_t    pan_cdeg;   /* 증가 = 오른쪽 */
    int32_t    tilt_cdeg;  /* 증가 = 아래쪽 */
    TickType_t rx_tick;    /* 명령이 큐에 들어간 시각 (D6 안전 정지 판정에 사용 예정) */
} ServoCmd;

/* 각도(0.01°) → 펄스폭(µs), 기계 한계로 클램프 */
uint16_t ServoCmd_PanToUs(int32_t pan_cdeg);
uint16_t ServoCmd_TiltToUs(int32_t tilt_cdeg);

#endif /* SERVO_CMD_H */
