# firmware/measurements

STM32 펌웨어 실측 원본 파형(PulseView `.sr`).
노션 이슈·정리본에 수치로 인용한 캡처만 보관합니다(시행착오·핀 오접속 캡처는 제외).

- 장비: Happy House USB 로직 애널라이저 AN-1 (24MHz 8ch), PulseView (fx2lafw)
- 보드: Nucleo-F411RE, SYSCLK 16MHz (HSI)
- 열기: PulseView → File → Open. 채널 순서는 캡처마다 다르므로 아래 표를 기준으로 볼 것

## 파일 목록

### 20261228_eo22_pwm_pan_tilt.sr — TIM3 PWM 중립 출력 확인 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = TILT (PA7, Nucleo D11) / D1 = PAN (PA6, D12) / D2 = CTRL_TICK (PA8, D7) |
| 샘플링 | 4MHz, 5M samples (1.25초) |
| 펌웨어 | `feature/stm32-pwm-task` `<커밋 해시 기입>` — TIM3 PSC 15 / ARR 19999 / CCR preload ON, `main.c` USER CODE 2에서 CCR1 1572 · CCR2 1792 설정 후 PWM Start |
| 조건 | 서보 미연결 (STM 핀 출력만 측정) |
| 결과 | PAN 약 1571µs (듀티 7.860%) / TILT 약 1791µs (듀티 8.958%) / 주기 약 19.988ms / CTRL_TICK 평균 9.994ms |
| 비고 | 두 채널 상승 에지가 같은 시각 (TIM3 카운터 공유). 기대값 대비 약 −0.07%는 HSI 오차 수준 |

### 20261228_eo22_pwm_reset.sr — 리셋 직후 첫 PWM 펄스 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = LED_TICK (PA9, D8) / D1 = PAN (PA6, D12) / D2 = CTRL_TICK (PA8, D7) |
| 샘플링 | 4MHz, 10M samples (2.5초), 캡처 중 리셋 버튼 누름 |
| 펌웨어 | 위와 같음 |
| 결과 | 리셋 후 PAN 핀이 Low로 구동된 시점부터 첫 상승 에지까지 약 20.006ms → CCR preload로 첫 PWM 주기는 펄스 없음(CCR 초기값 0), 두 번째 주기부터 1572µs |
| 비고 | 리셋 버튼을 누르는 동안 모든 채널 High = 핀 Hi-Z 상태를 애널라이저가 High로 읽은 것(실제 신호 아님). 리셋 해제 → LedTask 첫 토글 약 3.6ms |

<!-- 12/21 캡처를 추가할 경우 아래 형식으로 (파일 이름은 실제 이름에 맞게 변경) -->

### 20261221_eo22_ctrl_period.sr — ControlTask 10ms 주기 기준선 (EO-22, 노션 pulse1)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = CTRL_TICK (PA8, D7) |
| 샘플링 | 1MHz, 10초 |
| 펌웨어 | 커밋 전 작업본 — ControlTask(High) `vTaskDelayUntil` 10ms + LedTask·UartTask(Normal), 서보 없음 |
| 결과 | 구간 평균 9.980ms, 표준편차 6.8µs, 최소/최대 9.941 / 10.020ms |

### 20261221_eo22_ctrl_led_delay.sr — tick 인터럽트와 ControlTask 지연 (EO-22, 노션 pulse4)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = CTRL_TICK (PA8, D7) / D1 = LED_TICK (PA9, D8) |
| 펌웨어 | 커밋 전 작업본 — LedTask에 LED_TICK 토글 추가 |
| 결과 | 이벤트 20회 모두 ControlTask 먼저 실행. 같은 tick에 깨어나는 태스크 2개 +11.5µs, 3개 +22.9µs, 평소 p99 +9µs |

## 추가 규칙

- 파일 이름: `YYYYMMDD_<이슈>_<측정 대상>.sr`
- 항목마다 채널 매핑 / 샘플링 / 펌웨어 커밋 / 조건 / 핵심 수치를 적을 것
- 한 파일이 수 MB를 넘으면 커밋 전에 보관 여부를 다시 판단
