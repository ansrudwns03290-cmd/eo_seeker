# firmware/measurements

STM32 펌웨어·구동부 실측 원본 파형(PulseView `.sr`, 세션 설정 `.pvs`).
노션 이슈·정리본에 수치로 인용한 캡처만 보관합니다(시행착오·핀 오접속 캡처는 제외).

- 장비: Happy House USB 로직 애널라이저 AN-1 (24MHz 8ch), PulseView (fx2lafw)
- 보드: Nucleo-F411RE, SYSCLK 16MHz (HSI)
- 열기: PulseView → File → Open (`.sr`). 같은 이름의 `.pvs`를 열면 채널 이름·디코더 설정이 복원됨
- 채널 순서는 캡처마다 다르므로 아래 표를 기준으로 볼 것

## 파일 목록

### 20261228_eo22_pwm_pan_tilt.sr — TIM3 PWM 중립 출력 확인 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = TILT (PA7, Nucleo D11) / D1 = PAN (PA6, D12) / D2 = CTRL_TICK (PA8, D7) |
| 샘플링 | 4MHz, 5M samples (1.25초) |
| 펌웨어 | `feature/stm32-pwm-task` `51f9e9c` — TIM3 PSC 15 / ARR 19999 / CCR preload ON, `main.c` USER CODE 2에서 CCR1 1572 · CCR2 1792(추정값) 설정 후 PWM Start |
| 조건 | 서보 미연결 (STM 핀 출력만 측정) |
| 결과 | PAN 약 1571µs / TILT 약 1791µs / PWM 주기 19.991ms(−0.043%) / CTRL_TICK 평균 9.996ms(−0.043%) |
| 비고 | 두 채널 상승 에지가 같은 시각 (TIM3 카운터 공유). PWM과 CTRL_TICK 오차가 같음 → 편차는 태스크가 아니라 클록 |

### 20261228_eo22_pwm_reset.sr — 리셋 직후 첫 PWM 펄스 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = LED_TICK (PA9, D8) / D1 = PAN (PA6, D12) / D2 = CTRL_TICK (PA8, D7) |
| 샘플링 | 4MHz, 10M samples (2.5초), 캡처 중 리셋 버튼 누름 |
| 펌웨어 | `51f9e9c` (위와 같음) |
| 결과 | 리셋 후 PAN 핀이 Low로 구동된 시점부터 첫 상승 에지까지 약 20.006ms → CCR preload로 첫 PWM 주기는 펄스 없음(CCR 초기값 0), 두 번째 주기부터 설정값. PWM·CTRL_TICK 오차 모두 −0.032% |
| 비고 | 리셋 버튼을 누르는 동안 모든 채널 High = 핀 Hi-Z 상태를 애널라이저가 High로 읽은 것(실제 신호 아님). 리셋 해제 → LedTask 첫 토글 약 3.6ms |

### 20261228_eo22_pca9685_pulse.sr — PCA9685 출력 펄스폭 실측, µs 캘리브레이션 근거 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = PCA ch0 (PAN) PWM 핀 / D1 = PCA ch1 (TILT) PWM 핀 / D2 = STM CTRL_TICK (PA8, D7) — 계측기 오차 확인용 기준 신호 |
| 샘플링 | 1MHz, 10M samples (10초) |
| 출력원 | Pi `build/test_servo_output` (Pi 코드는 main `b77f93d`와 동일), 1초 간격으로 중립 → 팬 한계 2개 → 틸트 한계 2개 → 중립. STM 펌웨어 `51f9e9c` |
| 조건 | 서보 미연결 (PCA 출력 핀만 측정) |
| 결과 | PCA 주기 19.586ms (prescale 121 이론값 19.988ms 대비 −2.01%). 펄스폭 = 4.782µs × tick (절편 약 0, 잔차 < 0.1µs) |
| 실측 표 | 팬 tick 322 / 144 / 500 → 1540 / 689 / 2391µs, 틸트 tick 367 / 217 / 417 → 1755 / 1038 / 1994µs |
| 비고 | 같은 캡처의 CTRL_TICK 오차 −0.21% → 계측기 오차는 약 0.2% 이하, PCA 2%는 PCA 내부 발진기 쪽. STM `main.c` 중립을 1540 / 1755로 변경하는 근거 |

### 20261229_eo22_pwm_neutral.sr — 실측 중립값(1540 / 1755) 반영 후 PWM 확인 (EO-22)

| 항목 | 내용 |
|---|---|
| 채널 | D0 = TILT (PA7, Nucleo D11) / D1 = PAN (PA6, D12) / D2 = CTRL_TICK (PA8, D7) |
| 샘플링 | 4MHz, 5M samples (1.25초) |
| 펌웨어 | `<커밋 해시 기입>` — `main.c` CCR1 1540 · CCR2 1755 (PCA9685 실측 중립) |
| 조건 | 서보 미연결 (STM 핀 출력만 측정) |
| 결과 | PAN 1539.25µs / TILT 1754.25µs (설정 대비 −0.05%), PWM 주기 19.991ms(−0.045%), CTRL_TICK 약 9.996ms. 두 채널 상승 에지 동시 |
| 비고 | 같은 날 몇 분 전 캡처(미보관)는 세 신호 모두 +0.07% → STM HSI·계측기 시계 비율이 캡처마다 변함, 펄스폭 영향 ±1µs 수준 |

## 추가 규칙

- 파일 이름: `YYYYMMDD_<이슈>_<측정 대상>.sr` (세션 설정은 같은 이름의 `.pvs`)
- 항목마다 채널 매핑 / 샘플링 / 펌웨어 커밋 / 조건 / 핵심 수치를 적을 것
- 계측기 오차를 판단해야 하는 측정은 기대값을 아는 기준 신호(CTRL_TICK 등)를 같은 캡처에 함께 찍을 것
- 한 파일이 수 MB를 넘으면 커밋 전에 보관 여부를 다시 판단