#include <gtest/gtest.h>
#include "control/ControlCommand.hpp"

TEST(ControlCommandTest, SequentialBehavior) {
    ControlCommand ctrl(0.02, 0.02, 0.002, 0.002);

    // 1. 표적이 화면 중앙(320,240)에 있으면 데드존(±10px) 안이라 각도가
    //    초기값(90도)에서 그대로 유지되어야 함
    ServoCommand centered = ctrl.calculateCommand(320.0, 240.0, "TRACK");
    EXPECT_NEAR(centered.pan_cmd, 90.0, 1e-6);
    EXPECT_NEAR(centered.tilt_cmd, 90.0, 1e-6);

    // 2. 표적이 화면 중앙보다 오른쪽(x가 큼)에 있으면 Pan 각도가 증가해야 함
    ServoCommand rightOffset = ctrl.calculateCommand(420.0, 240.0, "TRACK");
    EXPECT_GT(rightOffset.pan_cmd, centered.pan_cmd);

    // 3. TRACK/REACQUIRE가 아닌 상태(SEARCH, LOST 등)에서는 모터를 급격히
    //    구동하지 않고 방금 각도를 그대로 유지해야 함
    ServoCommand held = ctrl.calculateCommand(0.0, 0.0, "LOST");
    EXPECT_NEAR(held.pan_cmd, rightOffset.pan_cmd, 1e-6);
    EXPECT_NEAR(held.tilt_cmd, rightOffset.tilt_cmd, 1e-6);

    // 4. 극단적으로 큰 오차를 반복해서 넣으면 Pan 각도가 상한(180도)에서
    //    clamp되어야 함
    ServoCommand clamped{0.0, 0.0};
    for (int i = 0; i < 50; ++i) {
        clamped = ctrl.calculateCommand(10000.0, 240.0, "TRACK");
    }
    EXPECT_NEAR(clamped.pan_cmd, 180.0, 1e-6);
}

// 회전 속도 제한: 한 프레임 변화량이 rate × dt를 넘지 않아야 하고, 제한보다 작은 변화는 그대로 통과해야 함
TEST(ControlCommandTest, RateLimit) {
    ControlCommand ctrl(0.01, 0.01, 0.0, 0.0);
    ctrl.setRateLimit(20.0);  // 20°/s

    // 큰 오차: P 출력은 수십 도지만 20°/s × 0.05s = 1.0°로 제한
    ServoCommand big = ctrl.calculateCommand(10000.0, 240.0, "TRACK", 0.05);
    EXPECT_NEAR(big.pan_cmd, 91.0, 1e-9);

    // 작은 오차: 80px × 0.01 = 0.8° < 1.0° → 제한 없이 그대로
    ServoCommand small = ctrl.calculateCommand(400.0, 240.0, "TRACK", 0.05);
    EXPECT_NEAR(small.pan_cmd, 91.8, 1e-9);

    // dt를 주지 않으면(기본 0) 제한 미적용 → 기존 동작과 동일
    ControlCommand noLimit(0.01, 0.01, 0.0, 0.0);
    noLimit.setRateLimit(20.0);
    ServoCommand free = noLimit.calculateCommand(420.0, 240.0, "TRACK");
    EXPECT_NEAR(free.pan_cmd, 91.0, 1e-9);  // 100px × 0.01
}

// [LOS 모드] 지향각 보상 좌표 기반 제어
TEST(ControlCommandTest, LosMode) {
    // k = 16 px/°, 이득 4/s, 시작 각도 90°
    ControlCommand ctrl(0.01, 0.01, 0.0, 0.0);
    ctrl.setPixelsPerDegree(16.0);
    ctrl.setLosGain(4.0);

    // 1. 표적이 조준점에 있으면(world = 조준점 + k·현재각) 움직이지 않음
    ServoCommand still = ctrl.calculateCommandLos(320.0 + 16.0 * 90.0, 240.0 + 16.0 * 90.0, "TRACK", 0.05);
    EXPECT_NEAR(still.pan_cmd, 90.0, 1e-9);
    EXPECT_NEAR(still.tilt_cmd, 90.0, 1e-9);

    // 2. 목표가 +10°(160px) → 한 프레임 이동 = 4 × 10 × 0.05 = 2°
    ServoCommand step = ctrl.calculateCommandLos(480.0 + 16.0 * 90.0, 240.0 + 16.0 * 90.0, "TRACK", 0.05);
    EXPECT_NEAR(step.pan_cmd, 92.0, 1e-9);

    // 3. 같은 world 좌표를 계속 주면(정지 표적, 지연 보상된 측정) 목표 100°로 수렴하고 넘지 않음
    ServoCommand last{0.0, 0.0};
    for (int i = 0; i < 200; ++i) last = ctrl.calculateCommandLos(480.0 + 16.0 * 90.0, 240.0 + 16.0 * 90.0, "TRACK", 0.05);
    EXPECT_LE(last.pan_cmd, 100.0 + 1e-9);
    EXPECT_GT(last.pan_cmd, 100.0 - 10.0 / 16.0 - 1e-9);  // 데드존(10px = 0.625°) 안에서 멈춤

    // 4. 속도 제한: 20°/s × 0.05s = 1°
    ControlCommand lim(0.01, 0.01, 0.0, 0.0);
    lim.setPixelsPerDegree(16.0);
    lim.setLosGain(4.0);
    lim.setRateLimit(20.0);
    ServoCommand r = lim.calculateCommandLos(480.0 + 16.0 * 90.0, 240.0 + 16.0 * 90.0, "TRACK", 0.05);
    EXPECT_NEAR(r.pan_cmd, 91.0, 1e-9);

    // 5. LOST에서는 유지
    ServoCommand held = lim.calculateCommandLos(0.0, 0.0, "LOST", 0.05);
    EXPECT_NEAR(held.pan_cmd, 91.0, 1e-9);
}
