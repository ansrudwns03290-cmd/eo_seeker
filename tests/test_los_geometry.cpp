#include <gtest/gtest.h>
#include <cmath>
#include "control/LosGeometry.hpp"

using namespace losgeom;

// 표적이 영상 중심에 있으면 시선각 = 촬영 시점 지향각
TEST(LosGeometry, CenterEqualsPointingAngle) {
    EXPECT_DOUBLE_EQ(losAngleDeg(90.0, 320.0, 320.0, 959.0), 90.0);
    EXPECT_DOUBLE_EQ(losAngleDeg(78.77, 240.0, 240.0, 959.0), 78.77);
}

// 중심에서 f만큼 떨어지면 atan(1) = 45°
TEST(LosGeometry, OffsetEqualToFocalIs45Degrees) {
    EXPECT_NEAR(losAngleDeg(90.0, 320.0 + 959.0, 320.0, 959.0), 135.0, 1e-9);
    EXPECT_NEAR(losAngleDeg(90.0, 320.0 - 959.0, 320.0, 959.0), 45.0, 1e-9);
}

// 부호: 화면 오른쪽(+) 표적은 지향각보다 큰 각도. 작은 각도에서는 px/°≈f·tan(1°) 선형 근사와 일치
TEST(LosGeometry, SignAndSmallAngleApproximation) {
    const double f = 959.0;
    const double px_per_deg = f * std::tan(1.0 * 3.14159265358979323846 / 180.0);  // 약 16.74
    EXPECT_GT(losAngleDeg(90.0, 330.0, 320.0, f), 90.0);
    EXPECT_LT(losAngleDeg(90.0, 310.0, 320.0, f), 90.0);
    EXPECT_NEAR(losAngleDeg(90.0, 320.0 + px_per_deg, 320.0, f), 91.0, 1e-3);
}

// 시선각속도: world 속도(px/s) ÷ k
TEST(LosGeometry, RateConversion) {
    EXPECT_DOUBLE_EQ(losRateDegPerSec(32.0, 16.0), 2.0);
    EXPECT_DOUBLE_EQ(losRateDegPerSec(-16.0, 16.0), -1.0);
    EXPECT_DOUBLE_EQ(losRateDegPerSec(0.0, 16.0), 0.0);
}
