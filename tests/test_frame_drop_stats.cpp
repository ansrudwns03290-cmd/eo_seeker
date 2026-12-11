#include <gtest/gtest.h>
#include "common/FrameDropStats.hpp"

// 라이브 드롭률 추정(estimateFrameDrops) 단위테스트: 카메라 30fps 고정 전제

TEST(FrameDropStatsTest, NoDropWhenEveryFrameRead) {
    // 30프레임을 33.33ms 간격으로 모두 읽음: 첫~마지막 경과 29 x 33.33 = 966.7ms
    auto e = estimateFrameDrops(0.0, 29 * 1000.0 / 30.0, 30, 30.0);
    EXPECT_EQ(e.expected, 30);
    EXPECT_EQ(e.dropped, 0);
    EXPECT_DOUBLE_EQ(e.drop_rate, 0.0);
}

TEST(FrameDropStatsTest, HalfDroppedWhenReadingEveryOtherFrame) {
    // 66.7ms마다 읽음(처리 지연으로 한 장씩 버려짐): 15장 읽는 동안 카메라는 29장 생성
    auto e = estimateFrameDrops(0.0, 14 * 2 * 1000.0 / 30.0, 15, 30.0);
    EXPECT_EQ(e.expected, 29);
    EXPECT_EQ(e.dropped, 14);
    EXPECT_NEAR(e.drop_rate, 14.0 / 29.0, 1e-9);
}

TEST(FrameDropStatsTest, SmallEndpointJitterIsRoundedAway) {
    // read 반환 시각 지터(+5ms)는 반올림으로 흡수되어 드롭으로 세지 않음
    auto e = estimateFrameDrops(0.0, 29 * 1000.0 / 30.0 + 5.0, 30, 30.0);
    EXPECT_EQ(e.dropped, 0);
}

TEST(FrameDropStatsTest, NeverNegative) {
    // 경과시간이 짧게 측정돼 기대값 < 읽은 수가 되어도 드롭은 0
    auto e = estimateFrameDrops(0.0, 900.0, 30, 30.0);
    EXPECT_EQ(e.dropped, 0);
    EXPECT_GE(e.drop_rate, 0.0);
}

TEST(FrameDropStatsTest, InvalidInputReturnsZero) {
    EXPECT_EQ(estimateFrameDrops(0.0, 1000.0, 0, 30.0).expected, 0);
    EXPECT_EQ(estimateFrameDrops(0.0, 1000.0, 10, 0.0).expected, 0);
    EXPECT_EQ(estimateFrameDrops(1000.0, 0.0, 10, 30.0).expected, 0);
}
