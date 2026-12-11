#include <gtest/gtest.h>
#include "target_tracking/KcfGeometry.hpp"

using namespace kcfgeom;

namespace {
bool isSmooth(int n) {
    for (int p : {2, 3, 5}) while (n % p == 0) n /= p;
    return n == 1;
}
cv::Point2f center(const cv::Rect& r) { return {r.x + r.width / 2.0f, r.y + r.height / 2.0f}; }
} // namespace

// --- computeScale: s = min(정책 배율, 96 / 긴 변), 정책: 소형 2 / 면적>6400 0.5 / 그 외 1 ---
TEST(KcfGeometry, ScaleLargeTargetHalf) {
    EXPECT_FLOAT_EQ(computeScale({135, 144}, false), 0.5f);          // 96/144=0.667 > 0.5
    EXPECT_FLOAT_EQ(computeScale({163, 177}, false), 0.5f);          // 96/177=0.542 > 0.5
}
TEST(KcfGeometry, ScaleCapsVeryLargeTarget) {
    EXPECT_FLOAT_EQ(computeScale({300, 250}, false), 96.0f / 300.0f); // 상한이 0.5보다 우선
}
TEST(KcfGeometry, ScaleMediumTargetKeepsFullResolution) {
    EXPECT_FLOAT_EQ(computeScale({70, 70}, false), 1.0f);            // 면적 4900 <= 6400
    EXPECT_FLOAT_EQ(computeScale({80, 80}, false), 1.0f);            // 경계: 6400은 0.5 아님
    EXPECT_FLOAT_EQ(computeScale({81, 80}, false), 0.5f);
}
TEST(KcfGeometry, ScaleSmallModeUpscalesUpToTwo) {
    EXPECT_FLOAT_EQ(computeScale({20, 16}, true), 2.0f);
    EXPECT_FLOAT_EQ(computeScale({55, 50}, true), 96.0f / 55.0f);   // 상한이 우선
}
TEST(KcfGeometry, ScaleCapWinsForTallSmallTarget) {
    EXPECT_FLOAT_EQ(computeScale({50, 150}, true), 96.0f / 150.0f);
}

// --- snapSmooth ---
TEST(KcfGeometry, SnapNearestSmoothWithinCap) {
    EXPECT_EQ(snapSmooth(47), 48);
    EXPECT_EQ(snapSmooth(37), 36);
    EXPECT_EQ(snapSmooth(13), 12);   // 12와 15 중 가까운 쪽
    EXPECT_EQ(snapSmooth(7), 8);     // 6과 8 동점 -> 큰 쪽
    EXPECT_EQ(snapSmooth(89), 90);   // 89(소수) -> 90
    EXPECT_EQ(snapSmooth(120), 96);  // 상한 초과 금지
    EXPECT_EQ(snapSmooth(0), 1);
}
TEST(KcfGeometry, SnapAlwaysSmoothForAllInputs) {
    for (int v = 1; v <= 200; ++v) {
        int s = snapSmooth(v);
        EXPECT_TRUE(isSmooth(s)) << v;
        EXPECT_LE(s, kMaxSide) << v;
    }
}

// --- toKcfBox: 크기는 2·3·5 곱, 중심 고정 ---
TEST(KcfGeometry, KcfBoxKeepsCenterAndSmoothSize) {
    cv::Rect orig(200, 150, 157, 191);                 // 실험 2의 소수 ROI
    float s = computeScale(orig.size(), false);
    cv::Size kcfFrame(static_cast<int>(640 * s), static_cast<int>(480 * s));
    cv::Rect k = toKcfBox(orig, s, kcfFrame);

    EXPECT_TRUE(isSmooth(k.width));
    EXPECT_TRUE(isSmooth(k.height));
    EXPECT_LE(std::max(k.width, k.height), kMaxSide);
    cv::Point2f c = center(orig) * s;
    EXPECT_NEAR(center(k).x, c.x, 0.5f);               // 반올림 오차 이내
    EXPECT_NEAR(center(k).y, c.y, 0.5f);
}
TEST(KcfGeometry, KcfBoxShiftedInsideFrameKeepsSize) {
    cv::Rect orig(-20, 0, 100, 100);                   // 왼쪽 경계 밖
    float s = computeScale(orig.size(), false);
    cv::Rect k = toKcfBox(orig, s, {static_cast<int>(640 * s), static_cast<int>(480 * s)});
    EXPECT_EQ(k.x, 0);
    EXPECT_TRUE(isSmooth(k.width));
}

// --- [EO-39 후보 2] boxScale: 크기만 줄고 중심·해상도(배율)는 그대로 ---
TEST(KcfGeometry, BoxScaleShrinksSizeKeepsCenter) {
    cv::Rect orig(200, 150, 140, 178);                 // move_h_slow 실측 ROI (로그: kcf box 72x90)
    float s = computeScale(orig.size(), false);        // 면적 > 6400 -> 0.5
    cv::Size kcfFrame(static_cast<int>(640 * s), static_cast<int>(480 * s));
    cv::Rect full  = toKcfBox(orig, s, kcfFrame);
    cv::Rect small = toKcfBox(orig, s, kcfFrame, kMaxSide, kSearchBoxScale);

    EXPECT_EQ(full.size(),  cv::Size(72, 90));         // 기존 동작 (boxScale 기본값 1.0)
    EXPECT_EQ(small.size(), cv::Size(64, 80));         // 70x89 * 0.9 = 63x80 -> 스냅 64x80
    EXPECT_TRUE(isSmooth(small.width));
    EXPECT_TRUE(isSmooth(small.height));
    EXPECT_NEAR(center(small).x, center(full).x, 1.0f);
    EXPECT_NEAR(center(small).y, center(full).y, 1.0f);
}
// --- [EO-39 후보 3] snapSmoothFloor: 이하 최댓값 ---
TEST(KcfGeometry, SnapFloorNeverRoundsUp) {
    EXPECT_EQ(snapSmoothFloor(86), 81);   // 가까운 값이면 90
    EXPECT_EQ(snapSmoothFloor(89), 81);
    EXPECT_EQ(snapSmoothFloor(90), 90);   // 이미 2·3·5 곱이면 그대로
    EXPECT_EQ(snapSmoothFloor(73), 72);
    EXPECT_EQ(snapSmoothFloor(120), 96);  // 상한 초과 금지
    EXPECT_EQ(snapSmoothFloor(0), 1);
    for (int v = 1; v <= kMaxSide; ++v) {
        int f = snapSmoothFloor(v);
        EXPECT_LE(f, v);
        EXPECT_TRUE(isSmooth(f));
    }
}
// 상한(긴 변 96)에 걸린 큰 표적: 0.9배 축소분이 스냅 올림으로 되돌려지지 않아야 함
TEST(KcfGeometry, SnapFloorKeepsShrinkAtCap) {
    cv::Rect orig(200, 150, 200, 188);                 // 96/200 = 0.48 < 0.5 -> 상한 배율
    float s = computeScale(orig.size(), false);
    cv::Size kcfFrame(static_cast<int>(640 * s), static_cast<int>(480 * s));
    cv::Rect nearest = toKcfBox(orig, s, kcfFrame, kMaxSide, kSearchBoxScale, false);
    cv::Rect floored = toKcfBox(orig, s, kcfFrame, kMaxSide, kSearchBoxScale, true);
    EXPECT_EQ(nearest.size(), cv::Size(90, 81));       // 86.4 -> 90 (올림), 81.2 -> 81
    EXPECT_EQ(floored.size(), cv::Size(81, 81));       // 86.4 -> 81
    EXPECT_NEAR(floored.x + floored.width / 2.0, nearest.x + nearest.width / 2.0, 1.0);
}
TEST(KcfGeometry, BoxScaleRoundTripKeepsOrigSize) {
    cv::Rect orig(300, 200, 130, 153);
    float s = computeScale(orig.size(), false);
    cv::Rect k = toKcfBox(orig, s, {static_cast<int>(640 * s), static_cast<int>(480 * s)},
                          kMaxSide, kSearchBoxScale);
    cv::Rect back = toOrigBox(k, s, orig.size());

    EXPECT_EQ(back.size(), orig.size());               // 출력 bbox 크기는 원 ROI 고정
    float tol = 0.5f / s + 0.5f;
    EXPECT_NEAR(center(back).x, center(orig).x, tol);
    EXPECT_NEAR(center(back).y, center(orig).y, tol);
}

// --- toOrigBox: 중심 /s, 크기는 원 ROI 고정 ---
TEST(KcfGeometry, RoundTripCenterErrorBoundedByScale) {
    cv::Rect orig(300, 200, 130, 153);
    float s = computeScale(orig.size(), false);
    cv::Rect k = toKcfBox(orig, s, {static_cast<int>(640 * s), static_cast<int>(480 * s)});
    cv::Rect back = toOrigBox(k, s, orig.size());

    EXPECT_EQ(back.size(), orig.size());
    // KCF 좌표 반올림 0.5px -> 원본에서 최대 0.5/s px (+출력 반올림 0.5px)
    float tol = 0.5f / s + 0.5f;
    EXPECT_NEAR(center(back).x, center(orig).x, tol);
    EXPECT_NEAR(center(back).y, center(orig).y, tol);
}
