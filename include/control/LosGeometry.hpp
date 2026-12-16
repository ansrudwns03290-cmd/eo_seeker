#pragma once
#include <cmath>

// 시선각(LOS) 환산 (EO-29, FR-12). 이미지·OpenCV 의존 없는 순수 함수.
//
// 시선각 = 촬영 시점 지향각 + atan((화면 좌표 - 영상 중심) / f)
//   - 부호: Pan·Tilt +1° → 화면 표적 좌표가 약 k px 감소 (개루프 실측, Tilt는 12/16 확인)
//     → 화면 오른쪽(아래쪽) 표적일수록 지향각보다 큰 각도에 있다.
//   - 지향각은 서보 "명령각" 기반 추정치 (MG90S는 위치 피드백 없음).
//   - f: 초점거리(px). 12/16 간이 실측 959px (A4 거리별, 640×480). 렌즈 왜곡은 미보정.
//
// 시선각속도 = LOS 모드 Kalman의 world 좌표 속도(px/s) ÷ k(px/°)
//   - world 좌표 = 화면 좌표 + k·촬영 시점 지향각 (k = EO_SEEKER_PX_PER_DEG, 기본 16)
//     이므로 속도도 같은 k로 나눠야 단위가 °/s로 맞는다 (광학 px/° 16.7과는 약 4% 차이, 한계로 기록).
namespace losgeom {

inline double radToDeg(double rad) { return rad * 180.0 / 3.14159265358979323846; }

// cap_deg: 촬영 시점 지향각(°), p: 화면 좌표(px), c: 영상 중심(px), f_px: 초점거리(px)
inline double losAngleDeg(double cap_deg, double p, double c, double f_px) {
    return cap_deg + radToDeg(std::atan((p - c) / f_px));
}

// v_world_px_s: world 좌표 속도(px/s), k_px_per_deg: world 좌표 환산 계수(px/°)
inline double losRateDegPerSec(double v_world_px_s, double k_px_per_deg) {
    return v_world_px_s / k_px_per_deg;
}

} // namespace losgeom
