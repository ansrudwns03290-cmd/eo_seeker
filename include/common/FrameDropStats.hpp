#pragma once

#include <algorithm>
#include <cmath>

// ============================================================
// [라이브 프레임 드롭률 추정] (코드 리뷰 4번, NFR-01 "드롭률 <= 1%" 판정용)
// GStreamer appsink(drop=true, max-buffers=1)는 처리가 늦으면 오래된 프레임을 조용히 버리고,
// 프로그램은 "읽은" 프레임만 센다. 그래서 카메라가 고정 fps로 계속 찍는다는 전제에서
//   기대 프레임 수 = round(첫 읽기 ~ 마지막 읽기 경과시간 x 카메라 fps) + 1
//   드롭 수       = 기대 프레임 수 - 실제로 읽은 프레임 수
// 로 추정한다.
// 전제·한계: 시각은 캡처 시각이 아니라 read() 반환 시각이다. 끝점 지터로 +-1프레임 오차가 있고,
// 카메라 실제 fps가 명목값과 다르면(EO-31 실측 30.02fps) 그 비율만큼 오차가 누적된다
// (30분 = 약 54,000프레임 기준 약 36프레임, 드롭률 약 0.07%p).
// ============================================================

struct FrameDropEstimate {
    long long expected = 0;   // 경과시간 동안 카메라가 만들었어야 할 프레임 수
    long long read     = 0;   // 실제로 읽은 프레임 수
    long long dropped  = 0;   // expected - read (음수는 0으로)
    double    drop_rate = 0.0; // dropped / expected
};

inline FrameDropEstimate estimateFrameDrops(double first_read_ms, double last_read_ms,
                                            long long frames_read, double camera_fps) {
    FrameDropEstimate e;
    e.read = frames_read;
    if (frames_read <= 0 || camera_fps <= 0.0 || last_read_ms < first_read_ms) return e;

    const double elapsed_ms = last_read_ms - first_read_ms;
    e.expected  = std::llround(elapsed_ms * camera_fps / 1000.0) + 1;
    e.dropped   = std::max(0LL, e.expected - frames_read);
    e.drop_rate = static_cast<double>(e.dropped) / static_cast<double>(e.expected);
    return e;
}
