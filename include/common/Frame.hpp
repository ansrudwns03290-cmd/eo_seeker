#pragma once

#include <opencv2/opencv.hpp>
#include <cstdint>

struct Frame {
    cv::Mat image;              // 실제 영상 프레임
    int width = 0;              // 프레임 가로 크기
    int height = 0;             // 프레임 세로 크기
    int64_t timestamp_ms = 0;   // 프레임을 읽은 시각(ms)
    double read_time_ms = 0.0;  // read() 반환 시각(ms, steady_clock 고해상도). 파일/라이브 공통. 라이브 드롭률 추정용
    int64_t frame_count = 0;    // 프레임의 순차적 일련번호
    bool is_valid = false;      // 정상 프레임 여부
};