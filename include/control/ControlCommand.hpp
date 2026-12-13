#pragma once

#include <string>
#include "common/ServoCommand.hpp"

/**
 * @brief 표적 중심 오차를 기반으로 Pan/Tilt 제어 명령을 생성하는 클래스
 */
class ControlCommand {
public:
    /**
     * @brief 제어 명령 생성 모듈 생성자
     * @param p_gain_x Pan 방향 P 게인
     * @param p_gain_y Tilt 방향 P 게인
     * @param d_gain_x Pan 방향 D 게인 (기본값 0)
     * @param d_gain_y Tilt 방향 D 게인 (기본값 0)
     */
    ControlCommand(double p_gain_x, double p_gain_y, double d_gain_x = 0.0, double d_gain_y = 0.0);
    
    ~ControlCommand() = default;

    /**
     * @brief 오차를 입력받아 서보 제어 명령을 계산하는 핵심 함수
     * @param target_x 표적의 X 좌표 (Kalman 예측치 또는 Tracker 중심)
     * @param target_y 표적의 Y 좌표 (Kalman 예측치 또는 Tracker 중심)
     * @param fsm_state 현재 시스템의 FSM 상태명 ("TRACK", "LOST" 등)
     * @param dt_s 직전 프레임과의 시간 간격(초). 회전 속도 제한에 사용. 0 이하이면 속도 제한 미적용
     * @return ServoCommand 계산된 제어 명령 구조체
     */
    ServoCommand calculateCommand(double target_x, double target_y, const std::string& fsm_state, double dt_s = 0.0);

    // --- 게인 및 파라미터 제어 인터페이스 ---
    void setPGains(double p_x, double p_y);
    void setDGains(double d_x, double d_y);
    void setDeadZone(double pixels);
    void setOutputLimits(double pan_min, double pan_max, double tilt_min, double tilt_max);

    // 회전 속도 제한(°/s). 한 프레임 각도 변화량을 rate × dt 이내로 제한한다. 0이면 미적용.
    // 목적: 빠른 회전으로 생기는 모션 블러 때문에 KCF가 표적을 놓치는 것을 막는다 (오버슈트 근본 해결은 아님).
    void setRateLimit(double deg_per_s) { rate_limit_dps_ = deg_per_s; }
    double kpX() const { return kp_x_; }

    /**
     * @brief [LOS 모드] 지향각 보상 좌표로 제어 명령 계산
     * @param world_x 화면 x + k·(촬영 시점 Pan 각도). 서보가 돌아도 정지 표적이면 변하지 않는 좌표
     * @param world_y 화면 y + k·(촬영 시점 Tilt 각도)
     * 목표각 = (world - 조준점) / k 를 구해 현재 명령각을 그쪽으로 1차 추종(이득 1/s)시킨다.
     */
    ServoCommand calculateCommandLos(double world_x, double world_y, const std::string& fsm_state, double dt_s);
    void setPixelsPerDegree(double k) { px_per_deg_ = k; }
    void setLosGain(double per_s) { los_gain_ = per_s; }

    // 조준점(setpoint): 표적을 맞출 화면 위치. 기본은 화면 중심, 계단 응답 시험에서 이동시킨다.
    void setSetpoint(double x, double y) { setpoint_x_ = x; setpoint_y_ = y; }
    double setpointX() const { return setpoint_x_; }
    double setpointY() const { return setpoint_y_; }

private:
    // 제어 게인 파라미터
    double kp_x_;
    double kp_y_;
    double kd_x_;
    double kd_y_;

    // 현재 명령 각도 (이전에는 함수 안 static이라 객체끼리 공유되고 테스트 간 상태가 남았음 → 멤버로 이동)
    double current_pan_angle_  = 90.0;  // 초기 Pan 각도 (중립 위치)
    double current_tilt_angle_ = 90.0;  // 초기 Tilt 각도 (중립 위치)
    bool   prev_pan_limit_  = false;    // 한계 도달 로그를 상태 변화 시에만 출력하기 위한 이전 상태
    bool   prev_tilt_limit_ = false;
    double rate_limit_dps_  = 0.0;      // 회전 속도 제한 (°/s), 0 = 미적용
    double px_per_deg_      = 16.0;     // [LOS 모드] 서보 1°당 화면 이동 px (개루프 실측 15.3~17.4)
    double los_gain_        = 4.0;      // [LOS 모드] 목표각 추종 이득 (1/s), 시정수 0.25s

    ServoCommand finalizeAngles();      // 가동 범위 클램프 + 한계 로그 + 내부 각도 갱신 (공통)

    // 이전 프레임 오차 (D 제어용)
    double prev_error_x_;
    double prev_error_y_;

    // 데드존 및 리미트 설정 범위
    double dead_zone_px_;     // 데드존 (기본값: 10 픽셀) [cite: 65]
    double max_pan_angle_;    // Pan 가동 상한 (기본값: 180도) [cite: 67]
    double min_pan_angle_;    // Pan 가동 하한 (기본값: 0도) [cite: 67]
    double max_tilt_angle_;   // Tilt 가동 상한 (기본값: 150도)
    double min_tilt_angle_;   // Tilt 가동 하한 (기본값: 30도)

    // 카메라 기준 해상도 정보
    // 조준점. 기본값은 640x480 해상도의 중심 [cite: 32]
    double setpoint_x_ = 320.0;
    double setpoint_y_ = 240.0;

    /**
     * @brief 값이 제한 범위를 벗어나지 않도록 클램핑하는 템플릿 함수
     */
    template <typename T>
    T clamp(const T& value, const T& low, const T& high) {
        return (value < low) ? low : (high < value) ? high : value;
    }
};