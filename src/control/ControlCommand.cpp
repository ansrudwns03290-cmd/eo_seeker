#include "control/ControlCommand.hpp"
#include <iostream>
#include <cmath>

ControlCommand::ControlCommand(double p_gain_x, double p_gain_y, double d_gain_x, double d_gain_y)
    : kp_x_(p_gain_x), kp_y_(p_gain_y), kd_x_(d_gain_x), kd_y_(d_gain_y),
      prev_error_x_(0.0), prev_error_y_(0.0),
      dead_zone_px_(10.0), // 필수 요구사항 기준인 ±10 픽셀 설정 [cite: 65]
      min_pan_angle_(0.0), max_pan_angle_(180.0),
      min_tilt_angle_(30.0), max_tilt_angle_(150.0) {}

ServoCommand ControlCommand::calculateCommand(double target_x, double target_y, const std::string& fsm_state, double dt_s) {

    // 1. TRACK 상태가 아니거나 표적 유실 상황인 경우 처리
    if (fsm_state != "TRACK" && fsm_state != "REACQUIRE") {
        // SEARCH나 LOST 모드인 상태에서는 모터를 급격하게 구동하지 않고 마지막 유지 각도를 그대로 반환(정지 유지)
        prev_error_x_ = 0.0;
        prev_error_y_ = 0.0;
        return ServoCommand{current_pan_angle_, current_tilt_angle_};
    }

    // 2. 조준점(기본: 화면 중심)과 표적 예측 위치 사이의 오차 계산 [cite: 64]
    double error_x = target_x - setpoint_x_;
    double error_y = target_y - setpoint_y_;

    // 3. 데드존(Dead Zone) 적용 [cite: 65]
    // 오차 크기가 지정한 데드존(10픽셀) 이내이면 서보 모터의 떨림(Jitter)을 막기 위해 오차를 0으로 강제화 [cite: 65]
    if (std::abs(error_x) <= dead_zone_px_) {
        error_x = 0.0;
    }
    if (std::abs(error_y) <= dead_zone_px_) {
        error_y = 0.0;
    }

    // 4. P/PD 제어 알고리즘 연산 수행 [cite: 64]
    double delta_error_x = error_x - prev_error_x_;
    double delta_error_y = error_y - prev_error_y_;

    double pan_output_delta = (error_x * kp_x_) + (delta_error_x * kd_x_);
    double tilt_output_delta = (error_y * kp_y_) + (delta_error_y * kd_y_);

    // 4-1. 회전 속도 제한: 한 프레임 변화량을 rate × dt 이내로 (dt_s <= 0 또는 제한 0이면 미적용)
    if (rate_limit_dps_ > 0.0 && dt_s > 0.0) {
        const double max_step = rate_limit_dps_ * dt_s;
        pan_output_delta  = clamp(pan_output_delta,  -max_step, max_step);
        tilt_output_delta = clamp(tilt_output_delta, -max_step, max_step);
    }

    current_pan_angle_ += pan_output_delta;
    current_tilt_angle_ += tilt_output_delta;

    prev_error_x_ = error_x;
    prev_error_y_ = error_y;

    return finalizeAngles();
}

// [LOS 모드] 지향각 보상 좌표 기반 제어.
// world_x = 화면 x + k·(촬영 시점 Pan) 이므로, 표적을 조준점에 놓는 Pan은 (world_x - setpoint_x) / k.
// 이 목표각은 서보가 이미 움직인 만큼이 반영된 값이라, 지연 동안 같은 오차를 반복 보정하지 않는다.
ServoCommand ControlCommand::calculateCommandLos(double world_x, double world_y, const std::string& fsm_state, double dt_s) {
    // TRACK/REACQUIRE가 아니면 마지막 각도 유지 (기존 규칙과 동일)
    if (fsm_state != "TRACK" && fsm_state != "REACQUIRE") {
        prev_error_x_ = 0.0;
        prev_error_y_ = 0.0;
        return ServoCommand{current_pan_angle_, current_tilt_angle_};
    }
    if (px_per_deg_ <= 0.0 || dt_s <= 0.0) {
        return ServoCommand{current_pan_angle_, current_tilt_angle_};
    }

    // 1. 목표 지향각 (도)
    const double pan_des  = (world_x - setpoint_x_) / px_per_deg_;
    const double tilt_des = (world_y - setpoint_y_) / px_per_deg_;
    double e_pan  = pan_des  - current_pan_angle_;
    double e_tilt = tilt_des - current_tilt_angle_;

    // 2. 데드존: 기존과 같은 픽셀 기준(±dead_zone_px_)으로 판단
    if (std::abs(e_pan)  * px_per_deg_ <= dead_zone_px_) e_pan  = 0.0;
    if (std::abs(e_tilt) * px_per_deg_ <= dead_zone_px_) e_tilt = 0.0;

    // 3. 1차 추종: 초당 (이득 × 각도 오차)만큼 이동, 한 프레임에 목표를 넘지 않게 제한
    double d_pan  = los_gain_ * e_pan  * dt_s;
    double d_tilt = los_gain_ * e_tilt * dt_s;
    if (std::abs(d_pan)  > std::abs(e_pan))  d_pan  = e_pan;
    if (std::abs(d_tilt) > std::abs(e_tilt)) d_tilt = e_tilt;

    // 4. 회전 속도 제한 (모션 블러로 KCF가 놓치는 것 방지)
    if (rate_limit_dps_ > 0.0) {
        const double max_step = rate_limit_dps_ * dt_s;
        d_pan  = clamp(d_pan,  -max_step, max_step);
        d_tilt = clamp(d_tilt, -max_step, max_step);
    }

    current_pan_angle_  += d_pan;
    current_tilt_angle_ += d_tilt;
    return finalizeAngles();
}

// 가동 범위 클램프 + 한계 도달 로그 + 내부 각도 갱신 (두 제어 방식 공통)
ServoCommand ControlCommand::finalizeAngles() {
    ServoCommand cmd{0.0, 0.0};
    double raw_pan = current_pan_angle_;
    double raw_tilt = current_tilt_angle_;

    // 오차 보정량 계산 (화면 중심 오차를 상쇄하기 위한 변위 연산)
    cmd.pan_cmd  = clamp(current_pan_angle_, min_pan_angle_, max_pan_angle_);
    cmd.tilt_cmd = clamp(current_tilt_angle_, min_tilt_angle_, max_tilt_angle_);

    // 한계 도달 여부 판단
    bool pan_at_limit  = (raw_pan  != cmd.pan_cmd);
    bool tilt_at_limit = (raw_tilt != cmd.tilt_cmd);

    // 상태 변화 시에만 출력 (매 프레임 출력 방지)

    if (pan_at_limit && !prev_pan_limit_)
        std::cout << "[Servo WARNING] Pan 한계 도달: " << cmd.pan_cmd << "°" << std::endl;
    if (!pan_at_limit && prev_pan_limit_)
        std::cout << "[Servo] Pan 한계 해제" << std::endl;

    if (tilt_at_limit && !prev_tilt_limit_)
        std::cout << "[Servo WARNING] Tilt 한계 도달: " << cmd.tilt_cmd << "°" << std::endl;
    if (!tilt_at_limit && prev_tilt_limit_)
        std::cout << "[Servo] Tilt 한계 해제" << std::endl;

    prev_pan_limit_  = pan_at_limit;
    prev_tilt_limit_ = tilt_at_limit;
    
    current_pan_angle_ = cmd.pan_cmd;
    current_tilt_angle_ = cmd.tilt_cmd;

    return cmd;
}

void ControlCommand::setPGains(double p_x, double p_y) {
    kp_x_ = p_x;
    kp_y_ = p_y;
}

void ControlCommand::setDGains(double d_x, double d_y) {
    kd_x_ = d_x;
    kd_y_ = d_y;
}

void ControlCommand::setDeadZone(double pixels) {
    dead_zone_px_ = pixels;
}

void ControlCommand::setOutputLimits(double pan_min, double pan_max, double tilt_min, double tilt_max) {
    min_pan_angle_ = pan_min;
    max_pan_angle_ = pan_max;
    min_tilt_angle_ = tilt_min;
    max_tilt_angle_ = tilt_max;
}