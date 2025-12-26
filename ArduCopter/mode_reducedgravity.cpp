#include "Copter.h"

/*
 * Mode Reduced Gravity - creates 0.38g (Mars-like gravity) during controlled descent
 * No GPS required - pilot controls horizontal attitude, controller manages descent rate
 */

#define REDUCED_G_TARGET_G          0.38f       // Target perceived gravity
#define REDUCED_G_LAND_ALT_M        5.0f        // Altitude to trigger LAND mode
#define REDUCED_G_TIMEOUT_MS        10000       // Maximum duration
#define REDUCED_G_MIN_START_ALT_M   15.0f       // Minimum altitude to start

bool ModeReducedGravity::init(bool ignore_checks)
{
    // don't allow if too low
    if (get_alt_above_ground_m() < REDUCED_G_MIN_START_ALT_M) {
        gcs().send_text(MAV_SEVERITY_WARNING, "ReducedG: Too low");
        return false;
    }
    
    // must be armed and flying (use is_disarmed_or_landed() helper)
    if (is_disarmed_or_landed()) {
        return false;
    }
    
    // set vertical speed and acceleration limits
    pos_control->D_set_max_speed_accel_m(
        wp_nav->get_default_speed_down_ms(),
        wp_nav->get_default_speed_up_ms(),
        wp_nav->get_accel_D_mss()
    );
    pos_control->D_set_correction_speed_accel_m(
        wp_nav->get_default_speed_down_ms(),
        wp_nav->get_default_speed_up_ms(),
        wp_nav->get_accel_D_mss()
    );
    
    // initialise vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    
    _state = ReducedGState::Stabilize;
    start_time_ms = millis();
    descent_start_time_ms = 0;
    
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);
    
    gcs().send_text(MAV_SEVERITY_INFO, "ReducedG: Started, target %.2fg", REDUCED_G_TARGET_G);
    
    return true;
}

void ModeReducedGravity::run()
{
    float alt_above_ground_m = get_alt_above_ground_m();
    
    // timeout check
    if (millis() - start_time_ms > REDUCED_G_TIMEOUT_MS) {
        gcs().send_text(MAV_SEVERITY_WARNING, "ReducedG: Timeout");
        set_mode(Mode::Number::LAND, ModeReason::MISSION_END);
        return;
    }
    
    // altitude check for LAND transition
    if (_state == ReducedGState::ReducedG && alt_above_ground_m < REDUCED_G_LAND_ALT_M) {
        gcs().send_text(MAV_SEVERITY_INFO, "ReducedG: Low alt, LAND");
        set_mode(Mode::Number::LAND, ModeReason::MISSION_END);
        return;
    }
    
    // pilot abort check (high throttle)
    float pilot_throttle = get_pilot_desired_throttle();
    if (pilot_throttle > 0.7f) {  // 70% throttle to abort
        gcs().send_text(MAV_SEVERITY_INFO, "ReducedG: Pilot abort");
        set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
        return;
    }
    
    // get pilot desired lean angles
    float target_roll_rad = 0.0f;
    float target_pitch_rad = 0.0f;
    
    if (rc().has_valid_input()) {
        update_simple_mode();
        get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad,
                                          attitude_control->lean_angle_max_rad(),
                                          attitude_control->get_althold_lean_angle_max_rad());
    }
    
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    
    // state machine
    switch (_state) {
        case ReducedGState::Stabilize:
            run_stabilize();
            break;
        case ReducedGState::ReducedG:
            run_reduced_g();
            break;
        case ReducedGState::Abort:
            set_mode(Mode::Number::LAND, ModeReason::MISSION_END);
            return;
    }
    
    // attitude control
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        target_roll_rad, 
        target_pitch_rad, 
        auto_yaw.get_heading().yaw_rate_rads
    );
}

void ModeReducedGravity::run_stabilize()
{
    if (millis() - start_time_ms > 500) {
        _state = ReducedGState::ReducedG;
        descent_start_time_ms = millis();
        gcs().send_text(MAV_SEVERITY_INFO, "ReducedG: Descending");
    }
    
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f, false);
    pos_control->D_update_controller();
}

void ModeReducedGravity::run_reduced_g()
{
    float elapsed_s = (millis() - descent_start_time_ms) * 0.001f;
    float target_descent_accel_mss = (1.0f - REDUCED_G_TARGET_G) * GRAVITY_MSS;
    float target_climb_rate_ms = -target_descent_accel_mss * elapsed_s;
    
    // limit max descent speed
    float max_descent_ms = wp_nav->get_default_speed_down_ms();
    target_climb_rate_ms = MAX(target_climb_rate_ms, -max_descent_ms);
    
    pos_control->D_set_pos_target_from_climb_rate_ms(target_climb_rate_ms, true);
    pos_control->D_update_controller();
    
#if HAL_LOGGING_ENABLED
    // 現在の速度（上向き正）
    float current_climb_rate_ms = -pos_control->get_vel_estimate_NED_ms().z;
    
    // 目標加速度（下向き正 = 0.62g）
    float target_accel_mss = target_descent_accel_mss;
    
    // IMUから実際の加速度を取得
    // get_accel()はbody frame、z軸は下向き正
    // ホバリング時は約+9.8（推力で上向き加速 = センサーは下向きの力を検出）
    // 自由落下時は約0
    // 0.38g体感時は約+3.7 (0.38 * 9.8)
    const Vector3f &accel_body = ahrs.get_accel();
    float actual_accel_z_mss = accel_body.z;  // body frame z軸加速度
    
    // 体感重力を計算（センサー値 / g）
    float perceived_g = actual_accel_z_mss / GRAVITY_MSS;
    
    AP::logger().WriteStreaming("REDG", "TimeUS,TgtCR,CurCR,Alt,TgtAcc,ActAcc,PercG,Elap",
                                 "Qfffffff",
                                 AP_HAL::micros64(),
                                 target_climb_rate_ms,      // 目標上昇レート [m/s]
                                 current_climb_rate_ms,     // 実際の上昇レート [m/s]
                                 get_alt_above_ground_m(),  // 高度 [m]
                                 target_accel_mss,          // 目標降下加速度 [m/s²]
                                 actual_accel_z_mss,        // IMU z軸加速度 [m/s²]
                                 perceived_g,               // 体感重力 [g]
                                 elapsed_s);                // 経過時間 [s]
#endif
}
