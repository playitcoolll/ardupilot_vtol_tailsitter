#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQStabilize::_enter()
{
    quadplane.throttle_wait = false;
    return true;
}

void ModeQStabilize::update()
{
    // set nav_roll and nav_pitch using sticks
    // Beware that QuadPlane::tailsitter_check_input (called from Plane::read_radio)
    // may alter the control_in values for roll and yaw, but not the corresponding
    // radio_in values. This means that the results for norm_input would not necessarily
    // be correct for tailsitters, so get_control_in() must be used instead.
    // 尾座机可能会提前改写 roll/yaw 的 control_in 来实现杆量轴映射；QSTABILIZE 要用这个改写后的值
    // 所以不能用基于原始 radio 输入的 norm_input()
    // normalize control_input to [-1,1]
    const float roll_input = (float)plane.channel_roll->get_control_in() / plane.channel_roll->get_range();
    const float pitch_input = (float)plane.channel_pitch->get_control_in() / plane.channel_pitch->get_range();

    // then scale to target angles in centidegrees 如果当前是尾座机的话执行这个
    if (plane.quadplane.tailsitter.active()) {
        // tailsitters are different
        set_tailsitter_roll_pitch(roll_input, pitch_input);
        return;
    }

    // 如果是普通的 QuadPlane 模式，则根据参数限制 roll/pitch
    if (!plane.quadplane.option_is_set(QuadPlane::Option::INGORE_FW_ANGLE_LIMITS_IN_Q_MODES)) {
        // by default angles are also constrained by forward flight limits
        set_limited_roll_pitch(roll_input, pitch_input);
    } else {
        // use angle max for both roll and pitch
        const int16_t angle_max_cd = plane.quadplane.attitude_control->lean_angle_max_cd();
        plane.nav_roll_cd = roll_input * angle_max_cd;
        plane.nav_pitch_cd = pitch_input * angle_max_cd;
    }
}

// quadplane stabilize mode
void ModeQStabilize::run()
{
    const uint32_t now = AP_HAL::millis();
    // 尾座机从固定翼转回 VTOL 的过渡阶段，对于小火箭来说没用，因为他们没用舵面
    // 所以会直接跳出这个函数，但问题不大，因为到set sevors()的时候会有强制的电机控制逻辑
    // Q_TAILSIT_ENABLE=2 会强制 QAssist，目的就是让无舵面 tailsitter 在这种阶段也有电机稳定
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Tailsitters in FW pull up phase of VTOL transition run FW controllers
        Mode::run();
        return;
    }
    //当不处于过渡状态才会执行下面的代码

    //这个函数用于有前拉电机的四旋翼飞机，可以在旋翼模式下使用前拉电机来提供额外的推力
    plane.quadplane.assign_tilt_to_fwd_thr();

    // special check for ESC calibration in QSTABILIZE
    if (quadplane.esc_calibration != 0) {
        quadplane.run_esc_calibration();
        plane.stabilize_roll();
        plane.stabilize_pitch();
        return;
    }

    // normal QSTABILIZE mode
    float pilot_throttle_scaled = quadplane.get_pilot_throttle();
    quadplane.hold_stabilize(pilot_throttle_scaled);

    // Stabilize with fixed wing surfaces
    plane.stabilize_roll();
    plane.stabilize_pitch();

    // Center rudder
    output_rudder_and_steering(0.0);
}

// set the desired roll and pitch for a tailsitter
void ModeQStabilize::set_tailsitter_roll_pitch(const float roll_input, const float pitch_input)
{
    // separate limit for roll, if set
    if (plane.quadplane.tailsitter.max_roll_angle > 0) {
        // roll param is in degrees not centidegrees
        plane.nav_roll_cd = plane.quadplane.tailsitter.max_roll_angle * 100.0f * roll_input;
    } else {
        plane.nav_roll_cd = roll_input * plane.quadplane.attitude_control->lean_angle_max_cd();
    }

    // angle max for tailsitter pitch
    plane.nav_pitch_cd = pitch_input * plane.quadplane.attitude_control->lean_angle_max_cd();
    plane.quadplane.transition->set_VTOL_roll_pitch_limit(plane.nav_roll_cd, plane.nav_pitch_cd);
}

// set the desired roll and pitch for normal quadplanes, also limited by forward flight limits
void ModeQStabilize::set_limited_roll_pitch(const float roll_input, const float pitch_input)
{
    const int16_t angle_max_cd = plane.quadplane.attitude_control->lean_angle_max_cd();
    plane.nav_roll_cd = roll_input * MIN(plane.roll_limit_cd, angle_max_cd);
    // pitch is further constrained by PTCH_LIM_MIN/MAX which may impose
    // tighter (possibly asymmetrical) limits than Q_ANGLE_MAX
    if (pitch_input > 0) {
        plane.nav_pitch_cd = pitch_input * MIN(plane.aparm.pitch_limit_max*100, angle_max_cd);
    } else {
        plane.nav_pitch_cd = pitch_input * MIN(-plane.pitch_limit_min*100, angle_max_cd);
    }
}

#endif
