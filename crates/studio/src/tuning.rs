//! Localized labels and engineering units for the built-in Direct controller.
pub fn caption(key: &str) -> String {
    let name = match key {
        "mpc_xy_p" => crate::i18n::tr("水平位置 P", "XY position P"),
        "mpc_z_p" => crate::i18n::tr("高度位置 P", "Altitude P"),
        "mpc_xy_vel_p_acc" => crate::i18n::tr("水平速度 P", "XY velocity P"),
        "mpc_xy_vel_i_acc" => crate::i18n::tr("水平速度 I", "XY velocity I"),
        "mpc_xy_vel_d_acc" => crate::i18n::tr("水平速度 D", "XY velocity D"),
        "mpc_z_vel_p_acc" => crate::i18n::tr("垂直速度 P", "Vertical speed P"),
        "mpc_z_vel_i_acc" => crate::i18n::tr("垂直速度 I", "Vertical speed I"),
        "mpc_z_vel_d_acc" => crate::i18n::tr("垂直速度 D", "Vertical speed D"),
        "mpc_xy_vel_max" => crate::i18n::tr("水平限速 · m/s", "Max XY speed · m/s"),
        "mpc_z_vel_max_up" => crate::i18n::tr("上升限速 · m/s", "Max climb · m/s"),
        "mpc_z_vel_max_dn" => crate::i18n::tr("下降限速 · m/s", "Max descent · m/s"),
        "mpc_tiltmax_air_deg" => crate::i18n::tr("飞行倾角上限 · °", "Max tilt · °"),
        "mpc_tiltmax_lnd_deg" => crate::i18n::tr("着陆倾角上限 · °", "Landing tilt limit · °"),
        "mpc_thr_min" => crate::i18n::tr("最小推力", "Min thrust"),
        "mpc_thr_max" => crate::i18n::tr("最大推力", "Max thrust"),
        "mpc_thr_hover" => crate::i18n::tr("悬停推力", "Hover thrust"),
        "mpc_thr_xy_marg" => crate::i18n::tr("水平推力裕量", "XY thrust margin"),
        "mpc_acc_decouple" => crate::i18n::tr("加速度解耦", "Decouple acceleration"),
        "mpc_xy_cruise" => crate::i18n::tr("巡航速度 · m/s", "Cruise · m/s"),
        "mpc_z_v_auto_up" => crate::i18n::tr("自动上升 · m/s", "Auto climb · m/s"),
        "mpc_z_v_auto_dn" => crate::i18n::tr("自动下降 · m/s", "Auto descent · m/s"),
        "mpc_acc_hor" => crate::i18n::tr("水平加速度 · m/s²", "XY acceleration · m/s²"),
        "mpc_acc_up_max" => crate::i18n::tr("上升加速度 · m/s²", "Climb accel · m/s²"),
        "mpc_acc_down_max" => crate::i18n::tr("下降加速度 · m/s²", "Descent accel · m/s²"),
        "mpc_jerk_auto" => crate::i18n::tr("加加速度 · m/s³", "Jerk · m/s³"),
        "mpc_xy_traj_p" => crate::i18n::tr("水平轨迹 P", "XY trajectory P"),
        "mpc_xy_err_max" => crate::i18n::tr("水平误差上限 · m", "Max XY error · m"),
        "mpc_z_err_max" => crate::i18n::tr("高度误差上限 · m", "Max altitude error · m"),
        "mpc_tko_ramp_t" => crate::i18n::tr("起飞爬升过渡 · s", "Takeoff ramp · s"),
        "mpc_tko_speed" => crate::i18n::tr("起飞速度 · m/s", "Takeoff · m/s"),
        "mpc_land_alt1" => crate::i18n::tr("着陆减速起点 · m", "Landing ramp start · m"),
        "mpc_land_alt2" => crate::i18n::tr("着陆减速终点 · m", "Landing ramp end · m"),
        "mpc_land_speed" => crate::i18n::tr("着陆速度 · m/s", "Land speed · m/s"),
        "com_spoolup_time" => crate::i18n::tr("电机启动时间 · s", "Spool-up · s"),
        "nav_mc_alt_rad" => crate::i18n::tr("高度容差 · m", "Altitude tolerance · m"),
        "nav_acc_rad" => crate::i18n::tr("航点半径 · m", "Waypoint radius · m"),
        "mc_yaw_weight" => crate::i18n::tr("偏航权重", "Yaw weight"),
        "mc_ref_w_n" => crate::i18n::tr("参考角频率 · rad/s", "Reference freq · rad/s"),
        "mc_ref_ff" => crate::i18n::tr("参考前馈", "Reference feedforward"),
        "mc_ref_ff_max_deg" => crate::i18n::tr("前馈上限 · °/s", "Max feedforward · °/s"),
        "mc_rr_int_lim" => crate::i18n::tr("横滚积分限幅", "Roll integral limit"),
        "mc_pr_int_lim" => crate::i18n::tr("俯仰积分限幅", "Pitch integral limit"),
        "mc_yr_int_lim" => crate::i18n::tr("偏航积分限幅", "Yaw integral limit"),
        "mc_yaw_tq_cutoff" => crate::i18n::tr("偏航力矩截止频率 · Hz", "Yaw torque cutoff · Hz"),
        "mc_airmode" => crate::i18n::tr("空中模式 · 0–2", "Air mode · 0–2"),
        "mc_slew_rate_s" => crate::i18n::tr("输出变化时间 · s", "Slew time · s"),
        "fw_cruise_airspeed_mps" => crate::i18n::tr("巡航空速 · m/s", "Cruise airspeed · m/s"),
        "fw_cruise_throttle" => crate::i18n::tr("巡航油门", "Cruise throttle"),
        "fw_k_airspeed" => crate::i18n::tr("空速增益", "Airspeed gain"),
        "fw_k_heading" => crate::i18n::tr("航向增益", "Heading gain"),
        "fw_max_bank_rad" => crate::i18n::tr("滚转角上限 · rad", "Max bank · rad"),
        "fw_k_alt" => crate::i18n::tr("高度 P", "Altitude P"),
        "fw_k_alt_i" => crate::i18n::tr("高度 I", "Altitude I"),
        "fw_k_vz" => crate::i18n::tr("垂直速度增益", "Vertical speed gain"),
        "fw_k_climb_throttle" => crate::i18n::tr("爬升油门增益", "Climb throttle gain"),
        "fw_max_climb_rate_mps" => crate::i18n::tr("爬升率上限 · m/s", "Max climb · m/s"),
        "fw_pitch_trim_rad" => crate::i18n::tr("俯仰配平 · rad", "Pitch trim · rad"),
        "fw_max_pitch_rad" => crate::i18n::tr("俯仰角上限 · rad", "Max pitch · rad"),
        "fw_k_roll_att" => crate::i18n::tr("横滚姿态增益", "Roll attitude gain"),
        "fw_k_roll_rate" => crate::i18n::tr("横滚角速度增益", "Roll rate gain"),
        "fw_k_pitch_att" => crate::i18n::tr("俯仰姿态增益", "Pitch attitude gain"),
        "fw_k_pitch_rate" => crate::i18n::tr("俯仰角速度增益", "Pitch rate gain"),
        "fw_k_yaw_rate" => crate::i18n::tr("偏航角速度增益", "Yaw rate gain"),
        "fw_loiter_radius_m" => crate::i18n::tr("盘旋半径 · m", "Orbit radius · m"),
        "fw_loiter_right" => crate::i18n::tr("向右盘旋", "Clockwise"),
        "fw_wp_accept_radius" => crate::i18n::tr("航点半径 · m", "Waypoint radius · m"),
        "fw_min_airspeed" => crate::i18n::tr("最低空速 · m/s", "Min airspeed · m/s"),
        _ => {
            for (axis, title) in [
                ("roll", crate::i18n::tr("横滚", "Roll")),
                ("pitch", crate::i18n::tr("俯仰", "Pitch")),
                ("yaw", crate::i18n::tr("偏航", "Yaw")),
            ] {
                if let Some(rest) = key.strip_prefix(&format!("mc_{axis}")) {
                    return match rest {
                        "_p" => tr_format!("{title}姿态 P", "{title} attitude P"),
                        "rate_max_deg" => {
                            tr_format!("{title}角速度上限 · °/s", "{title} rate limit · °/s")
                        }
                        _ => tr_format!(
                            "{title}角速度 {}",
                            "{title} rate {}",
                            rest.trim_start_matches("rate_").to_uppercase()
                        ),
                    };
                }
            }
            return key.into();
        }
    };
    name.into()
}

pub fn group(key: &str) -> &'static str {
    if key.starts_with("fw_") {
        crate::i18n::tr("固定翼", "Fixed wing")
    } else if key.starts_with("mc_") {
        crate::i18n::tr("姿态与角速率", "Attitude & rates")
    } else if key.contains("_land_") || key.contains("_tko_") || key.starts_with("com_") {
        crate::i18n::tr("起降", "Takeoff & landing")
    } else if key.starts_with("mpc_thr_") {
        crate::i18n::tr("推力", "Thrust")
    } else if key.starts_with("mpc_") {
        crate::i18n::tr("位置与速度", "Position & speed")
    } else {
        crate::i18n::tr("导航", "Navigation")
    }
}
#[test]
fn every_parameter_has_label() {
    let cfg = serde_json::to_value(kestrel_config::config::AutopilotConfig::default()).unwrap();
    for k in cfg.as_object().unwrap().keys() {
        assert_ne!(caption(k), *k);
    }
}

pub fn groups() -> [&'static str; 7] {
    [
        crate::i18n::tr("全部", "All"),
        crate::i18n::tr("固定翼", "Fixed wing"),
        crate::i18n::tr("位置与速度", "Position & speed"),
        crate::i18n::tr("推力", "Thrust"),
        crate::i18n::tr("起降", "Takeoff & landing"),
        crate::i18n::tr("姿态与角速率", "Attitude & rates"),
        crate::i18n::tr("导航", "Navigation"),
    ]
}
pub fn group_index(current: &str) -> usize {
    groups().iter().position(|g| *g == current).unwrap_or(0)
}
