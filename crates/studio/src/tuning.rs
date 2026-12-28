//! Chinese labels and engineering units for the built-in Direct controller.
pub fn caption(key: &str) -> String {
    let name = match key {
        "mpc_xy_p" => "水平位置 P",
        "mpc_z_p" => "高度位置 P",
        "mpc_xy_vel_p_acc" => "水平速度 P",
        "mpc_xy_vel_i_acc" => "水平速度 I",
        "mpc_xy_vel_d_acc" => "水平速度 D",
        "mpc_z_vel_p_acc" => "垂直速度 P",
        "mpc_z_vel_i_acc" => "垂直速度 I",
        "mpc_z_vel_d_acc" => "垂直速度 D",
        "mpc_xy_vel_max" => "水平限速 · m/s",
        "mpc_z_vel_max_up" => "上升限速 · m/s",
        "mpc_z_vel_max_dn" => "下降限速 · m/s",
        "mpc_tiltmax_air_deg" => "飞行倾角上限 · °",
        "mpc_tiltmax_lnd_deg" => "着陆倾角上限 · °",
        "mpc_thr_min" => "最小推力",
        "mpc_thr_max" => "最大推力",
        "mpc_thr_hover" => "悬停推力",
        "mpc_thr_xy_marg" => "水平推力裕量",
        "mpc_acc_decouple" => "加速度解耦",
        "mpc_xy_cruise" => "巡航速度 · m/s",
        "mpc_z_v_auto_up" => "自动上升 · m/s",
        "mpc_z_v_auto_dn" => "自动下降 · m/s",
        "mpc_acc_hor" => "水平加速度 · m/s²",
        "mpc_acc_up_max" => "上升加速度 · m/s²",
        "mpc_acc_down_max" => "下降加速度 · m/s²",
        "mpc_jerk_auto" => "加加速度 · m/s³",
        "mpc_xy_traj_p" => "水平轨迹 P",
        "mpc_xy_err_max" => "水平误差上限 · m",
        "mpc_z_err_max" => "高度误差上限 · m",
        "mpc_tko_ramp_t" => "起飞爬升过渡 · s",
        "mpc_tko_speed" => "起飞速度 · m/s",
        "mpc_land_alt1" => "着陆减速起点 · m",
        "mpc_land_alt2" => "着陆减速终点 · m",
        "mpc_land_speed" => "着陆速度 · m/s",
        "com_spoolup_time" => "电机启动时间 · s",
        "nav_mc_alt_rad" => "高度容差 · m",
        "nav_acc_rad" => "航点半径 · m",
        "mc_yaw_weight" => "偏航权重",
        "mc_ref_w_n" => "参考角频率 · rad/s",
        "mc_ref_ff" => "参考前馈",
        "mc_ref_ff_max_deg" => "前馈上限 · °/s",
        "mc_rr_int_lim" => "横滚积分限幅",
        "mc_pr_int_lim" => "俯仰积分限幅",
        "mc_yr_int_lim" => "偏航积分限幅",
        "mc_yaw_tq_cutoff" => "偏航力矩截止频率 · Hz",
        "mc_airmode" => "空中模式 · 0–2",
        "mc_slew_rate_s" => "输出变化时间 · s",
        "fw_cruise_airspeed_mps" => "巡航空速 · m/s",
        "fw_cruise_throttle" => "巡航油门",
        "fw_k_airspeed" => "空速增益",
        "fw_k_heading" => "航向增益",
        "fw_max_bank_rad" => "滚转角上限 · rad",
        "fw_k_alt" => "高度 P",
        "fw_k_alt_i" => "高度 I",
        "fw_k_vz" => "垂直速度增益",
        "fw_k_climb_throttle" => "爬升油门增益",
        "fw_max_climb_rate_mps" => "爬升率上限 · m/s",
        "fw_pitch_trim_rad" => "俯仰配平 · rad",
        "fw_max_pitch_rad" => "俯仰角上限 · rad",
        "fw_k_roll_att" => "横滚姿态增益",
        "fw_k_roll_rate" => "横滚角速度增益",
        "fw_k_pitch_att" => "俯仰姿态增益",
        "fw_k_pitch_rate" => "俯仰角速度增益",
        "fw_k_yaw_rate" => "偏航角速度增益",
        "fw_loiter_radius_m" => "盘旋半径 · m",
        "fw_loiter_right" => "向右盘旋",
        "fw_wp_accept_radius" => "航点半径 · m",
        "fw_min_airspeed" => "最低空速 · m/s",
        _ => {
            for (axis, title) in [("roll", "横滚"), ("pitch", "俯仰"), ("yaw", "偏航")] {
                if let Some(rest) = key.strip_prefix(&format!("mc_{axis}")) {
                    return match rest {
                        "_p" => format!("{title}姿态 P"),
                        "rate_max_deg" => format!("{title}角速度上限 · °/s"),
                        _ => format!(
                            "{title}角速度 {}",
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
        "固定翼"
    } else if key.starts_with("mc_") {
        "姿态与角速率"
    } else if key.contains("_land_") || key.contains("_tko_") || key.starts_with("com_") {
        "起降"
    } else if key.starts_with("mpc_thr_") {
        "推力"
    } else if key.starts_with("mpc_") {
        "位置与速度"
    } else {
        "导航"
    }
}
#[test]
fn every_parameter_has_label() {
    let cfg = serde_json::to_value(kestrel_config::config::AutopilotConfig::default()).unwrap();
    for k in cfg.as_object().unwrap().keys() {
        assert_ne!(caption(k), *k);
    }
}
