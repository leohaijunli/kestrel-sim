//! Powered fixed-wing experiment, SI units. Keep extension data on sparse saves.
use super::*;
use iced::widget::column;
use serde_json::Value;
pub fn check(doc: &Value) -> Result<(), String> {
    let Some(a) = doc.get("powered") else {
        return Ok(());
    };
    if doc["vehicles"].as_array().map(Vec::len) != Some(1)
        || doc["vehicles"][0]["fdm"]["model"] != "KestrelE"
        || doc["vehicles"][0]["fdm"]["control"] != "fixed_wing"
        || doc["dt"] != 0.004
        || doc["wind_ned_mps"]
            .as_array()
            .is_none_or(|v| v.iter().any(|n| n.as_f64() != Some(0.)))
    {
        return Err("动力试飞仅支持单架 KestrelE、无风、250 Hz".into());
    }
    let schema: Value = serde_json::from_str(include_str!("../../../config/powered.json")).unwrap();
    for key in schema["powered"].as_object().unwrap().keys() {
        let x = a[key].as_f64().ok_or_else(|| format!("{key} 需要数值"))?;
        if if key == "cm_alpha" {
            !(-3.0..0.).contains(&x)
        } else {
            x <= 0.
        } {
            return Err(format!("请检查 {key}"));
        }
    }
    let f = |k: &str| a[k].as_f64().unwrap();
    let i = [f("ixx"), f("iyy"), f("izz")];
    if i.iter().any(|x| 2. * x > i.iter().sum::<f64>() + 1e-8) {
        return Err("主惯量违反三角不等式".into());
    }
    if f("efficiency") > 1.
        || f("throw_deg") > 40.
        || f("cl0") >= f("cl_max")
        || !(10.0..=40.).contains(&f("bank_deg"))
        || !(20.0..=100.).contains(&f("altitude_m"))
        || !(10.0..=35.).contains(&f("speed_mps"))
    {
        return Err("检查效率、舵限、升力及任务范围".into());
    }
    if f("mass_kg") * 9.81
        > 0.51
            * f("speed_mps").powi(2)
            * f("area_m2")
            * f("cl_max")
            * f("bank_deg").to_radians().cos()
    {
        return Err("盘旋升力裕量不足".into());
    }
    Ok(())
}

impl Studio {
    fn wing_num(&self, k: &str) -> f64 {
        self.project
            .value(&format!("/powered/{k}"))
            .parse::<f64>()
            .unwrap_or(0.)
    }
    pub fn wing_info(&self) -> Element<'static, Msg> {
        let f = |k| self.wing_num(k);
        let w = f("mass_kg") * 9.80665;
        let area = f("area_m2");
        let bank = f("bank_deg").to_radians();
        let v = f("speed_mps");
        let mut info = column![text("设计点估算").size(18)].spacing(12);
        for (key, x, unit) in [
            ("翼载荷", w / area, "N/m²"),
            ("展弦比", f("span_m").powi(2) / area, ""),
            (
                "平飞失速速度",
                (2. * w / (1.225 * area * f("cl_max"))).sqrt(),
                "m/s",
            ),
            ("盘旋半径", v * v / (9.80665 * bank.tan()), "m"),
            ("静推重比", f("max_thrust_n") / w, ""),
        ] {
            info = info.push(row![
                text(key).color(MUTED).size(14),
                horizontal_space(),
                text(if x.is_finite() {
                    format!("{x:.2} {unit}")
                } else {
                    "—".into()
                })
                .color(BLUE)
                .size(15)
            ]);
        }
        info.push(text("无风 · 标准海平面密度").size(13).color(MUTED))
            .into()
    }
    pub fn launch_wing_sitl(&mut self) -> Result<(), String> {
        if !cfg!(target_os = "linux") {
            return Err("固定翼 PX4 SITL 联调需要 Linux".into());
        }
        if self.child.is_some() {
            return Err("已有任务运行中".into());
        }
        let (doc, _) = self.project.draft()?;
        if doc.get("powered").is_none() {
            return Err("请打开 Kestrel-E 动力固定翼项目".into());
        }
        check(&doc)?;
        let build = PathBuf::from(self.px4_build.trim());
        if !build.join("bin/px4").is_file()
            || !build.join("etc/init.d-posix/px4-rc.mavlinksim").is_file()
        {
            return Err("请选择包含 MAVLink 模拟器的 PX4 1.18 SITL 构建目录".into());
        }
        let qgc = PathBuf::from(self.qgc_executable.trim());
        if !qgc.is_file() {
            return Err("请填写 QGroundControl 可执行文件路径".into());
        }
        self.project.save()?;
        let config = runs::prepare(&self.project)?;
        let directory = config.parent().unwrap();
        let log = std::fs::File::create(directory.join("sitl.log")).map_err(|e| e.to_string())?;
        self.child = Some(
            Command::new(python())
                .arg("-u")
                .arg(root().join("python/fw_sitl.py"))
                .arg(build)
                .arg(directory)
                .arg("--config")
                .arg(&config)
                .arg("--qgc")
                .arg(qgc)
                .arg("--studio-pipe")
                .stdin(std::process::Stdio::piped())
                .stderr(log.try_clone().map_err(|e| e.to_string())?)
                .stdout(log)
                .spawn()
                .map_err(|e| e.to_string())?,
        );
        self.wing_sitl = Some(directory.to_owned());
        self.status = format!(
            "在 QGC 导入并上传 {}",
            directory.join("Kestrel-E.plan").display()
        );
        Ok(())
    }

    pub fn wing_editor(&self) -> Element<'static, Msg> {
        let mut tabs = row![].spacing(8);
        let section = self.physics_section.min(3);
        for (i, name) in ["气动系数", "机体与惯量", "推进与舵面", "试飞任务"]
            .iter()
            .enumerate()
        {
            tabs = tabs.push(
                button(text(*name).size(15))
                    .padding([8, 12])
                    .style(if i == section {
                        button::primary
                    } else {
                        button::secondary
                    })
                    .on_press(Msg::Section(i)),
            );
        }
        let fields: &[(&str, &str)] = match section {
            0 => &[
                ("零迎角升力  CL0", "cl0"),
                ("升力斜率  / rad", "cla"),
                ("最大升力  CLmax", "cl_max"),
                ("零升阻力  CD0", "cd0"),
                ("诱导阻力系数  k", "induced"),
                ("俯仰稳定性  Cmα", "cm_alpha"),
            ],
            1 => &[
                ("质量  kg", "mass_kg"),
                ("机翼面积  m²", "area_m2"),
                ("翼展  m", "span_m"),
                ("Ixx  kg·m²", "ixx"),
                ("Iyy  kg·m²", "iyy"),
                ("Izz  kg·m²", "izz"),
            ],
            2 => &[
                ("静推力  N", "max_thrust_n"),
                ("输入功率  W", "power_w"),
                ("推进效率", "efficiency"),
                ("电机时间常数  s", "motor_tau_s"),
                ("舵机时间常数  s", "servo_tau_s"),
                ("舵偏限制  °", "throw_deg"),
                ("升降舵  Cmδe", "cm_e"),
                ("副翼  Clδa", "cl_a"),
                ("方向舵  Cnδr", "cn_r"),
            ],
            _ => &[
                ("相对高度  m", "altitude_m"),
                ("目标空速  m/s", "speed_mps"),
                ("右盘旋坡度  °", "bank_deg"),
            ],
        };
        let mut body = column![
            tabs,
            text("Kestrel-E    /    电动固定翼    ·    JSBSim  6-DOF")
                .color(BLUE)
                .size(16)
        ]
        .spacing(13);
        for pair in fields.chunks(2) {
            let mut r = row![].spacing(18);
            for &(label, k) in pair {
                let key = format!("/powered/{k}");
                r = r.push(
                    column![
                        text(label).size(14).color(MUTED),
                        text_input("数值", &self.project.value(&key))
                            .on_input(move |s| Msg::Edit(key.clone(), s))
                            .padding(7)
                    ]
                    .spacing(4)
                    .width(Fill),
                );
            }
            body = body.push(r);
        }
        if section == 0 {
            let f = |k| self.wing_num(k);
            body = body
                .push(row![
                    text("升力曲线   CL").color(BLUE),
                    horizontal_space(),
                    text("舵面中立   ·   迎角 (°)").size(14).color(MUTED)
                ])
                .push(
                    image(curve(f("cl0"), f("cla"), f("cl_max")))
                        .width(Fill)
                        .height(114)
                        .content_fit(iced::ContentFit::Fill),
                )
                .push(
                    row![
                        text("−10°"),
                        horizontal_space(),
                        text("0°"),
                        horizontal_space(),
                        text("10°"),
                        horizontal_space(),
                        text("20°")
                    ]
                    .spacing(4),
                );
        }
        if section == 3 {
            body = body
                .push(button("设置初始位置  ·  Home").on_press(Msg::Page(2)))
                .push(text("滑轨弹射 → 爬升 → 定高巡航 12 s → 右转一圈"))
                .push(text("高度 20–100 m    空速 10–35 m/s    坡度 10–40°").color(MUTED));
            if cfg!(target_os = "linux") {
                body = body
                    .push(horizontal_rule(1))
                    .push(text("PX4 1.18 SITL 与 QGroundControl").size(18))
                    .push(
                        text_input("PX4 SITL 构建目录", &self.px4_build)
                            .on_input(Msg::Px4Build)
                            .padding(7),
                    )
                    .push(
                        text_input("QGroundControl 可执行文件", &self.qgc_executable)
                            .on_input(Msg::QgcExecutable)
                            .padding(7),
                    )
                    .push(
                        button("保存并启动 PX4 + QGC")
                            .on_press_maybe(self.child.is_none().then_some(Msg::LaunchWingSitl)),
                    )
                    .push(text("在 QGC 打开生成的 Kestrel-E.plan，上传后启动任务。联调空速为 19 m/s，右盘旋半径为 90 m。").size(14).color(MUTED));
            }
        }
        body.push(
            text("保存并启动后计算航迹。场景加载完成后按空格回放。")
                .size(14)
                .color(MUTED),
        )
        .into()
    }
}
fn curve(cl0: f64, slope: f64, limit: f64) -> iced::widget::image::Handle {
    use tiny_skia::*;
    let mut map = Pixmap::new(1080, 180).unwrap();
    map.fill(Color::from_rgba8(18, 31, 43, 255));
    let mut stroke = |points: Vec<(f32, f32)>, color: Color, w: f32| {
        let mut path = PathBuilder::new();
        path.move_to(points[0].0, points[0].1);
        for (x, y) in points.into_iter().skip(1) {
            path.line_to(x, y);
        }
        let mut paint = Paint::default();
        paint.set_color(color);
        if let Some(p) = path.finish() {
            map.stroke_path(
                &p,
                &paint,
                &Stroke {
                    width: w,
                    ..Default::default()
                },
                Transform::identity(),
                None,
            );
        }
    };
    for i in 0..=6 {
        let x = 180. * i as f32;
        stroke(
            vec![(x, 0.), (x, 180.)],
            Color::from_rgba8(50, 74, 94, 255),
            1.5,
        );
    }
    for y in [22., 76., 130.] {
        stroke(
            vec![(0., y), (1080., y)],
            Color::from_rgba8(50, 74, 94, 255),
            2.,
        );
    }
    let cap = if limit.is_finite() {
        limit.abs().min(4.)
    } else {
        0.
    };
    stroke(
        (0..=180)
            .map(|i| {
                let x = i as f64 / 6. - 10.;
                let cl = (cl0 + slope * x.to_radians()).clamp(-cap, cap);
                (i as f32 * 6., 130. - cl as f32 * 80.)
            })
            .collect(),
        Color::from_rgba8(83, 191, 237, 255),
        4.,
    );
    iced::widget::image::Handle::from_rgba(1080, 180, map.take())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn project() -> (tempfile::TempDir, Project) {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("wing.json");
        std::fs::write(&path, include_str!("../../../config/powered.json")).unwrap();
        (dir, Project::open(path).unwrap())
    }
    #[test]
    fn powered_save_reopen_and_archive() {
        let (_dir, mut p) = project();
        p.edits.insert("/powered/power_w".into(), "580".into());
        p.edits.insert("/powered/bank_deg".into(), "20".into());
        p.save().unwrap();
        let q = Project::open(p.path).unwrap();
        assert_eq!(q.value("/powered/power_w"), "580");
        let archive = runs::prepare(&q).unwrap();
        let value: Value =
            serde_json::from_str(&std::fs::read_to_string(archive).unwrap()).unwrap();
        assert_eq!(value["powered"]["bank_deg"], 20);
        assert_eq!(value["rail"]["length_m"], 6.0);
    }
    #[test]
    fn refuse_unflyable_values() {
        let (_dir, mut p) = project();
        for (k, v) in [
            ("speed_mps", "10"),
            ("mass_kg", "-1"),
            ("iyy", "3"),
            ("cm_alpha", "0.2"),
            ("motor_tau_s", "null"),
        ] {
            p.edits.clear();
            p.edits.insert(format!("/powered/{k}"), v.into());
            assert!(p.draft().is_err());
        }
    }
}
