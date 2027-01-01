use super::*;
use iced::widget::column;
use iced::Length::FillPortion;
use kestrel_config::physics::{matrix, Physics};
const GREEN: Color = iced::color!(0x41dfac);
const GOLD: Color = iced::color!(0xffba4c);
impl Studio {
    pub(super) fn replace_physics(&mut self, data: Option<Physics>) {
        let k = format!("/vehicles/{}/fdm/physics", self.vehicle);
        self.project.edits.retain(|key, _| !key.starts_with(&k));
        self.project
            .edits
            .insert(k, serde_json::to_string(&data).unwrap());
        self.invalidate();
        self.props.clear();
        self.selected = None;
        self.status.clear();
        self.physics_section = 0;
    }
    fn physics(&self) -> Option<Physics> {
        self.project.draft().ok()?.1.vehicles[self.vehicle]
            .jsbsim()
            .physics
            .clone()
    }
    pub(super) fn results(&self, _prefix: &str) -> Element<'static, Msg> {
        let mut info = column![text(crate::i18n::tr("装配结果", "Assembly")).size(18)].spacing(12);
        if let Some(p) = self.physics() {
            let a = p.assemble().unwrap();
            let ratio = a.thrust / (9.80665 * a.mass);
            for (label, value) in [
                (
                    crate::i18n::tr("总质量", "Mass"),
                    format!("{:.3} kg", a.mass),
                ),
                (
                    crate::i18n::tr("附加载荷", "Payload"),
                    format!("{:.3} kg", a.mass - p.mass),
                ),
                (
                    crate::i18n::tr("额定总推力", "Rated thrust"),
                    format!("{:.1} N", a.thrust),
                ),
                (
                    crate::i18n::tr("推重比", "Thrust / weight"),
                    format!("{ratio:.2}"),
                ),
                (
                    crate::i18n::tr("等油门估算", "Equal throttle"),
                    format!("{:.1} %", 100. / ratio.sqrt()),
                ),
            ] {
                info = info.push(row![
                    text(label).size(14).color(MUTED),
                    horizontal_space(),
                    text(value)
                        .size(15)
                        .color(if ratio <= 1. { GOLD } else { GREEN })
                ]);
            }
            if ratio <= 1. {
                info = info.push(
                    text(crate::i18n::tr(
                        "推力不足，无法悬停",
                        "Not enough thrust to hover",
                    ))
                    .color(GOLD),
                )
            }
            info = info.push(
                text(crate::i18n::tr("组合重心   /   mm", "Combined CG / mm"))
                    .size(14)
                    .color(MUTED),
            );
            for (l, x) in [
                crate::i18n::tr("X   前", "X   Forward"),
                crate::i18n::tr("Y   右", "Y   Right"),
                crate::i18n::tr("Z   下", "Z   Down"),
            ]
            .into_iter()
            .zip(a.cg)
            {
                info = info.push(row![
                    text(l).size(14),
                    horizontal_space(),
                    text(format!("{:+.2}", x * 1000.)).color(BLUE)
                ])
            }
            info = info.push(
                text(crate::i18n::tr(
                    "估算仅考虑总升力，未做力矩配平。",
                    "Lift only. Moments are not trimmed.",
                ))
                .size(13)
                .color(MUTED),
            );
        } else {
            info = info.push(
                text(crate::i18n::tr(
                    "等待有效的物理参数",
                    "Waiting for valid physics settings",
                ))
                .color(MUTED),
            );
        }
        info.into()
    }
    pub(super) fn workbench(&self, prefix: &str) -> Element<'static, Msg> {
        let val = |k: &str| self.project.value(&format!("{prefix}{k}"));
        let name = val("fdm/model");
        let key = format!("{prefix}fdm/physics");
        let enabled = !matches!(self.project.value(&key).as_str(), "" | "null");
        let mut page = column![].spacing(15);
        if !enabled {
            page = page.push(
                text(tr_format!(
                    "{name}   /   原始模型",
                    "{name}   /   Original model"
                ))
                .color(BLUE),
            );
            if Physics::preset(&name).is_none() || val("fdm/control") != "quad_x" {
                return page
                    .push(text(crate::i18n::tr(
                        "请在 CAD 与初始状态中选择 F450、X500 或 Iron Man 650。",
                        "Choose F450, X500 or Iron Man 650 under CAD & initial state.",
                    )))
                    .push(
                        button(crate::i18n::tr("选择机型", "Choose model")).on_press(Msg::Page(3)),
                    )
                    .into();
            }
            page = page.push(text(crate::i18n::tr(
                "启用后，项目会用独立的四旋翼模型计算物理响应。原始模型文件保持不变。",
                "Use a separate quad model for physics. Original files stay unchanged.",
            )));
            if name == "F450" {
                page = page.push(
                    text(crate::i18n::tr(
                        "F450 使用估算的电机和支架参数，将替代原厂动力模型。",
                        "F450 replaces stock dynamics with estimated motor and mount data.",
                    ))
                    .color(GOLD),
                )
            }
            return page
                .push(
                    button(crate::i18n::tr(
                        "启用项目物理参数",
                        "Enable project physics",
                    ))
                    .on_press(Msg::Physics(true)),
                )
                .into();
        }
        let field = |label: &'static str, path: &str| -> Element<'static, Msg> {
            let k = format!("{key}/{path}");
            column![
                text(label).size(14).color(MUTED),
                text_input(crate::i18n::tr("数值", "Value"), &self.project.value(&k))
                    .size(16)
                    .padding(9)
                    .on_input(move |s| Msg::Edit(k.clone(), s))
            ]
            .spacing(5)
            .width(Fill)
            .into()
        };
        let xyz = |path: &str| {
            row![
                field(
                    crate::i18n::tr("X   前", "X   Forward"),
                    &format!("{path}/0")
                ),
                field(crate::i18n::tr("Y   右", "Y   Right"), &format!("{path}/1")),
                field(crate::i18n::tr("Z   下", "Z   Down"), &format!("{path}/2"))
            ]
            .spacing(9)
        };
        let sel = self.physics_section;
        let mut tabs = row![].spacing(6);
        for (i, t) in [
            crate::i18n::tr("机体与惯量", "Body & inertia"),
            "M1",
            "M2",
            "M3",
            "M4",
            crate::i18n::tr("载荷", "Payload"),
            crate::i18n::tr("动力与电池", "Power & battery"),
        ]
        .iter()
        .enumerate()
        {
            use icons::{Icon, LILAC, TEAL};
            let (glyph, tint) = match i {
                0 => (Some(Icon::Cube), BLUE),
                5 => (Some(Icon::Layers), LILAC),
                6 => (Some(Icon::Power), GOLD),
                _ => (None, TEAL),
            };
            tabs = tabs.push(icons::tab(t, glyph, tint, i == sel, Msg::Section(i)));
        }
        page = page.push(
            row![
                container(tabs.wrap()).width(Fill),
                button(crate::i18n::tr("恢复原模型", "Restore model"))
                    .style(button::text)
                    .on_press(Msg::Physics(false))
            ]
            .align_y(iced::Center),
        );
        let mut left = column![].spacing(12);
        let mut views = row![
            text(crate::i18n::tr("三维装配", "3D assembly")).size(18),
            horizontal_space()
        ]
        .align_y(iced::Center)
        .spacing(5);
        for (i, t) in [
            crate::i18n::tr("轴测", "Iso"),
            crate::i18n::tr("俯视", "Top"),
            crate::i18n::tr("侧视", "Side"),
        ]
        .iter()
        .enumerate()
        {
            views = views.push(
                button(text(*t).size(14))
                    .on_press(Msg::Projection(i))
                    .style(if self.projection == i {
                        button::primary
                    } else {
                        button::text
                    }),
            );
        }
        left = left.push(views);
        if let Some(p) = self.physics() {
            let f = val("cad_stl");
            let visual = val("visual_model");
            let path = if f.is_empty() {
                root().join("assets/aircraft").join(match visual.as_str() {
                    "x500" => "x500.stl",
                    "ironman650" | "tarot650" => "tarot650.stl",
                    _ => "iris.stl",
                })
            } else {
                self.project.path.parent().unwrap().join(f)
            };
            let id = format!("{path:?}/{}/{sel}/{p:?}", self.projection);
            let mut cache = self.preview.borrow_mut();
            if cache.as_ref().is_none_or(|(k, _)| *k != id) {
                *cache = diagram::assembly(&path, self.projection, &p, sel).map(|img| (id, img));
            }
            if let Some((_, img)) = cache.as_ref() {
                left = left.push(image(img.clone()).width(Fill));
            } else {
                left =
                    left.push(text(crate::i18n::tr("无法加载 STL", "Cannot load STL")).color(GOLD));
            }
            left = left
                .push(
                    row![
                        text(crate::i18n::tr("●  重心", "●  CG")).color(GREEN),
                        text(crate::i18n::tr("○  载荷", "○  Load")).color(GOLD),
                        text(crate::i18n::tr("○  逆时针", "○  CCW")).color(BLUE),
                        text(crate::i18n::tr("○  顺时针", "○  CW")).color(iced::color!(0xbd97ff))
                    ]
                    .spacing(14),
                )
                .push(
                    text(crate::i18n::tr(
                        "三色线为惯量主轴，箭头表示推力方向。",
                        "Colors show principal axes. Arrows show thrust.",
                    ))
                    .size(14)
                    .color(MUTED),
                )
                .push(horizontal_rule(1))
                .push(
                    text(crate::i18n::tr(
                        "组合惯量矩阵   /   kg·m²",
                        "Combined inertia / kg·m²",
                    ))
                    .size(17),
                );
            for r in matrix(p.assemble().unwrap().inertia) {
                let mut values = row![].spacing(4);
                for v in r {
                    values = values.push(
                        text(format!("{v:+.5}"))
                            .font(Font::MONOSPACE)
                            .size(15)
                            .width(Fill)
                            .color(BLUE),
                    );
                }
                left = left.push(values);
            }
        } else {
            left = left.push(
                text(crate::i18n::tr(
                    "请检查输入，修正后将自动更新预览。",
                    "Correct the inputs to refresh the preview.",
                ))
                .color(GOLD),
            );
        }
        let mut right = column![].spacing(14);
        let active = self.project.value(&format!("{key}/power/enabled")) == "true";
        match sel {
            6 => {
                let k = format!("{key}/power/enabled");
                right = right
                    .push(
                        checkbox(
                            crate::i18n::tr(
                                "启用桨叶选型和电池放电",
                                "Model propellers and battery discharge",
                            ),
                            active,
                        )
                        .on_toggle(move |b| Msg::Edit(k.clone(), b.to_string())),
                    )
                    .push(
                        text(crate::i18n::tr(
                            "四电机共用一组参数   /   估算预设",
                            "Shared motor settings / estimates",
                        ))
                        .size(14)
                        .color(BLUE),
                    );
                let mut kits = row![].spacing(5);
                for (i, label) in ["420 KV · 12″", "380 KV · 13″", "340 KV · 14″"]
                    .into_iter()
                    .enumerate()
                {
                    kits = kits.push(
                        button(text(label).size(14))
                            .style(button::secondary)
                            .on_press(Msg::PowerKit(i)),
                    );
                }
                right = right
                    .push(kits)
                    .push(
                        row![
                            field(
                                crate::i18n::tr("电机 KV   /   rpm/V", "Motor KV · rpm/V"),
                                "power/kv"
                            ),
                            field(
                                crate::i18n::tr("桨径   /   in", "Diameter · in"),
                                "power/diameter_in"
                            )
                        ]
                        .spacing(10),
                    )
                    .push(
                        row![
                            field(crate::i18n::tr("推力系数 Ct", "Thrust Ct"), "power/ct"),
                            field(crate::i18n::tr("转矩系数 Cq", "Torque Cq"), "power/cq")
                        ]
                        .spacing(10),
                    )
                    .push(horizontal_rule(1))
                    .push(
                        text(crate::i18n::tr("锂聚合物电池   /   LiPo", "LiPo battery"))
                            .color(BLUE),
                    )
                    .push(
                        row![
                            field(crate::i18n::tr("串数 S", "Cells in series"), "power/cells"),
                            field(
                                crate::i18n::tr("容量   /   Ah", "Capacity · Ah"),
                                "power/capacity_ah"
                            ),
                            field(
                                crate::i18n::tr("初始 SOC   /   0–1", "Initial SOC · 0–1"),
                                "power/initial_soc"
                            )
                        ]
                        .spacing(8),
                    )
                    .push(
                        row![
                            field(
                                crate::i18n::tr("整包内阻   /   Ω", "Pack resistance · Ω"),
                                "power/resistance"
                            ),
                            field(
                                crate::i18n::tr("电驱效率   /   0–1", "Drive efficiency · 0–1"),
                                "power/efficiency"
                            ),
                            field(
                                crate::i18n::tr("机载功耗   /   W", "Avionics · W"),
                                "power/aux_w"
                            )
                        ]
                        .spacing(8),
                    )
                    .push(field(
                        crate::i18n::tr(
                            "本地 PX4 电池端口   /   0 关闭",
                            "PX4 battery port · 0 off",
                        ),
                        "power/px4_port",
                    ))
                    .push(
                        text(crate::i18n::tr(
                            "仅在已适配电池消息的 SITL 上启用端口。",
                            "Enable only for SITL builds with battery message support.",
                        ))
                        .size(13)
                        .color(MUTED),
                    );
                if let Some(p) = self.physics().filter(|p| p.power.enabled) {
                    let s = p.power;
                    let (omega, k, arm) = s.coefficients().unwrap();
                    left = left
                        .push(horizontal_rule(1))
                        .push(
                            text(tr_format!(
                                "{}S   ·   {:.1} Wh   ·   额定转速 {:.0} rpm",
                                "{}S   ·   {:.1} Wh   ·   Rated {:.0} rpm",
                                s.cells,
                                s.capacity_ah * 3.7 * s.cells as f64,
                                omega * 60. / std::f64::consts::TAU
                            ))
                            .color(GREEN),
                        )
                        .push(
                            text(tr_format!(
                                "推力系数 {k:.3e}    /    反扭矩臂 {:.2} mm",
                                "Thrust coeff. {k:.3e}    /    Torque arm {:.2} mm",
                                arm * 1000.
                            ))
                            .size(14)
                            .color(MUTED),
                        );
                }
            }
            0 => {
                right = right
                    .push(text(crate::i18n::tr("空机质量与重心", "Empty mass & CG")).size(18))
                    .push(field(crate::i18n::tr("空机质量   /   kg", "Empty mass · kg"), "mass"))
                    .push(text(crate::i18n::tr("基准点坐标   /   m", "Datum · m")).size(14).color(BLUE))
                    .push(xyz("cg"))
                    .push(horizontal_rule(1))
                    .push(text(crate::i18n::tr("空机惯量   /   kg·m²", "Empty inertia · kg·m²")).size(18))
                    .push(
                        row![
                            field("Ixx", "inertia/0"),
                            field("Iyy", "inertia/1"),
                            field("Izz", "inertia/2")
                        ]
                        .spacing(9),
                    )
                    .push(
                        row![
                            field("Ixy", "inertia/3"),
                            field("Ixz", "inertia/4"),
                            field("Iyz", "inertia/5")
                        ]
                        .spacing(9),
                    )
                    .push(
                        text(crate::i18n::tr("绕空机重心，采用机体前、右、下坐标系。非对角项按矩阵实际符号输入。", "About empty CG in forward, right, down axes. Enter signed matrix values."))
                            .color(MUTED)
                            .size(14),
                    );
            }
            5 => {
                for (i, title) in [
                    crate::i18n::tr("电池", "Battery"),
                    crate::i18n::tr("云台与相机", "Gimbal & camera"),
                    crate::i18n::tr("任务载荷", "Payload"),
                ]
                .iter()
                .enumerate()
                {
                    right = right
                        .push(
                            row![
                                text(*title).size(17).width(Fill),
                                field(
                                    crate::i18n::tr("质量   /   kg", "Mass · kg"),
                                    &format!("loads/{i}/mass")
                                )
                            ]
                            .align_y(iced::Center),
                        )
                        .push(xyz(&format!("loads/{i}/pos")));
                }
                right = right.push(
                    text(crate::i18n::tr("位置单位为米。按点质量计算，填 0 停用。请勿重复计入空机已有的部件。", "Point masses in meters. Set mass to 0 to disable. Exclude parts already in empty mass."))
                        .size(14)
                        .color(MUTED),
                );
            }
            i => {
                let path = format!("motors/{}", i - 1);
                let k = format!("{key}/{path}/ccw");
                right = right
                    .push(
                        text(tr_format!(
                            "M{i}   /   {}  ·  安装位置   m",
                            "M{i}   /   {}  ·  Mount · m",
                            [
                                crate::i18n::tr("右前", "Front right"),
                                crate::i18n::tr("左后", "Rear left"),
                                crate::i18n::tr("左前", "Front left"),
                                crate::i18n::tr("右后", "Rear right")
                            ][i - 1]
                        ))
                        .size(18),
                    )
                    .push(xyz(&format!("{path}/pos")))
                    .push(
                        checkbox(
                            crate::i18n::tr("逆时针旋转（从上方看）", "CCW viewed from above"),
                            self.project.value(&k) == "true",
                        )
                        .on_toggle(move |v| Msg::Edit(k.clone(), v.to_string())),
                    )
                    .push(horizontal_rule(1))
                    .push(text(crate::i18n::tr("电机与螺旋桨", "Motor & propeller")).size(18));
                if active {
                    right = right
                        .push(
                            text(crate::i18n::tr(
                                "转速、推力与反扭矩系数由动力选型统一计算。",
                                "The power preset determines RPM, thrust and torque coefficients.",
                            ))
                            .size(14)
                            .color(BLUE),
                        )
                        .push(
                            button(crate::i18n::tr("动力与电池", "Power & battery"))
                                .on_press(Msg::Section(6)),
                        );
                } else {
                    right = right
                        .push(field(
                            crate::i18n::tr("最大角速度   /   rad/s", "Max speed · rad/s"),
                            &format!("{path}/omega"),
                        ))
                        .push(field(
                            crate::i18n::tr("推力系数   /   N·s²/rad²", "Thrust · N·s²/rad²"),
                            &format!("{path}/k"),
                        ))
                        .push(field(
                            crate::i18n::tr("反扭矩与推力之比   /   m", "Torque / thrust · m"),
                            &format!("{path}/arm"),
                        ));
                }
                right = right.push(field(
                    crate::i18n::tr(
                        "桨叶轴向惯量 / kg·m²（0 使用预设）",
                        "Rotor inertia · kg·m² (0 preset)",
                    ),
                    &format!("{path}/prop_izz"),
                ));
                right = right.push(
                    row![
                        field(
                            crate::i18n::tr("加速时间常数   /   s", "Spin-up · s"),
                            &format!("{path}/rise")
                        ),
                        field(
                            crate::i18n::tr("减速时间常数   /   s", "Spin-down · s"),
                            &format!("{path}/fall")
                        )
                    ]
                    .spacing(10),
                );
            }
        }
        let card = |body: iced::widget::Column<'static, Msg>| {
            container(body.width(Fill))
                .padding(16)
                .style(|_: &Theme| container::Style::default().background(iced::color!(0x171f2a)))
        };
        if self.compact {
            page = page
                .push(card(left).width(Fill))
                .push(card(right).width(Fill));
        } else {
            page = page.push(
                row![
                    card(left).width(FillPortion(53)),
                    card(right).width(FillPortion(47))
                ]
                .spacing(14),
            );
        }
        let result = match &self.report {
            None => text(crate::i18n::tr(
                "用当前草稿加载 JSBSim 并核对质量、重心及惯量。",
                "Load this draft in JSBSim to check mass, CG and inertia.",
            ))
            .color(MUTED),
            Some(r) if r.issues.is_empty() => text(crate::i18n::tr(
                "JSBSim 已验证质量、重心和六个惯量分量",
                "JSBSim verified mass, CG and all six inertia components",
            ))
            .color(GREEN),
            Some(r) => text(r.issues.join("  ")).color(GOLD),
        };
        page.push(
            row![
                button(crate::i18n::tr("加载并回读", "Load & verify")).on_press(Msg::Verify),
                result.size(14)
            ]
            .spacing(15)
            .align_y(iced::Center),
        )
        .into()
    }
}
