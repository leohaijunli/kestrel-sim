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
        let mut info = column![text("装配结果").size(18)].spacing(12);
        if let Some(p) = self.physics() {
            let a = p.assemble().unwrap();
            let ratio = a.thrust / (9.80665 * a.mass);
            for (label, value) in [
                ("总质量", format!("{:.3} kg", a.mass)),
                ("附加载荷", format!("{:.3} kg", a.mass - p.mass)),
                ("总推力上限", format!("{:.1} N", a.thrust)),
                ("推重比", format!("{ratio:.2}")),
                ("等油门估算", format!("{:.1} %", 100. / ratio.sqrt())),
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
                info = info.push(text("推力不足，无法悬停").color(GOLD))
            }
            info = info.push(text("组合重心   /   mm").size(14).color(MUTED));
            for (l, x) in ["X   前", "Y   右", "Z   下"].into_iter().zip(a.cg) {
                info = info.push(row![
                    text(l).size(14),
                    horizontal_space(),
                    text(format!("{:+.2}", x * 1000.)).color(BLUE)
                ])
            }
            info = info.push(
                text("估算仅考虑总升力，未做力矩配平。")
                    .size(13)
                    .color(MUTED),
            );
        } else {
            info = info.push(text("等待有效的物理参数").color(MUTED));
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
            page = page.push(text(format!("{name}   /   原始模型")).color(BLUE));
            if Physics::preset(&name).is_none() || val("fdm/control") != "quad_x" {
                return page
                    .push(text(
                        "请在 CAD 与初始状态中选择 F450、X500 或 Iron Man 650。",
                    ))
                    .push(button("选择机型").on_press(Msg::Page(3)))
                    .into();
            }
            page = page.push(text(
                "启用后，项目会用独立的四旋翼模型计算物理响应。原始模型文件保持不变。",
            ));
            if name == "F450" {
                page = page
                    .push(text("F450 使用估算的电机和支架参数，将替代原厂动力模型。").color(GOLD))
            }
            return page
                .push(button("启用项目物理参数").on_press(Msg::Physics(true)))
                .into();
        }
        let field = |label: &'static str, path: &str| -> Element<'static, Msg> {
            let k = format!("{key}/{path}");
            column![
                text(label).size(14).color(MUTED),
                text_input("数值", &self.project.value(&k))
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
                field("X   前", &format!("{path}/0")),
                field("Y   右", &format!("{path}/1")),
                field("Z   下", &format!("{path}/2"))
            ]
            .spacing(9)
        };
        let sel = self.physics_section;
        let mut tabs = row![].spacing(6);
        for (i, t) in ["机体与惯量", "M1", "M2", "M3", "M4", "载荷"]
            .iter()
            .enumerate()
        {
            tabs = tabs.push(
                button(text(*t).size(15))
                    .padding([8, 12])
                    .style(if i == sel {
                        button::primary
                    } else {
                        button::secondary
                    })
                    .on_press(Msg::Section(i)),
            );
        }
        page = page.push(
            row![
                tabs,
                horizontal_space(),
                button("恢复原模型")
                    .style(button::text)
                    .on_press(Msg::Physics(false))
            ]
            .align_y(iced::Center),
        );
        let mut left = column![].spacing(12);
        let mut views = row![text("三维装配").size(18), horizontal_space()]
            .align_y(iced::Center)
            .spacing(5);
        for (i, t) in ["轴测", "俯视", "侧视"].iter().enumerate() {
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
                left = left.push(text("无法加载 STL").color(GOLD));
            }
            left = left
                .push(
                    row![
                        text("●  重心").color(GREEN),
                        text("○  载荷").color(GOLD),
                        text("○  逆时针").color(BLUE),
                        text("○  顺时针").color(iced::color!(0xbd97ff))
                    ]
                    .spacing(14),
                )
                .push(
                    text("三色线为惯量主轴，箭头表示推力方向。")
                        .size(14)
                        .color(MUTED),
                )
                .push(horizontal_rule(1))
                .push(text("组合惯量矩阵   /   kg·m²").size(17));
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
            left = left.push(text("请检查输入，修正后将自动更新预览。").color(GOLD));
        }
        let mut right = column![].spacing(14);
        match sel {
            0 => {
                right = right
                    .push(text("空机质量与重心").size(18))
                    .push(field("空机质量   /   kg", "mass"))
                    .push(text("基准点坐标   /   m").size(14).color(BLUE))
                    .push(xyz("cg"))
                    .push(horizontal_rule(1))
                    .push(text("空机惯量   /   kg·m²").size(18))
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
                        text("绕空机重心，采用机体前、右、下坐标系。非对角项按矩阵实际符号输入。")
                            .color(MUTED)
                            .size(14),
                    );
            }
            5 => {
                for (i, title) in ["电池", "云台与相机", "任务载荷"].iter().enumerate() {
                    right = right
                        .push(
                            row![
                                text(*title).size(17).width(Fill),
                                field("质量   /   kg", &format!("loads/{i}/mass"))
                            ]
                            .align_y(iced::Center),
                        )
                        .push(xyz(&format!("loads/{i}/pos")));
                }
                right = right.push(
                    text("位置单位为米。按点质量计算，填 0 停用。请勿重复计入空机已有的部件。")
                        .size(14)
                        .color(MUTED),
                );
            }
            i => {
                let path = format!("motors/{}", i - 1);
                let k = format!("{key}/{path}/ccw");
                right = right
                    .push(
                        text(format!(
                            "M{i}   /   {}  ·  安装位置   m",
                            ["右前", "左后", "左前", "右后"][i - 1]
                        ))
                        .size(18),
                    )
                    .push(xyz(&format!("{path}/pos")))
                    .push(
                        checkbox("逆时针旋转（从上方看）", self.project.value(&k) == "true")
                            .on_toggle(move |v| Msg::Edit(k.clone(), v.to_string())),
                    )
                    .push(horizontal_rule(1))
                    .push(text("电机与螺旋桨").size(18))
                    .push(field("最大角速度   /   rad/s", &format!("{path}/omega")))
                    .push(field("推力系数   /   N·s²/rad²", &format!("{path}/k")))
                    .push(field("反扭矩与推力之比   /   m", &format!("{path}/arm")))
                    .push(
                        row![
                            field("加速时间常数   /   s", &format!("{path}/rise")),
                            field("减速时间常数   /   s", &format!("{path}/fall"))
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
            None => text("用当前草稿加载 JSBSim 并核对质量、重心及惯量。").color(MUTED),
            Some(r) if r.issues.is_empty() => {
                text("JSBSim 已验证质量、重心和六个惯量分量").color(GREEN)
            }
            Some(r) => text(r.issues.join("  ")).color(GOLD),
        };
        page.push(
            row![button("加载并回读").on_press(Msg::Verify), result.size(14)]
                .spacing(15)
                .align_y(iced::Center),
        )
        .into()
    }
}
