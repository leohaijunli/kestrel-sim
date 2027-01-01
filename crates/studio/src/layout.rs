//! Shared settings layout. Keep the reading order when the window narrows.
use crate::{
    i18n::tr,
    icons::{self, heading, Icon, GOLD, LILAC, TEAL},
    Msg, Studio, BLUE, MUTED,
};
use iced::{
    widget::{button, column, container, row, text, Column},
    Color, Element,
    Length::Fill,
    Theme,
};

pub fn panel(
    label: &'static str,
    glyph: Icon,
    tint: Color,
    content: Column<'static, Msg>,
) -> Element<'static, Msg> {
    container(column![heading(label, glyph, tint), content].spacing(14))
        .width(Fill)
        .padding(15)
        .style(|_: &Theme| {
            container::Style::default()
                .background(iced::color!(0x16202d))
                .border(
                    iced::Border::default()
                        .color(iced::color!(0x2d4053))
                        .rounded(9)
                        .width(1),
                )
        })
        .into()
}

impl Studio {
    fn settings_grid(&self, mut groups: Vec<Element<'static, Msg>>) -> Element<'static, Msg> {
        let mut grid = column![].spacing(14);
        let mut groups = groups.drain(..);
        while let Some(left) = groups.next() {
            if !self.compact {
                if let Some(right) = groups.next() {
                    grid = grid.push(row![left, right].spacing(14));
                    continue;
                }
            }
            grid = grid.push(left);
        }
        grid.into()
    }

    pub fn weather_settings(&self) -> Element<'static, Msg> {
        let mut presets = row![].spacing(8);
        for (i, (name, glyph, tint)) in [
            (tr("晴朗", "Clear"), Icon::Sun, GOLD),
            (tr("阴天", "Overcast"), Icon::Cloud, LILAC),
            (tr("薄雾", "Haze"), Icon::Mist, TEAL),
            (tr("降雨", "Rain"), Icon::Rain, BLUE),
        ]
        .into_iter()
        .enumerate()
        {
            presets = presets.push(icons::tab(name, Some(glyph), tint, false, Msg::Preset(i)));
        }
        let field = |label, key| self.field(label, &format!("/weather/{key}"));
        let cards = vec![
            panel(
                tr("大气条件", "Atmosphere"),
                Icon::Gauge,
                TEAL,
                column![
                    field(tr("海平面气温  °C", "Sea level temp · °C"), "temperature_c"),
                    field(
                        tr("海平面气压  hPa", "Sea level pressure · hPa"),
                        "pressure_hpa"
                    ),
                    field(tr("相对湿度  %", "Humidity · %"), "humidity_pct")
                ]
                .spacing(10),
            ),
            panel(
                tr("阵风与湍流", "Gusts & turbulence"),
                Icon::Weather,
                LILAC,
                column![
                    field(tr("北向阵风  m/s", "North gust · m/s"), "gust_mps"),
                    field(tr("湍流强度  m/s", "Turbulence · m/s"), "turbulence_mps"),
                    field(tr("随机种子", "Random seed"), "seed")
                ]
                .spacing(10),
            ),
            panel(
                tr("能见度与降水", "Visibility & precipitation"),
                Icon::Cloud,
                BLUE,
                column![
                    field(tr("云量  %", "Cloud cover · %"), "cloud_pct"),
                    field(tr("能见度  km", "Visibility · km"), "visibility_km"),
                    field(tr("降雨  mm/h", "Rain · mm/h"), "rain_mm_h")
                ]
                .spacing(10),
            ),
            panel(
                tr("光照", "Sun position"),
                Icon::Sun,
                GOLD,
                column![
                    field(tr("太阳方位  °", "Sun azimuth · °"), "sun_azimuth_deg"),
                    field(tr("太阳高度  °", "Sun elevation · °"), "sun_elevation_deg")
                ]
                .spacing(10),
            ),
        ];
        column![
            row![
                text(tr("应用预设", "Apply preset")).size(14).color(MUTED),
                presets.wrap()
            ]
            .align_y(iced::Center)
            .spacing(14),
            self.settings_grid(cards)
        ]
        .spacing(16)
        .into()
    }

    pub fn weather_summary(&self) -> Column<'static, Msg> {
        let wind = |label: &'static str, i| {
            row![
                text(label).size(14).color(MUTED).width(Fill),
                text(format!(
                    "{} m/s",
                    self.project.value(&format!("/wind_ned_mps/{i}"))
                ))
                .size(15)
            ]
        };
        column![
            heading(tr("平均风速", "Mean wind"), Icon::Weather, TEAL),
            wind(tr("北向", "North"), 0),
            wind(tr("东向", "East"), 1),
            wind(tr("向下", "Down"), 2),
            button(
                row![
                    text(tr("编辑平均风速", "Edit mean wind")).size(14),
                    icons::icon(Icon::Arrow, BLUE, 15)
                ]
                .align_y(iced::Center)
                .spacing(10)
            )
            .style(button::secondary)
            .on_press(Msg::Page(2)),
            crate::horizontal_rule(1),
            heading(tr("预设范围", "Preset scope"), Icon::Info, LILAC),
            text(tr(
                "预设会更新气象参数，保留平均风速、随机种子和太阳位置。",
                "Presets keep the mean wind, random seed and sun position unchanged."
            ))
            .size(14)
            .color(MUTED)
        ]
        .spacing(14)
        .padding(if self.compact { 12 } else { 20 })
    }

    pub fn sensor_settings(&self, prefix: &str) -> Element<'static, Msg> {
        let mut groups = vec![];
        for (group, title) in [
            (
                "imu_acc",
                crate::i18n::tr("加速度计  ·  m/s²", "Accelerometer · m/s²"),
            ),
            (
                "imu_gyro",
                crate::i18n::tr("陀螺仪  ·  rad/s", "Gyroscope · rad/s"),
            ),
            ("baro", crate::i18n::tr("气压计  ·  Pa", "Barometer · Pa")),
            ("mag", crate::i18n::tr("磁力计", "Magnetometer")),
            ("gps", "GPS"),
        ] {
            let base = format!("{prefix}sensors/{group}");
            let (glyph, tint) = match group {
                "imu_acc" => (Icon::Graph, TEAL),
                "imu_gyro" => (Icon::Orbit, LILAC),
                "baro" => (Icon::Gauge, GOLD),
                "mag" => (Icon::Compass, BLUE),
                _ => (Icon::Target, TEAL),
            };
            let mut fields = column![].spacing(10);
            for key in self
                .project
                .data
                .pointer(&base)
                .unwrap()
                .as_object()
                .unwrap()
                .keys()
            {
                let label = match key.as_str() {
                    "bias" => crate::i18n::tr("偏置", "Bias"),
                    "scale" => crate::i18n::tr("比例误差", "Scale error"),
                    "noise_sigma" => crate::i18n::tr("噪声标准差", "Noise SD"),
                    "drift_sigma_per_s" => crate::i18n::tr("漂移标准差 / 秒", "Drift SD / s"),
                    "pos_sigma_m" => crate::i18n::tr("水平位置  m", "Horizontal pos · m"),
                    "alt_sigma_m" => crate::i18n::tr("高度  m", "Height · m"),
                    "vel_sigma_mps" => crate::i18n::tr("速度  m/s", "Speed · m/s"),
                    "drift_sigma_m_per_s" => {
                        crate::i18n::tr("位置漂移  m/s", "Position drift · m/s")
                    }
                    "satellites" => crate::i18n::tr("卫星数", "Satellites"),
                    "cog_sigma_deg" => crate::i18n::tr("航迹角  °", "Course · °"),
                    "period_s" => crate::i18n::tr("采样周期  s", "Sample period · s"),
                    _ => key,
                };
                fields = fields.push(self.field(label, &format!("{base}/{key}")));
            }
            groups.push(panel(title, glyph, tint, fields));
        }
        column![
            self.field(
                tr("传感器误差模型", "Sensor error model"),
                &format!("{prefix}sensors/enabled")
            ),
            self.settings_grid(groups)
        ]
        .spacing(15)
        .into()
    }
}

pub fn shortcut(page: usize, label: &'static str) -> Element<'static, Msg> {
    let (glyph, tint) = icons::PAGES[page];
    icons::tab(label, Some(glyph), tint, false, Msg::Page(page))
}

impl Studio {
    pub fn setup_links(&self, prefix: &str) -> Element<'static, Msg> {
        let p = &self.project;
        let powered = p.data.get("powered").is_some();
        let hil = p.value(&format!("{prefix}input_mode")) == "hil";
        let card = |i: usize, label: &'static str, value: String| {
            let (glyph, tint) = icons::PAGES[i];
            button(
                column![
                    row![
                        icons::icon(glyph, tint, 18),
                        text(label).size(14).color(tint).width(Fill),
                        icons::icon(Icon::Right, tint, 13)
                    ]
                    .align_y(iced::Center)
                    .spacing(8),
                    text(value).size(15)
                ]
                .spacing(10),
            )
            .width(Fill)
            .padding(12)
            .style(move |theme, state| {
                let mut s = button::secondary(theme, state);
                if matches!(state, button::Status::Active) {
                    s.background = Some(iced::color!(0x16202d).into());
                }
                s.border = s.border.width(1).rounded(7).color(tint.scale_alpha(0.26));
                s
            })
            .on_press(Msg::Page(i))
        };
        let model = if powered {
            "Kestrel-E".into()
        } else {
            p.value(&format!("{prefix}fdm/model"))
        };
        let site = format!(
            "{}°, {}°",
            p.value("/home/lat_deg"),
            p.value("/home/lon_deg")
        );
        let mode = if powered {
            tr("试飞控制器", "Test controller")
        } else if hil {
            tr("外部飞控 · HIL", "External · HIL")
        } else {
            tr("内置飞控 · Direct", "Built-in · Direct")
        };
        row![
            card(if powered { 14 } else { 3 }, tr("机型", "Aircraft"), model),
            card(2, tr("项目起点", "Project Home"), site),
            card(
                if powered {
                    14
                } else if hil {
                    7
                } else {
                    8
                },
                tr("任务控制", "Mission control"),
                mode.into()
            )
        ]
        .spacing(12)
        .into()
    }
}
