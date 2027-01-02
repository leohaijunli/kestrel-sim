//! Native project operations. Destructive actions never bypass the confirmation.
use super::*;
use crate::{
    i18n::tr,
    icons::{self, Icon, GOLD, RED, TEAL},
    project::Fleet,
};
use iced::widget::column;
#[derive(Clone, Copy, Debug)]
pub enum Restore {
    Sensors,
    Conservative,
    Controls,
    Dynamics,
}
#[derive(Clone, Debug)]
pub enum Action {
    Browse,
    Open(PathBuf),
    Preview,
    Target(String),
    Folder,
    Export,
    Copy,
    Fleet(Fleet),
    Undo,
    Confirm,
    Cancel,
    Restore(Restore),
    Environment(bool),
    Checked(Result<String, String>),
}
pub enum Dialog {
    Confirm(Action, String),
    Preview {
        json: String,
        path: String,
        notice: Option<Result<String, String>>,
    },
    Error(String),
    Environment {
        busy: bool,
        install: bool,
        output: Result<String, String>,
    },
}
impl Studio {
    pub fn installing(&self) -> bool {
        matches!(self.dialog, Some(Dialog::Environment { busy: true, .. }))
    }
    fn project_locked(&self) -> bool {
        self.child.is_some() || self.sitl.active() || self.listening || self.analysis.busy
    }
    pub fn fleet_actions(&self, count: usize) -> Element<'static, Msg> {
        let single =
            self.project.data.get("powered").is_some() || self.project.data.get("rail").is_some();
        let mut content = column![row![
            icons::heading(tr("项目飞行器", "Project aircraft"), Icon::Aircraft, BLUE),
            horizontal_space(),
            text(format!("{count} / {}", if single { 1 } else { 16 }))
                .size(14)
                .color(MUTED)
        ]
        .align_y(iced::Center)]
        .spacing(10);
        let can = !self.project_locked();
        if single {
            content = content.push(
                text(tr(
                    "滑轨与动力试飞项目仅支持单机",
                    "Rail and powered projects require one aircraft",
                ))
                .color(MUTED)
                .size(14),
            );
        } else {
            let action = |k| {
                Some(Msg::Files(Action::Fleet(k))).filter(|_| {
                    can && if k == Fleet::Remove {
                        count > 1
                    } else {
                        count < 16
                    }
                })
            };
            content = content.push(
                row![
                    button(tr("新增 F450", "Add F450"))
                        .on_press_maybe(action(Fleet::Add))
                        .style(button::primary),
                    button(tr("复制所选", "Duplicate")).on_press_maybe(action(Fleet::Duplicate)),
                    button(tr("删除所选", "Remove"))
                        .on_press_maybe(action(Fleet::Remove))
                        .style(button::danger),
                ]
                .spacing(8)
                .wrap(),
            );
            if !can {
                content = content.push(
                    text(tr(
                        "请先结束当前任务",
                        "Finish the active task to edit the fleet",
                    ))
                    .color(GOLD)
                    .size(14),
                )
            } else if count > 1 {
                content = content.push(
                    text(tr(
                        "切换飞行器后，在 CAD 与初始状态中核对位置，避免重叠。",
                        "Check each start position in CAD & initial state to avoid overlap.",
                    ))
                    .size(14)
                    .color(MUTED),
                )
            }
        }
        content.into()
    }
    fn apply_project(&mut self, a: Action) -> Result<Task<Msg>, String> {
        use Action::*;
        if self.project_locked() {
            return Err(tr(
                "请先结束当前任务，再切换项目或更改机队",
                "Finish the current task before replacing project data",
            )
            .into());
        }
        let i = match a {
            Open(path) => {
                let project = Project::open(path)?;
                let mut next = Studio::new(project, 0);
                next.compact = self.compact;
                next.review_generation = self.review_generation + 1;
                next.generation = self.generation + 1;
                next.px4_build = self.px4_build.clone();
                next.qgc_executable = self.qgc_executable.clone();
                *self = next;
                return Ok(self.update(Msg::Page(0)));
            }
            Undo => {
                self.project.undo()?;
                0
            }
            Fleet(k) => self.project.change_fleet(self.vehicle, k)?,
            Restore(kind) => {
                self.restore_parameters(kind)?;
                self.vehicle
            }
            _ => return Ok(Task::none()),
        };
        self.launch_error = None;
        self.closing = false;
        self.preview.replace(None);
        self.model.replace(None);
        self.sitl.invalidate();
        Ok(self.update(Msg::Vehicle(i + 1)))
    }
    pub fn file_action(&mut self, a: Action) -> Task<Msg> {
        use project::Fleet as Change;
        use Action::*;
        let confirmed = matches!(a, Confirm);
        let a = if confirmed {
            let Some(Dialog::Confirm(next, _)) = self.dialog.take() else {
                return Task::none();
            };
            next
        } else {
            a
        };
        let result = match a {
            Environment(install) if confirmed || !install => {
                if self.project_locked() {
                    Err(tr("请先结束运行任务", "Finish the current task first").into())
                } else if let Err(e) = self.project.draft() {
                    Err(e)
                } else {
                    self.dialog = Some(Dialog::Environment {
                        busy: true,
                        install,
                        output: Ok(String::new()),
                    });
                    return environment(install);
                }
            }
            Checked(result) => {
                if let Some(Dialog::Environment { busy, output, .. }) = &mut self.dialog {
                    *busy = false;
                    *output = result;
                }
                return Task::none();
            }
            Cancel => {
                self.dialog = None;
                return Task::none();
            }
            Browse => match cad::choose(cad::FileKind::Json) {
                Ok(Some(path)) => return self.file_action(Open(path)),
                Ok(None) => return Task::none(),
                Err(e) => Err(e),
            },
            Preview => match self.project.json() {
                Ok(json) => {
                    let stem = self
                        .project
                        .path
                        .file_stem()
                        .unwrap_or_default()
                        .to_string_lossy();
                    let path = self
                        .project
                        .path
                        .with_file_name(format!("{stem}-draft.json"))
                        .display()
                        .to_string();
                    self.dialog = Some(Dialog::Preview {
                        json,
                        path,
                        notice: None,
                    });
                    return Task::none();
                }
                Err(e) => Err(e),
            },
            Target(_) | Folder | Copy | Export => {
                let Some(Dialog::Preview { json, path, notice }) = &mut self.dialog else {
                    return Task::none();
                };
                match a {
                    Target(v) => {
                        *path = v;
                        *notice = None;
                    }
                    Folder => match cad::choose(cad::FileKind::Directory) {
                        Ok(Some(dir)) => {
                            let p = PathBuf::from(&*path);
                            *path = dir
                                .join(p.file_name().unwrap_or_else(|| "draft.json".as_ref()))
                                .display()
                                .to_string();
                            *notice = None;
                        }
                        Err(e) => *notice = Some(Err(e)),
                        _ => {}
                    },
                    Export => {
                        let mut out = PathBuf::from(path.trim());
                        if out.is_relative() {
                            out = self.project.path.parent().unwrap().join(out);
                        }
                        *notice =
                            Some(self.project.export(&out).map(|_| {
                                tr_format!("已导出到 {}", "Exported to {}", out.display())
                            }));
                    }
                    Copy => {
                        *notice = Some(Ok(tr("已复制 JSON", "JSON copied").into()));
                        return iced::clipboard::write(json.clone());
                    }
                    _ => {}
                }
                return Task::none();
            }
            _ => {
                if !confirmed {
                    let warning=match &a{
                        Open(path) if self.project.dirty()=>Some(tr_format!("打开 {} 将放弃当前全部未保存修改。需要保留时，请先取消并导出 JSON。","Opening {} discards all unsaved edits. Cancel and export JSON first to keep a copy.",path.display())),
                        Environment(true)=>Some(tr("将更新源码目录的 .venv，下载默认场地地形并编译仿真器。会访问网络和写入构建目录，完成前请保持 Studio 打开。","Update .venv, fetch default terrain and build the simulator in this source tree? This uses the network. Keep Studio open until it finishes.").into()),
                        Restore(crate::files::Restore::Dynamics)=>Some(tr("将当前飞行器动力学恢复为 F450，清除模型路径、物理覆盖和初始化属性。外观保持不变。","Restore F450 dynamics and clear model paths, physics overrides and initial properties? Appearance stays unchanged.").into()),
                        Restore(crate::files::Restore::Controls)=>Some(tr("恢复当前飞行器所选飞控分组的默认值。搜索过滤不会限制恢复范围。","Reset the selected controller group for this aircraft? Search filters do not limit the reset.").into()),
                        Restore(_)=>Some(tr("将替换当前飞行器的传感器设置，保存前可以撤销。","Replace sensor settings on the selected aircraft? You can undo before saving.").into()),
                        Undo=>Some(tr("撤销所有飞行器和项目的待保存修改？这不会重新读取磁盘。","Discard unsaved changes to all aircraft and project settings? This does not reload the file.").into()),
                        Fleet(Change::Remove)=>Some(tr_format!("从草稿中删除所选飞行器「{}」？保存后生效。","Remove aircraft “{}” from the draft? This takes effect on save.",self.project.value(&format!("/vehicles/{}/name",self.vehicle)))),
                        _=>None
                    };
                    if let Some(w) = warning {
                        self.dialog = Some(Dialog::Confirm(a, w));
                        return Task::none();
                    }
                }
                self.apply_project(a)
            }
        };
        result.unwrap_or_else(|e| {
            self.dialog = Some(Dialog::Error(e));
            Task::none()
        })
    }
    pub fn dialog_view<'a>(&self, d: &'a Dialog) -> Element<'a, Msg> {
        let close = |label: &'static str| button(label).on_press(Msg::Files(Action::Cancel));
        let body = match d {
            Dialog::Environment {
                busy,
                install,
                output,
            } => {
                let mut content = column![icons::heading(
                    tr("本机仿真环境", "Local environment"),
                    Icon::Chip,
                    TEAL
                )];
                if *busy {
                    content=content.push(text(if *install{tr("正在配置依赖、地形与构建，请保持窗口打开…","Setting up dependencies, terrain and build. Keep this window open…")}else{tr("正在检查环境…","Checking environment…")}).color(GOLD));
                } else {
                    let (message, tint) = match output {
                        Ok(s) => (s, TEAL),
                        Err(e) => (e, RED),
                    };
                    content =
                        content.push(scrollable(text(message).size(14).color(tint)).height(Fill));
                    let mut buttons = row![
                        close(tr("返回", "Back")),
                        horizontal_space(),
                        button(tr("重新检查", "Check again"))
                            .on_press(Msg::Files(Action::Environment(false)))
                    ]
                    .spacing(10);
                    if root().join("Cargo.toml").is_file()
                        && root().join("tools/setup_env.py").is_file()
                    {
                        buttons = buttons.push(
                            button(tr("配置源码环境…", "Set up source tree…"))
                                .on_press(Msg::Files(Action::Environment(true))),
                        );
                    }
                    content = content.push(buttons);
                }
                content
            }
            Dialog::Confirm(_, reason) => column![
                icons::heading(tr("确认更改", "Confirm changes"), Icon::Alert, GOLD),
                text(reason),
                row![
                    close(tr("取消", "Cancel")),
                    horizontal_space(),
                    button(tr("确认", "Confirm"))
                        .style(button::danger)
                        .on_press(Msg::Files(Action::Confirm))
                ]
            ],
            Dialog::Error(e) => column![
                icons::heading(tr("操作未完成", "Action failed"), Icon::Alert, RED),
                text(e),
                close(tr("返回", "Back"))
            ],
            Dialog::Preview { json, path, notice } => {
                let mut body=column![
                    row![icons::heading(tr("项目 JSON 草稿","Project JSON draft"),Icon::Layers,TEAL),horizontal_space(),
                        button(tr("复制 JSON","Copy JSON")).on_press(Msg::Files(Action::Copy)),close(tr("返回","Back"))].align_y(iced::Center).spacing(12),
                    scrollable(container(text(json).size(14).font(Font::MONOSPACE)).width(Fill).padding(12)
                        .style(|_|container::Style::default().background(iced::color!(0x10141b)))).height(Fill),
                    text(tr("另存副本，不覆盖已有文件。相对路径以项目所在目录为准。","Export a new file. Relative paths use the project folder. Existing files are never replaced.")).size(14).color(MUTED),
                    row![text_input("draft.json",path).on_input(|p|Msg::Files(Action::Target(p))).padding(8),
                        button(tr("目录…","Folder…")).on_press(Msg::Files(Action::Folder)),
                        button(tr("导出副本","Export copy")).style(button::primary).on_press(Msg::Files(Action::Export))
                    ].spacing(8).align_y(iced::Center)
                ];
                if let Some(n) = notice {
                    body = body.push(match n {
                        Ok(s) => text(s).color(TEAL),
                        Err(e) => text(e).color(RED),
                    });
                }
                body
            }
        };
        container(
            container(body.spacing(16))
                .padding(24)
                .width(Fill)
                .max_width(
                    if matches!(d, Dialog::Preview { .. } | Dialog::Environment { .. }) {
                        1020
                    } else {
                        540
                    },
                )
                .style(|_| {
                    container::Style::default()
                        .background(iced::color!(0x162232))
                        .border(iced::Border::default().rounded(10))
                }),
        )
        .padding(24)
        .center(Fill)
        .into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    fn sample(example: &str) -> (tempfile::TempDir, Studio) {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("测试.json");
        fs::copy(root().join("config").join(example), &file).unwrap();
        (dir, Studio::new(Project::open(file).unwrap(), 0))
    }
    #[test]
    fn presets_require_confirmation_and_only_change_selected_aircraft() {
        let (_d, mut s) = sample("box60.json");
        let _ = s.file_action(Action::Fleet(Fleet::Duplicate));
        let before = s.project.draft().unwrap().0;
        let _ = s.file_action(Action::Restore(Restore::Conservative));
        assert_eq!(s.project.draft().unwrap().0, before);
        let _ = s.file_action(Action::Confirm);
        let next = s.project.draft().unwrap().0;
        assert_eq!(next["vehicles"][0], before["vehicles"][0]);
        assert_eq!(
            next["vehicles"][1]["sensors"]["imu_gyro"]["noise_sigma"],
            0.0007
        );
        for kind in [Restore::Sensors, Restore::Controls, Restore::Dynamics] {
            s.restore_parameters(kind).unwrap();
            assert_eq!(
                s.project.draft().unwrap().0["vehicles"][0],
                before["vehicles"][0]
            );
        }
    }
    #[test]
    fn nine_examples_export_without_losing_fields() {
        for name in [
            "box60",
            "kestrel_sim",
            "powered",
            "rail",
            "orchard",
            "orchard100",
            "px4_box60",
            "x500_px4_gps",
            "ironman650_payload",
        ] {
            let (d, s) = sample(&format!("{name}.json"));
            let copy = d.path().join("draft.json");
            s.project.export(&copy).unwrap();
            assert!(s.project.export(&copy).is_err());
            assert!(s.project.export(&s.project.path).is_err());
            let value = |p: &std::path::Path| {
                serde_json::from_str::<serde_json::Value>(
                    fs::read_to_string(p)
                        .unwrap()
                        .trim_start_matches('\u{feff}'),
                )
                .unwrap()
            };
            assert_eq!(value(&copy), value(&s.project.path));
            Project::open(copy).unwrap();
        }
    }
    #[test]
    fn fleet_edits_remap_and_undo() {
        let (_d, mut s) = sample("x500_px4_gps.json");
        let path = s.project.path.clone();
        let raw = fs::read(&path).unwrap();
        s.project
            .edits
            .insert("/vehicles/0/name".into(), "Test".into());
        let _ = s.file_action(Action::Fleet(Fleet::Duplicate));
        assert_eq!(s.vehicle, 1);
        let (v, c) = s.project.draft().unwrap();
        assert_eq!(v["vehicles"][1]["name"], "Test_copy");
        assert_ne!(c.vehicles[0].sysid, c.vehicles[1].sysid);
        assert_ne!(c.vehicles[0].udp_bind, c.vehicles[1].udp_bind);
        assert_ne!(
            v["vehicles"][0]["hil_tcp"]["bind"],
            v["vehicles"][1]["hil_tcp"]["bind"]
        );
        assert_eq!(v["vehicles"][1]["hil_tcp"]["sync_actuators"], true);
        let _ = s.file_action(Action::Fleet(Fleet::Add));
        assert_eq!(s.vehicle, 2);
        assert!(s.project.dirty());
        assert!(s.project.edits.is_empty());
        let _ = s.update(Msg::Vehicle(1));
        let _ = s.file_action(Action::Fleet(Fleet::Remove));
        assert!(matches!(s.dialog, Some(Dialog::Confirm(..))));
        let _ = s.file_action(Action::Confirm);
        assert_eq!(s.project.value("/vehicles/0/name"), "Test_copy");
        assert_eq!(fs::read(&path).unwrap(), raw);
        let _ = s.file_action(Action::Undo);
        let _ = s.file_action(Action::Confirm);
        assert_eq!(s.vehicle, 0);
        assert!(!s.project.dirty());
        assert_eq!(s.project.data["vehicles"].as_array().unwrap().len(), 1);
    }
    #[test]
    fn fleet_limits_and_single_vehicle_guards() {
        for name in ["rail.json", "powered.json"] {
            let (_d, mut s) = sample(name);
            assert!(s.project.change_fleet(0, Fleet::Duplicate).is_err());
            assert!(!s.project.dirty());
        }
        let (_d, mut s) = sample("ironman650_payload.json");
        assert!(s.project.change_fleet(0, Fleet::Remove).is_err());
        for _ in 1..16 {
            s.project.change_fleet(0, Fleet::Duplicate).unwrap();
        }
        assert!(s.project.change_fleet(0, Fleet::Add).is_err());
        s.project.save().unwrap();
        let saved = Project::open(s.project.path.clone()).unwrap();
        let (raw, cfg) = saved.draft().unwrap();
        assert_eq!(cfg.vehicles.len(), 16);
        assert!(raw["vehicles"][15]["fdm"]["physics"].is_object());
    }
    #[test]
    fn conflict_export_and_cancelled_reload_keep_draft() {
        let (d, mut s) = sample("box60.json");
        let path = s.project.path.clone();
        s.project.change_fleet(0, Fleet::Add).unwrap();
        fs::copy(root().join("config/rail.json"), &path).unwrap();
        assert!(s.project.save().is_err());
        let _ = s.file_action(Action::Open(path.clone()));
        let _ = s.file_action(Action::Cancel);
        s.project.export(&d.path().join("copy.json")).unwrap();
        assert!(s.project.dirty());
        let _ = s.file_action(Action::Open(path));
        let _ = s.file_action(Action::Confirm);
        assert!(s.project.data.get("rail").is_some());
        assert!(!s.project.dirty());
        assert!(s.project.last_save_error().is_none());
    }
}

fn environment(install: bool) -> Task<Msg> {
    let (tx, rx) = iced::futures::channel::oneshot::channel();
    let mut cmd = Command::new(crate::python());
    cmd.current_dir(root()).env("PYTHONUTF8", "1").arg("-B");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    let script = root().join("tools/setup_env.py");
    if script.is_file() && root().join("Cargo.toml").is_file() {
        cmd.arg(script)
            .arg("--studio")
            .arg(if install { "--all" } else { "--check" });
    } else if !install {
        cmd.args(["-c","import sys,jsbsim,pyulog,numpy; print(sys.executable); print('JSBSim / pyulog / NumPy   OK')"]);
    } else {
        return Task::done(Msg::Files(Action::Checked(Err(tr(
            "仅适用于源码目录",
            "Source tree required",
        )
        .into()))));
    }
    let worker = std::thread::Builder::new()
        .name("environment".into())
        .spawn(move || {
            let r = cmd.output().map_err(|e| e.to_string()).and_then(|out| {
                let s = format!(
                    "{}{}",
                    String::from_utf8_lossy(&out.stdout),
                    String::from_utf8_lossy(&out.stderr)
                );
                if out.status.success() {
                    Ok(s)
                } else {
                    Err(s)
                }
            });
            let _ = tx.send(r);
        });
    if let Err(e) = worker {
        return Task::done(Msg::Files(Action::Checked(Err(e.to_string()))));
    }
    Task::perform(
        async move { rx.await.unwrap_or_else(|e| Err(e.to_string())) },
        |r| Msg::Files(Action::Checked(r)),
    )
}
impl Studio {
    fn restore_parameters(&mut self, kind: Restore) -> Result<(), String> {
        use serde_json::{json, to_value, Value};
        let base = format!("/vehicles/{}/", self.vehicle);
        let fixed = self.project.value(&format!("{base}fdm/control")) == "fixed_wing";
        let (section, data) = match kind {
            Restore::Conservative => (
                "sensors",
                json!({
                    "enabled":true,
                    "imu_acc":{"bias":0.005,"scale":0.0005,"noise_sigma":0.007,"drift_sigma_per_s":0.0001},
                    "imu_gyro":{"bias":0.0002,"scale":0.0002,"noise_sigma":0.0007,"drift_sigma_per_s":0.00005},
                    "baro":{"bias":1.0,"scale":0.0001,"noise_sigma":1.0,"drift_sigma_per_s":0.0005},
                    "mag":{"bias":0.001,"scale":0.0005,"noise_sigma":0.0003,"drift_sigma_per_s":0.0001},
                    "gps":{"pos_sigma_m":0.1,"alt_sigma_m":0.2,"vel_sigma_mps":0.02,"drift_sigma_per_s":0.002,
                        "satellites":12,"cog_sigma_deg":0.2,"period_s":0.2}
                }),
            ),
            Restore::Sensors => (
                "sensors",
                to_value(kestrel_config::sensor_model::SensorModelConfig::default()).unwrap(),
            ),
            Restore::Controls => (
                "autopilot",
                to_value(kestrel_config::config::AutopilotConfig::default()).unwrap(),
            ),
            Restore::Dynamics => (
                "fdm",
                to_value(kestrel_config::config::JsbsimConfig::default()).unwrap(),
            ),
        };
        let previous = self.project.edits.clone();
        if section == "fdm" {
            self.project
                .edits
                .retain(|k, _| !k.starts_with(&format!("{base}fdm/")));
        }
        let mut put = |path: String, v: &Value| {
            let s = match v {
                Value::String(s) => s.clone(),
                Value::Null if !path.ends_with("/physics") => String::new(),
                _ => v.to_string(),
            };
            self.project.edits.insert(path, s);
        };
        for (k, v) in data.as_object().unwrap() {
            if section == "autopilot" {
                let group = tuning::group(k);
                let applies = if fixed {
                    (k.starts_with("fw_") || group == tr("导航", "Navigation"))
                        && k != "nav_mc_alt_rad"
                } else {
                    !k.starts_with("fw_")
                };
                if !applies || (self.group != tr("全部", "All") && group != self.group) {
                    continue;
                }
            }
            let path = format!("{base}{section}/{k}");
            if section == "sensors" && v.is_object() {
                for (field, x) in v.as_object().unwrap() {
                    put(format!("{path}/{field}"), x)
                }
            } else {
                put(path, v)
            }
        }
        if let Err(e) = self.project.draft() {
            self.project.edits = previous;
            return Err(e);
        }
        Ok(())
    }
}
