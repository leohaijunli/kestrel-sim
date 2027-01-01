use super::*;
use crate::review::Review;
use kestrel_sitl::Hil;

const X500: &str = include_str!("../../../../config/x500_px4_gps.json");
const WING: &str = include_str!("../../../../config/powered.json");

fn project(src: &str) -> (tempfile::TempDir, Project) {
    let dir = tempfile::tempdir().unwrap();
    let stem = dir
        .path()
        .file_name()
        .unwrap()
        .to_string_lossy()
        .trim_start_matches('.')
        .to_owned();
    let file = dir.path().join(format!("Project-{stem}.json"));
    fs::write(&file, src).unwrap();
    (dir, Project::open(file).unwrap())
}

fn json_file(path: PathBuf) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

#[test]
fn x500_site_is_explicit_and_never_replaces_the_project() {
    for home in [false, true] {
        let (_dir, p) = project(X500);
        let panel = Panel::new(&p);
        assert!(!panel.wing && !panel.use_project_home);
        assert_eq!(panel.plan(), "X500-Box60.plan");
        let run = prepare(&p, false, home).unwrap();
        let expected = if home { X500 } else { WING };
        let site = serde_json::from_str::<Value>(expected).unwrap();
        assert_eq!(
            json_file(run.join("home.json")),
            json!({"home":site["home"]})
        );
        assert!(!run.join("config.json").exists());
        assert!(runs::list(&p).is_empty());
        assert_eq!(fs::read_to_string(p.path).unwrap(), X500);
    }
}

#[test]
fn wing_preset_and_custom_airframe_get_distinct_archives() {
    for custom in [false, true] {
        let (_dir, mut p) = project(if custom { WING } else { X500 });
        if custom {
            p.edits.insert("/powered/mass_kg".into(), "5.05".into());
        }
        let run = prepare(&p, true, true).unwrap();
        let cfg = json_file(run.join("config.json"));
        assert_eq!(cfg["powered"]["mass_kg"], if custom { 5.05 } else { 5.02 });
        assert_eq!(cfg["home"], p.data["home"]);
        assert_eq!(cfg["log_csv"], json!(run.join("flight.csv")));
        assert_eq!(cfg["vehicles"][0]["fdm"]["model"], "KestrelE");
        assert!(runs::list(&p).is_empty());
    }
}

#[test]
fn replay_uses_recorded_airframe_even_when_editor_has_the_other_one() {
    for wing in [false, true] {
        let (_dir, p) = project(if wing { X500 } else { WING });
        let dir = runs::reserve(&p).unwrap();
        let (cfg, name) = if wing {
            (WING, "Kestrel-E")
        } else {
            (X500, "X500")
        };
        fs::write(dir.join("config.json"), cfg).unwrap();
        let rows = if wing {
            "0,V,1,0,0,0,0,0,LOCKED\n1,V,1,0,0,0,0,0,RAIL\n2,V,2,2,0,0,19,0,CLIMB\n\
             5,V,60,55,0,0,18,0,APPROACH\n8,V,0,94,0,0,10,1,ROLLOUT\n"
        } else {
            "0,V,0,0,0,0,0,1,HIL\n1,V,2,0,0,0,0,0,HIL\n8,V,0,0,0,0,0,1,HIL\n"
        };
        let csv = "time_s,vehicle,alt_rel_m,pos_e_m,pos_n_m,vn_mps,ve_mps,on_ground,mode\n";
        fs::write(
            dir.join("flight.csv"),
            format!("{csv}{}", rows.replace(",V,", &format!(",{name},"))),
        )
        .unwrap();
        assert_eq!(runs::list(&p).len(), 1);
        let review = Review::load(&dir).unwrap();
        assert_eq!(review.powered, wing);
        assert_eq!(review.name, name);
        assert_eq!(review.airborne, Some((if wing { 2. } else { 1. }, 8.)));
        assert_eq!(review.landing, wing.then_some(5.));
    }
}

fn running(path: &Path, p: &Project) -> Panel {
    let mut panel = Panel::new(p);
    panel.dir = Some(path.to_owned());
    panel.active = true;
    fs::write(path.join("session.json"), r#"{"stage":"running"}"#).unwrap();
    let mut snap = Snapshot::default();
    snap.serial = 8;
    snap.hil = Some(Hil::default());
    snap.hil_ms = Some(0);
    snap.qgc_restart_allowed = true;
    fs::write(
        path.join("diagnostics.json"),
        serde_json::to_vec(&snap).unwrap(),
    )
    .unwrap();
    panel.refresh();
    panel
}

#[test]
fn step_waits_for_a_frame_and_resume_clears_pending_step() {
    let (dir, p) = project(WING);
    let dir = dir.path();
    let mut panel = running(dir, &p);
    assert!(panel.control(Action::Step).is_err());
    panel.control(Action::Pause).unwrap();
    assert!(dir.join("pause").exists());
    assert!(panel.control(Action::Step).is_err());
    for tick in 40..42 {
        let mut sample = panel.snapshot.clone().unwrap();
        sample.serial += 1;
        sample.paused_tick = Some(tick);
        fs::write(
            dir.join("diagnostics.json"),
            serde_json::to_vec(&sample).unwrap(),
        )
        .unwrap();
        panel.refresh();
        panel.control(Action::Step).unwrap();
        if tick == 40 {
            fs::remove_file(dir.join("step")).unwrap();
            panel.refresh();
            assert!(panel.control(Action::Step).is_err());
        }
    }
    panel.control(Action::Resume).unwrap();
    assert!(!dir.join("pause").exists() && !dir.join("step").exists());
    assert!(panel.stepping.is_none());
}

#[test]
fn stopped_or_stale_snapshot_cannot_reenable_control() {
    let (dir, p) = project(X500);
    let mut panel = running(dir.path(), &p);
    assert!(panel.can_control() && panel.can_restart_qgc());
    panel.last_update -= Duration::from_secs(3);
    panel.refresh(); // Reading the same serial again must not renew its age.
    assert!(panel.stale() && !panel.can_control());
    assert_eq!(panel.log_name(), "sim.log");
    assert!(panel.control(Action::RestartQgc).is_err());
    assert!(panel.control(Action::Pause).is_err());
    panel.last_update = Instant::now();
    panel.snapshot.as_mut().unwrap().qgc_restart_allowed = false;
    assert!(panel.control(Action::RestartQgc).is_err());
    panel.stopping = true;
    assert!(!panel.can_control());
    panel.invalidate();
    assert!(panel.dir.is_some());
    panel.active = false;
    panel.invalidate();
    assert!(panel.dir.is_none() && panel.snapshot.is_none() && !panel.stopping);
}

#[test]
fn external_qgc_and_monitor_never_offer_restart() {
    let (dir, p) = project(WING);
    let mut panel = running(dir.path(), &p);
    assert_eq!(panel.plan(), "Kestrel-E.plan");
    panel.mode = Mode::ExternalQgc;
    assert!(panel.can_control() && panel.control(Action::RestartQgc).is_err());
    panel.mode = Mode::Monitor;
    assert_eq!(panel.log_name(), "events.log");
    assert!(!panel.can_control());
    for action in [
        Action::Pause,
        Action::Step,
        Action::Resume,
        Action::RestartQgc,
    ] {
        assert!(panel.control(action).is_err());
    }
    assert!(!dir.path().join("restart-qgc").exists());
    panel.mode = Mode::Managed;
    panel.control(Action::RestartQgc).unwrap();
    assert!(dir.path().join("restart-qgc").exists());
}
