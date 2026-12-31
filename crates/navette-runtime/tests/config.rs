//! Port of tests/test_config.py: robot config loading (config::load) and the reference robot's file
//! (robots/reachy_poussah.toml). The command line (cli.py's argparse) is `runtime::Options` /
//! `runtime::load_config` here: test_cli_teleop_and_session checks what the parser checked (the session name,
//! the behaviour choice) with the functions that check it in Rust.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use navette_runtime::config::{self, BEHAVIOURS};
use navette_runtime::runtime::{self, Options};
use regex::{NoExpand, Regex};

fn robot_toml() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/reachy_poussah.toml")
}

fn approx(a: f64, b: f64) -> bool {
    // pytest.approx: relative 1e-6
    (a - b).abs() <= 1e-6 * b.abs().max(1e-12)
}

/// A fresh folder of this test process.
fn tmp_dir() -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let d = std::env::temp_dir().join(format!(
        "navette-config-{}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::SeqCst)
    ));
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[test]
fn test_goal_margin_m_is_optional_and_reaches_the_planner() {
    // absent (the reference robot): 0, the whole map, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(cfg.perception.goal_margin_m, 0.0);
    assert!(cfg.as_dict()["perception"].get("goal_margin_m").is_none());
    assert_eq!(
        navette_runtime::nav_loop::navigator_params(&cfg)
            .frontier
            .goal_margin_m,
        0.0
    );
    // given: in the planner's parameters and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen("[perception]\n", "[perception]\ngoal_margin_m = 3.0\n", 1);
    let on = config::parse(&text, robot_toml()).unwrap();
    assert_eq!(
        navette_runtime::nav_loop::navigator_params(&on)
            .frontier
            .goal_margin_m,
        3.0
    );
    assert_eq!(on.as_dict()["perception"]["goal_margin_m"], 3.0);
    // checked as the others: finite and >= 0
    let bad = text.replace("goal_margin_m = 3.0", "goal_margin_m = -1.0");
    assert!(config::parse(&bad, robot_toml())
        .unwrap_err()
        .0
        .contains("goal_margin_m"));
}

#[test]
fn test_perception_pitch_check_is_optional_and_checked() {
    // absent (the reference robot): on at 6 deg, as before, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert!(cfg.perception.pitch_check);
    assert_eq!(cfg.perception.pitch_check_deg, 6.0);
    let p = &cfg.as_dict()["perception"];
    assert!(p.get("pitch_check").is_none() && p.get("pitch_check_deg").is_none());
    // given: read and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen(
        "[perception]\n",
        "[perception]\npitch_check = false\npitch_check_deg = 14.0\n",
        1,
    );
    let on = config::parse(&text, robot_toml()).unwrap();
    assert!(!on.perception.pitch_check);
    assert_eq!(on.perception.pitch_check_deg, 14.0);
    assert_eq!(on.as_dict()["perception"]["pitch_check"], false);
    assert_eq!(on.as_dict()["perception"]["pitch_check_deg"], 14.0);
    // checked: > 0
    let bad = text.replace("pitch_check_deg = 14.0", "pitch_check_deg = 0.0");
    assert!(config::parse(&bad, robot_toml())
        .unwrap_err()
        .0
        .contains("pitch_check_deg"));
}

#[test]
fn test_explore_target_timeout_s_is_optional_and_reaches_the_planner() {
    // absent (the reference robot): 30 s, as before, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(cfg.explore.target_timeout_s, 30.0);
    assert!(cfg.as_dict()["explore"].get("target_timeout_s").is_none());
    let timeout = |c: &config::Config| {
        navette_runtime::nav_loop::navigator_params(c)
            .frontier
            .target_timeout_s
    };
    assert_eq!(timeout(&cfg), 30.0);
    // given: in the planner's parameters and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen("[explore]\n", "[explore]\ntarget_timeout_s = 75.0\n", 1);
    let on = config::parse(&text, robot_toml()).unwrap();
    assert_eq!(timeout(&on), 75.0);
    assert_eq!(on.as_dict()["explore"]["target_timeout_s"], 75.0);
    // checked: > 0 (the core refuses 0)
    for bad in ["0.0", "-1.0"] {
        let t = text.replace("target_timeout_s = 75.0", &format!("target_timeout_s = {bad}"));
        assert!(config::parse(&t, robot_toml())
            .unwrap_err()
            .0
            .contains("target_timeout_s"));
    }
}

#[test]
fn test_explore_reachable_only_is_optional_and_reaches_the_planner() {
    // absent (the reference robot): off, as before, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert!(!cfg.explore.reachable_only);
    assert!(cfg.as_dict()["explore"].get("reachable_only").is_none());
    let on = |c: &config::Config| {
        navette_runtime::nav_loop::navigator_params(c)
            .frontier
            .reachable_only
    };
    assert!(!on(&cfg));
    // given: in the planner's parameters and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen("[explore]\n", "[explore]\nreachable_only = true\n", 1);
    let cfg = config::parse(&text, robot_toml()).unwrap();
    assert!(on(&cfg));
    assert_eq!(cfg.as_dict()["explore"]["reachable_only"], true);
    // checked: a bool
    let t = text.replace("reachable_only = true", "reachable_only = 1");
    assert!(config::parse(&t, robot_toml())
        .unwrap_err()
        .0
        .contains("reachable_only"));
}

#[test]
fn test_explore_blocked_ban_n_is_optional_and_checked() {
    // absent (the reference robot): 0 (off), as before, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(cfg.explore.blocked_ban_n, 0);
    assert!(cfg.as_dict()["explore"].get("blocked_ban_n").is_none());
    // given: in the config and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen("[explore]\n", "[explore]\nblocked_ban_n = 2\n", 1);
    let cfg = config::parse(&text, robot_toml()).unwrap();
    assert_eq!(cfg.explore.blocked_ban_n, 2);
    assert_eq!(cfg.as_dict()["explore"]["blocked_ban_n"], 2);
    // checked: an int >= 0
    for bad in ["-1", "2.0"] {
        let t = text.replace("blocked_ban_n = 2", &format!("blocked_ban_n = {bad}"));
        assert!(config::parse(&t, robot_toml())
            .unwrap_err()
            .0
            .contains("blocked_ban_n"));
    }
}

#[test]
fn test_explore_slow_m_is_optional_and_reaches_the_controller() {
    // absent (the reference robot): 0 (off), as before, and left out of meta.json's dict as Python's
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(cfg.explore.slow_m, 0.0);
    assert!(cfg.as_dict()["explore"].get("slow_m").is_none());
    let slow = |c: &config::Config| navette_runtime::nav_loop::navigator_params(c).explore.slow_m;
    assert_eq!(slow(&cfg), 0.0);
    // given: in the controller's parameters and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen("[explore]\n", "[explore]\nslow_m = 0.5\n", 1);
    let cfg = config::parse(&text, robot_toml()).unwrap();
    assert_eq!(slow(&cfg), 0.5);
    assert_eq!(cfg.as_dict()["explore"]["slow_m"], 0.5);
    // checked: >= 0
    let t = text.replace("slow_m = 0.5", "slow_m = -0.5");
    assert!(config::parse(&t, robot_toml()).unwrap_err().0.contains("slow_m"));
}

#[test]
fn test_slam_still_only_and_spin_deg_are_optional_and_checked() {
    // absent (the reference robot): every frame and 180 deg, as before, and left out of meta.json's dict
    let cfg = config::load(robot_toml()).unwrap();
    assert!(!cfg.slam.still_only);
    assert_eq!(cfg.slam.spin_deg, 180.0);
    let d = cfg.as_dict();
    assert!(d["slam"].get("still_only").is_none() && d["slam"].get("spin_deg").is_none());
    assert_eq!(
        navette_runtime::slam::shadow::front_end_params(&cfg.slam).spin_deg,
        180.0
    );
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    // spin_deg given: in the config, the front end's parameters and the dict; an integer is a number too
    let spun = text.replacen("[slam]\n", "[slam]\nspin_deg = 100\n", 1);
    let on = config::parse(&spun, robot_toml()).unwrap();
    assert_eq!(on.slam.spin_deg, 100.0);
    assert_eq!(
        navette_runtime::slam::shadow::front_end_params(&on.slam).spin_deg,
        100.0
    );
    assert_eq!(on.as_dict()["slam"]["spin_deg"], 100.0);
    // above 0 and at most 360
    for bad in ["spin_deg = 0", "spin_deg = 400.0", "spin_deg = -10.0"] {
        let t = spun.replace("spin_deg = 100", bad);
        assert!(
            config::parse(&t, robot_toml())
                .unwrap_err()
                .0
                .contains("spin_deg"),
            "{bad}"
        );
    }
    // still_only needs [survey] (its still test): refused without it, accepted with it
    let still = text.replacen("[slam]\n", "[slam]\nstill_only = true\n", 1);
    assert!(config::parse(&still, robot_toml())
        .unwrap_err()
        .0
        .contains("still_only"));
    let survey = "\n[survey]\nenabled = true\nstill_s = 1.0\nstill_v = 0.02\nstill_w = 0.05\nevery_m = 1.0\n\
                  every_deg = 0.0\nyaw_deg = 60.0\nsettle_s = 0.5\n";
    let on = config::parse(&format!("{still}{survey}"), robot_toml()).unwrap();
    assert!(on.slam.still_only);
    assert_eq!(on.as_dict()["slam"]["still_only"], true);
    // a type is checked as the others'
    let t = still.replace("still_only = true", "still_only = 1");
    assert!(config::parse(&format!("{t}{survey}"), robot_toml()).is_err());
}

#[test]
fn test_slam_reloc_look_is_optional_and_sweep_needs_a_surveying_head() {
    // absent: "turn", as before, and left out of the dict
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(cfg.slam.reloc_look, "turn");
    assert!(cfg.as_dict()["slam"].get("reloc_look").is_none());
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let with = |v: &str| text.replacen("[slam]\n", &format!("[slam]\nreloc_look = {v}\n"), 1);
    // "turn" given: the same config, the same dict
    let turn = config::parse(&with("\"turn\""), robot_toml()).unwrap();
    assert_eq!(turn.as_dict(), cfg.as_dict());
    // an unknown value, a wrong type
    for bad in ["\"spin\"", "1"] {
        assert!(config::parse(&with(bad), robot_toml()).is_err(), "{bad}");
    }
    // "sweep" needs [survey] on with a head that turns: refused without, or with yaw_deg 0
    let sweep = with("\"sweep\"");
    assert!(config::parse(&sweep, robot_toml())
        .unwrap_err()
        .0
        .contains("reloc_look"));
    let survey = |yaw: f64| {
        format!(
            "\n[survey]\nenabled = true\nstill_s = 1.0\nstill_v = 0.02\nstill_w = 0.05\nevery_m = 1.0\n\
             every_deg = 0.0\nyaw_deg = {yaw:?}\nsettle_s = 0.5\n"
        )
    };
    let flat = config::parse(&format!("{sweep}{}", survey(0.0)), robot_toml());
    assert!(flat.unwrap_err().0.contains("yaw_deg"));
    let on = config::parse(&format!("{sweep}{}", survey(60.0)), robot_toml()).unwrap();
    assert_eq!(on.slam.reloc_look, "sweep");
    assert_eq!(on.as_dict()["slam"]["reloc_look"], "sweep");
}

#[test]
fn test_slam_takes_survey_frames_only_with_still_only_or_a_sweep_look() {
    use navette_runtime::nav_loop::{slam_takes_survey_frame, SweepLook};
    // neither: never, as before
    assert!(
        !slam_takes_survey_frame(false, SweepLook::Off)
            && !slam_takes_survey_frame(false, SweepLook::Pending)
            && !slam_takes_survey_frame(false, SweepLook::Resume)
    );
    // still_only: its frames to map from; a sweep look: its views
    assert!(slam_takes_survey_frame(true, SweepLook::Off) && slam_takes_survey_frame(false, SweepLook::Open));
}

#[test]
fn test_slam_feeds_only_still_frames_with_still_only() {
    use navette_runtime::nav_loop::slam_feeds;
    // default: every frame of a drive, still or not (as before)
    assert!(slam_feeds(true, false, false) && slam_feeds(true, false, true));
    // still_only: the moving frames are skipped, the still ones kept
    assert!(!slam_feeds(true, true, false) && slam_feeds(true, true, true));
    // not driving (stopped, or a relocalisation turn): never, as before
    for (so, st) in [(false, false), (false, true), (true, false), (true, true)] {
        assert!(!slam_feeds(false, so, st));
    }
}

#[test]
fn test_reachy_poussah_values() {
    let cfg = config::load(robot_toml()).unwrap();
    assert!(cfg.robot.name == "reachy_poussah" && cfg.robot.adapter == "navette.robots.reachy_poussah");
    assert_eq!((cfg.footprint.radius, cfg.footprint.margin), (0.13, 0.05));
    assert_eq!(
        (cfg.safety.decel, cfg.safety.base_lag_s, cfg.perception.stale_s),
        (0.64, 0.63, 0.9)
    );
    let p = cfg.safety_params();
    assert_eq!((p.radius, p.margin, p.v_max, p.decel), (0.13, 0.05, 0.4, 0.64));
    assert!(approx(p.latency, 0.9 + 0.63));
    assert_eq!(
        (p.unseen_m, p.reverse_max, p.step, p.n_speeds),
        (0.35, 0.0, 0.02, 20)
    );
    assert!(!p.no_floor_at_obstacle && !p.leave_close); // off until tried on the robot
    let mut on = cfg.clone();
    (on.safety.no_floor_at_obstacle, on.safety.leave_close) = (true, true);
    assert!(on.safety_params().no_floor_at_obstacle && on.safety_params().leave_close);
    assert_eq!(
        (cfg.controller.v_max, cfg.controller.w_max, cfg.controller.cmd_hz),
        (0.15, 0.5, 20.0)
    );
    assert!(cfg.controller.start_timeout_s == 10.0 && cfg.perception.imu_max_age_s == 0.1);
    assert_eq!(
        (cfg.page.port, cfg.page.timeout_s, cfg.page.preview_s),
        (8090, 2.0, 2.0)
    );
    assert_eq!(
        (cfg.behaviour.default.as_str(), cfg.behaviour.forward_v),
        ("explore", 0.15)
    );
    // restart hysteresis: stop-and-go bursts overshoot on the balancing base
    assert_eq!((cfg.behaviour.resume_n, cfg.behaviour.resume_margin), (4, 0.10));
    assert!(cfg.camera.body_z == 0.217 && cfg.camera.blind_m == 0.5);
    assert_eq!(cfg.explore.v_set, vec![0.1, 0.2, 0.3]);
    // the exploration fixes measured on the robot's runs, on (the core's defaults are off)
    assert!(cfg.explore.near_known);
    let e = &cfg.explore;
    assert_eq!(
        (e.spin_flip_deg, e.spin_lead_s, e.spin_accel, e.spin_w_min),
        (45.0, 0.5, 0.5, 0.3)
    );
    assert_eq!(
        (e.blocked_s, e.blocked_progress, e.progress_m, e.progress_deg),
        (3.0, true, 0.05, 17.0)
    );
    assert_eq!((e.recover_replan, e.recover_hold_s), (false, 0.0)); // C off: unproven
    assert_eq!(e.look360_m, 5.0); // a full look every 5 m driven: complete views for the SLAM submaps
                                  // near persistence: the floor model's single-frame flicker at the image bottom
    assert_eq!((cfg.perception.near_k, cfg.perception.near_n), (2, 3));
    assert!(cfg.perception.pose_at_capture); // pose at the frame's capture (~40 ms camera latency)
    assert_eq!(cfg.teleop.timeout_s, 0.5); // operator dead-man of the phone joystick
    assert_eq!(cfg.glance.n_frames, 2); // (an int: the field's type)
    let a = &cfg.adapter;
    assert_eq!(a["glance_pitch_deg"].as_float(), Some(0.0)); // the head glance is off (Python: == 0)
    assert_eq!(a["base_link"].as_str(), Some("ble"));
    assert_eq!(a["camera_latency_s"].as_float(), Some(0.038));
    assert_eq!(a["model_threads"].as_integer(), Some(2));
    assert_eq!(a["nav_pitch_deg"].as_float(), Some(15.0));
}

/// Python's round(x, 2) of the values here (no ties at 2 decimals for these).
fn round2(x: f64) -> f64 {
    format!("{x:.2}").parse().unwrap()
}

#[test]
fn test_planned_stopping_distance() {
    // v * latency + v^2 / (2 decel): 0.25 m at 0.15 m/s, 0.34 at 0.2, 0.53 at 0.3.
    let p = config::load(robot_toml()).unwrap().safety_params();
    let stop = |v: f64| v * p.latency + v * v / (2.0 * p.decel);
    let got: Vec<f64> = [0.15, 0.2, 0.3].iter().map(|v| round2(stop(*v))).collect();
    assert_eq!(got, vec![0.25, 0.34, 0.53]);
}

#[test]
fn test_adapter_paths_are_relative_to_the_config_file_and_the_adapter_imports() {
    // The adapter is a Python module (navette.robots.reachy_poussah): its import is not checked here.
    let cfg = config::load(robot_toml()).unwrap();
    let folder = Path::new(&cfg.path)
        .parent()
        .unwrap()
        .to_string_lossy()
        .into_owned();
    for key in cfg.adapter["paths"].as_array().unwrap() {
        let v = cfg.adapter[key.as_str().unwrap()].as_str().unwrap();
        assert!(Path::new(v).is_absolute() && v.starts_with(&folder), "{v}");
    }
    let want = Path::new(&folder).join("models").join("floor.onnx");
    assert_eq!(cfg.adapter["model"].as_str().unwrap(), want.to_string_lossy());
}

/// The reference file with `old` (a multi-line regular expression, found `count` times) replaced by `new`.
fn edited(tmp: &Path, old: &str, new: &str, count: usize) -> PathBuf {
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let re = Regex::new(&format!("(?m){old}")).unwrap();
    assert_eq!(re.find_iter(&text).count(), count, "{old}");
    let p = tmp.join("robot.toml");
    std::fs::write(&p, re.replace_all(&text, NoExpand(new)).as_ref()).unwrap();
    p
}

const BAD: &[(&str, &str, &str)] = &[
    (r"^decel = 0.64$", "", r"\[safety\]: missing \['decel'\]"), // no silent default
    (
        r"^decel = 0.64$",
        "decel = 0.64\ndecell = 1.0",
        r"\[safety\]: unknown \['decell'\]",
    ), // a typo
    (
        r"^decel = 0.64$",
        "decel = \"0.64\"",
        r"\[safety\] decel = '0.64': expected float",
    ),
    (r"^decel = 0.64$", "decel = true", r"expected float"),
    (
        r"^resume_n = 4$",
        "resume_n = 2.5",
        r"\[behaviour\] resume_n = 2.5: expected int",
    ),
    (
        r"^resume_margin = 0.10$",
        "",
        r"\[behaviour\]: missing \['resume_margin'\]",
    ),
    (
        r"^resume_margin = 0.10$",
        "resume_margin = \"0.1\"",
        r"\[behaviour\] resume_margin = '0.1': expected float",
    ),
    (
        r#"^default = "explore"$"#,
        "default = \"v3\"",
        r"'explore', 'forward' or 'teleop'",
    ),
    (r"^timeout_s = 0.5$", "", r"\[teleop\]: missing \['timeout_s'\]"),
    (
        r"^timeout_s = 0.5$",
        "timeout_s = 0.0",
        r"\[teleop\] timeout_s = 0.0: must be finite and > 0",
    ),
    (
        r"^timeout_s = 0.5$",
        "timeout_s = nan",
        r"\[teleop\] timeout_s = nan",
    ),
    (r"^\[teleop\]$", "", r"missing tables \['teleop'\]"),
    (
        r"^\[page\]$",
        "[pages]",
        r"missing tables \['page'\]; unknown tables \['pages'\]",
    ),
    (
        r"^v_set = \[0.1, 0.2, 0.3\]$",
        "v_set = []",
        r"\[explore\] v_set = \[\]: expected a non-empty list",
    ),
    (
        r"^v_set = \[0.1, 0.2, 0.3\]$",
        "v_set = [0.1, 0.0]",
        r"\[explore\] v_set",
    ),
    (
        r"^v_set = \[0.1, 0.2, 0.3\]$",
        "v_set = 0.1",
        r"\[explore\] v_set = 0.1: expected a non-empty list",
    ),
    (
        r"^v_set = \[0.1, 0.2, 0.3\]$",
        "v_set = [\"0.1\"]",
        r"\[explore\] v_set",
    ),
    (r"^blind_m = 0.5$", "blind_m = -0.5", r"\[camera\] blind_m"),
    (
        r"^near_known = true$",
        "",
        r"\[explore\]: missing \['near_known'\]",
    ),
    (
        r"^near_known = true$",
        "near_known = 1",
        r"\[explore\] near_known = 1: expected bool",
    ),
    (
        r"^near_known = true$",
        "near_known = \"true\"",
        r"\[explore\] near_known = 'true': expected bool",
    ),
    (
        r"^spin_w_min = 0.3$",
        "spin_w_min = 0.0",
        r"\[explore\] spin_w_min = 0.0: must be finite and > 0",
    ),
    (
        r"^spin_lead_s = 0.5$",
        "spin_lead_s = -0.5",
        r"\[explore\] spin_lead_s = -0.5: must be finite and >= 0",
    ),
    (
        r"^spin_flip_deg = 45.0$",
        "spin_flip_deg = nan",
        r"\[explore\] spin_flip_deg = nan",
    ),
    (
        r"^no_floor_at_obstacle = false$",
        "no_floor_at_obstacle = 0",
        r"\[safety\] no_floor_at_obstacle = 0: expected bool",
    ),
    (
        r"^leave_close = false$",
        "leave_close = 0",
        r"\[safety\] leave_close = 0: expected bool",
    ),
    (
        r"^blocked_progress = true$",
        "blocked_progress = 0",
        r"\[explore\] blocked_progress = 0: expected bool",
    ),
    (
        r"^progress_m = 0.05$",
        "progress_m = -0.05",
        r"\[explore\] progress_m = -0.05: must be finite and >= 0",
    ),
    (
        r"^blocked_s = 3.0$",
        "blocked_s = inf",
        r"\[explore\] blocked_s = inf",
    ),
    (
        r"^recover_replan = false$",
        "",
        r"\[explore\]: missing \[.recover_replan.\]",
    ),
    (
        r"^recover_hold_s = 0.0$",
        "recover_hold_s = -2.0",
        r"\[explore\] recover_hold_s = -2.0: must be finite and >= 0",
    ),
    (r"^look360_m = 5.0$", "", r"\[explore\]: missing \['look360_m'\]"),
    (
        r"^look360_m = 5.0$",
        "look360_m = -1.0",
        r"\[explore\] look360_m = -1.0: must be finite and >= 0",
    ),
    (
        r"^look360_m = 5.0$",
        "look360_m = true",
        r"\[explore\] look360_m = True: expected float",
    ),
    // ranges: the key is named
    (
        r"^decel = 0.64$",
        "decel = 0.0",
        r"\[safety\] decel = 0.0: must be finite and > 0",
    ),
    (
        r"^step = 0.02$",
        "step = 0",
        r"\[safety\] step = 0: must be finite and > 0",
    ),
    (r"^step = 0.02$", "step = -0.02", r"\[safety\] step"),
    (
        r"^n_speeds = 20$",
        "n_speeds = 0",
        r"\[safety\] n_speeds = 0: must be finite and > 0",
    ),
    (r"^v_max = 0.4$", "v_max = nan", r"\[safety\] v_max = nan"),
    (
        r"^base_lag_s = 0.63$",
        "base_lag_s = -0.1",
        r"\[safety\] base_lag_s = -0.1: must be finite and >= 0",
    ),
    (r"^radius = 0.13 ", "radius = -0.13 ", r"\[footprint\] radius"),
    (r"^margin = 0.05$", "margin = inf", r"\[footprint\] margin = inf"),
    (r"^stale_s = 0.9$", "stale_s = 0", r"\[perception\] stale_s"),
    (r"^body_z = 0.217$", "body_z = 0.0", r"\[camera\] body_z"),
    (r"^cmd_hz = 20.0 ", "cmd_hz = 0.0 ", r"\[controller\] cmd_hz"),
    (r"^v_max = 0.15 ", "v_max = -0.15 ", r"\[controller\] v_max"),
    (r"^port = 8090$", "port = 0", r"\[page\] port"),
    (
        r"^port = 8090$",
        "port = 70000",
        r"\[page\] port = 70000: must be at most 65535",
    ),
    (r"^timeout_s = 2.0$", "timeout_s = -1.0", r"\[page\] timeout_s"),
    (r"^n_frames = 2$", "n_frames = 0", r"\[glance\] n_frames"),
    (r"^resume_n = 4$", "resume_n = -1", r"\[behaviour\] resume_n"),
    (
        r"^resume_margin = 0.10$",
        "resume_margin = -0.1",
        r"\[behaviour\] resume_margin = -0.1: must be finite and >= 0",
    ),
    (
        r"^resume_margin = 0.10$",
        "resume_margin = nan",
        r"\[behaviour\] resume_margin = nan",
    ),
    (
        r"^resume_margin = 0.10$",
        "resume_margin = inf",
        r"\[behaviour\] resume_margin = inf",
    ),
    (r"^near_k = 2$", "", r"\[perception\]: missing \['near_k'\]"),
    (
        r"^near_k = 2$",
        "near_k = 0",
        r"\[perception\] near_k = 0: must be finite and > 0",
    ),
    (
        r"^near_k = 2$",
        "near_k = 2.0",
        r"\[perception\] near_k = 2.0: expected int",
    ),
    (
        r"^near_k = 2$",
        "near_k = 4",
        r"\[perception\] near_k = 4: must be at most near_n \(3\)",
    ),
    (
        r"^near_n = 3$",
        "near_n = 0",
        r"\[perception\] near_n = 0: must be finite and > 0",
    ),
    (
        r"^pose_at_capture = true$",
        "pose_at_capture = 1",
        r"\[perception\] pose_at_capture = 1: expected bool",
    ),
    (
        r"^pose_at_capture = true$",
        "",
        r"\[perception\]: missing \['pose_at_capture'\]",
    ),
    (
        r#"^reloc = "geo" .*$"#,
        "reloc = \"xfeat\"",
        r"\[slam\] reloc must be one of votes, geo",
    ),
    (r#"^reloc = "geo" .*$"#, "", r"\[slam\]: missing \['reloc'\]"),
    (
        r#"^reloc = "geo".*\nxfeat_model = .*$"#,
        "reloc = \"geo\"\nxfeat_model = \"\"",
        r"reloc = 'geo' needs xfeat_model",
    ),
    (
        r"^xfeat_width = 640 .*$",
        "",
        r"\[slam\]: missing \['xfeat_width'\]",
    ),
];

#[test]
fn test_bad_config_is_an_error() {
    // pytest's parametrize: one case per row, the case named in the failure
    for (old, new, message) in BAD {
        let tmp = tmp_dir();
        let err = config::load(edited(&tmp, old, new, 1)).expect_err(&format!("{old} -> {new}: loaded"));
        assert!(
            Regex::new(message).unwrap().is_match(&err.0),
            "{old} -> {new}: {:?} !~ {message}",
            err.0
        );
    }
}

#[test]
fn test_geo_relocalisation_and_its_model_path_relative_to_the_config() {
    let tmp = tmp_dir();
    let cfg = config::load(edited(&tmp, r#"^reloc = "geo" .*$"#, "reloc = \"geo\"", 1)).unwrap();
    assert_eq!(cfg.slam.reloc, "geo");
    let want = tmp.join("models").join("xfeat_640x352.onnx");
    assert_eq!(cfg.slam.xfeat_model, want.to_string_lossy());
    assert_eq!(cfg.slam.xfeat_width, 640);
    assert_eq!(config::load(robot_toml()).unwrap().slam.reloc, "geo"); // the robot's choice since 2026-11-27
    let votes = config::load(edited(&tmp, r#"^reloc = "geo" .*$"#, "reloc = \"votes\"", 1)).unwrap();
    assert_eq!(votes.slam.reloc, "votes");
}

#[test]
fn test_teleop_can_be_the_default_behaviour() {
    let cfg = config::load(edited(
        &tmp_dir(),
        r#"^default = "explore"$"#,
        "default = \"teleop\"",
        1,
    ))
    .unwrap();
    assert_eq!(cfg.behaviour.default, "teleop");
}

#[test]
fn test_cli_teleop_and_session() {
    // argparse's checks: --session's type (runtime::valid_session), --behaviour's choices (config::BEHAVIOURS;
    // Runtime::spawn refuses another)
    assert!(BEHAVIOURS.contains(&"teleop") && runtime::valid_session("home-1_a"));
    assert!(Options::new("x").session.is_none());
    assert!(runtime::valid_session(&"a".repeat(32)));
    for bad in [
        "",
        "Home",
        "-home",
        "_a",
        "a b",
        "a/b",
        &"a".repeat(33),
        "é",
        "a.b",
    ] {
        assert!(!runtime::valid_session(bad), "{bad:?}");
    }
    assert!(!BEHAVIOURS.contains(&"joystick"));
}

#[test]
fn test_ints_are_accepted_as_floats() {
    let cfg = config::load(edited(&tmp_dir(), r"^timeout_s = 2.0$", "timeout_s = 0", 1)).unwrap();
    assert_eq!(cfg.page.timeout_s, 0.0); // an f64 (the field's type)
}

#[test]
fn test_replace_and_command_line_overrides() {
    let cfg = config::load(robot_toml()).unwrap();
    let mut replaced = cfg.clone(); // Python's cfg.replace("controller", v_max=0.3)
    replaced.controller.v_max = 0.3;
    assert!(replaced.controller.v_max == 0.3 && cfg.controller.v_max == 0.15);
    let mut o = Options::new("x");
    (o.stale_s, o.v_max, o.page_timeout_s, o.port, o.w_max) =
        (Some(0.6), Some(0.2), Some(0.0), Some(8000), Some(0.4));
    let cfg = runtime::load_config(robot_toml(), &o).unwrap();
    assert_eq!(
        (
            cfg.controller.v_max,
            cfg.controller.w_max,
            cfg.page.timeout_s,
            cfg.page.port
        ),
        (0.2, 0.4, 0.0, 8000)
    );
    // the collision monitor's latency follows the staleness limit: the two cannot disagree
    assert!(approx(cfg.safety_params().latency, 0.6 + 0.63));
    let plain = runtime::load_config(robot_toml(), &Options::new("x")).unwrap();
    assert_eq!(plain, config::load(robot_toml()).unwrap());
    assert_eq!(cfg.as_dict()["safety"]["decel"], 0.64);
}

/// `[survey]`: optional, off when absent; when present its keys are required but n_frames, yaw_rate_dps,
/// turn_deg, turn_w and map_moving (their defaults: the discrete survey of before); parse() reads a config's
/// text as load() reads its file.
#[test]
fn test_survey_is_optional_and_checked() {
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let cfg = config::parse(&text, robot_toml()).unwrap();
    assert_eq!(cfg, config::load(robot_toml()).unwrap());
    assert!(!cfg.survey.enabled, "absent: off");
    let survey = "\n[survey]\nenabled = true\nstill_s = 1.0\nstill_v = 0.02\nstill_w = 0.05\nevery_m = 0.5\n\
                  every_deg = 60.0\nyaw_deg = 50.0\nn_frames = 3\nsettle_s = 0.4\n";
    let cfg = config::parse(&format!("{text}{survey}"), robot_toml()).unwrap();
    assert!(cfg.survey.enabled && cfg.survey.n_frames == 3 && cfg.survey.yaw_deg == 50.0);
    let missing = survey.replace("settle_s = 0.4\n", "");
    let e = config::parse(&format!("{text}{missing}"), robot_toml())
        .unwrap_err()
        .0;
    assert!(e.contains("[survey]: missing ['settle_s']"), "{e}");
    let wide = survey.replace("yaw_deg = 50.0", "yaw_deg = 120.0");
    let e = config::parse(&format!("{text}{wide}"), robot_toml())
        .unwrap_err()
        .0;
    assert!(e.contains("yaw_deg"), "{e}");
    // the new keys left out: their defaults (survey_off's)
    let off = config::survey_off();
    assert_eq!(
        (
            cfg.survey.yaw_rate_dps,
            cfg.survey.turn_deg,
            cfg.survey.turn_w,
            cfg.survey.map_moving
        ),
        (0.0, 0.0, 0.5, false)
    );
    assert_eq!(
        (off.yaw_rate_dps, off.turn_deg, off.turn_w, off.map_moving),
        (0.0, 0.0, 0.5, false)
    );
    // the microduck's table (microduck-python robots/microduck.toml): a sweep and a half turn, no n_frames
    let duck = "\n[survey]\nenabled = true\nstill_s = 1.0\nstill_v = 0.02\nstill_w = 0.05\nevery_m = 1.5\n\
                every_deg = 0.0\nyaw_deg = 90.0\nyaw_rate_dps = 60.0\nsettle_s = 0.5\nturn_deg = 180.0\n\
                turn_w = 0.6\nmap_moving = true\n";
    let d = config::parse(&format!("{text}{duck}"), robot_toml())
        .unwrap()
        .survey;
    assert!(d.enabled && d.yaw_rate_dps == 60.0 && d.turn_deg == 180.0 && d.turn_w == 0.6 && d.map_moving);
    assert_eq!(d.n_frames, off.n_frames);
    let bad = duck.replace("turn_w = 0.6", "turn_w = 0.0");
    let e = config::parse(&format!("{text}{bad}"), robot_toml())
        .unwrap_err()
        .0;
    assert!(e.contains("turn_w"), "{e}");
    let bad = duck.replace("map_moving = true", "map_moving = 1");
    let e = config::parse(&format!("{text}{bad}"), robot_toml())
        .unwrap_err()
        .0;
    assert!(e.contains("map_moving"), "{e}");
    let bad = duck.replace("map_moving = true", "map_movin = true");
    let e = config::parse(&format!("{text}{bad}"), robot_toml())
        .unwrap_err()
        .0;
    assert!(e.contains("unknown ['map_movin']"), "{e}");
}

#[test]
fn test_slam_vote_yaw_is_optional() {
    // absent: false, as before, and left out of meta.json's dict
    let cfg = config::load(robot_toml()).unwrap();
    assert!(!cfg.slam.vote_yaw);
    assert!(cfg.as_dict()["slam"].get("vote_yaw").is_none());
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let on = config::parse(
        &text.replacen("[slam]\n", "[slam]\nvote_yaw = true\n", 1),
        robot_toml(),
    )
    .unwrap();
    assert!(on.slam.vote_yaw);
    assert_eq!(on.as_dict()["slam"]["vote_yaw"], true);
    let bad = text.replacen("[slam]\n", "[slam]\nvote_yaw = 1\n", 1);
    assert!(config::parse(&bad, robot_toml()).is_err());
}

#[test]
fn test_slam_floor_attitude_is_optional() {
    let cfg = config::load(robot_toml()).unwrap();
    assert!(!cfg.slam.floor_attitude);
    assert!(cfg.as_dict()["slam"].get("floor_attitude").is_none());
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let on = config::parse(
        &text.replacen("[slam]\n", "[slam]\nfloor_attitude = true\n", 1),
        robot_toml(),
    )
    .unwrap();
    assert!(on.slam.floor_attitude);
    assert_eq!(on.as_dict()["slam"]["floor_attitude"], true);
}

#[test]
fn test_slam_sweep_view_deg_look_net_and_look_sweeps_are_optional_and_checked() {
    // absent: 0 / false / 0, as before, and left out of the dict
    let cfg = config::load(robot_toml()).unwrap();
    assert_eq!(
        (cfg.slam.sweep_view_deg, cfg.slam.look_net, cfg.slam.look_sweeps),
        (0.0, false, 0)
    );
    for key in ["sweep_view_deg", "look_net", "look_sweeps"] {
        assert!(cfg.as_dict()["slam"].get(key).is_none(), "{key}");
    }
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let with = |v: &str| text.replacen("[slam]\n", &format!("[slam]\n{v}\n"), 1);
    let on = config::parse(&with("sweep_view_deg = 15.0\nlook_net = true"), robot_toml()).unwrap();
    assert_eq!((on.slam.sweep_view_deg, on.slam.look_net), (15.0, true));
    assert_eq!(on.as_dict()["slam"]["sweep_view_deg"], 15.0);
    assert_eq!(on.as_dict()["slam"]["look_net"], true);
    for bad in [
        "sweep_view_deg = -1.0",
        "look_net = 1",
        "look_sweeps = -1",
        "look_sweeps = 1.5",
    ] {
        assert!(config::parse(&with(bad), robot_toml()).is_err(), "{bad}");
    }
    // look_sweeps needs the sweep look
    let turn = config::parse(&with("look_sweeps = 3"), robot_toml());
    assert!(turn.unwrap_err().0.contains("look_sweeps"));
    let survey = "\n[survey]\nenabled = true\nstill_s = 1.0\nstill_v = 0.02\nstill_w = 0.05\nevery_m = 1.0\n\
                  every_deg = 0.0\nyaw_deg = 60.0\nsettle_s = 0.5\n";
    let sweep = config::parse(
        &format!("{}{survey}", with("reloc_look = \"sweep\"\nlook_sweeps = 3")),
        robot_toml(),
    )
    .unwrap();
    assert_eq!(sweep.slam.look_sweeps, 3);
    assert_eq!(sweep.as_dict()["slam"]["look_sweeps"], 3);
}

#[test]
fn test_explore_turn_k_near_m_min_unknown_m2_are_optional_and_reach_the_planner() {
    // absent (the reference robot): the planner's values before they were settings, and left out of the dict
    let cfg = config::load(robot_toml()).unwrap();
    let d = navette_core::exploration::frontier::FrontierParams::default();
    assert_eq!(
        (config::TURN_K, config::MIN_UNKNOWN_M2),
        (d.turn_k, d.min_unknown_m2)
    );
    let fp = |c: &config::Config| navette_runtime::nav_loop::navigator_params(c).frontier;
    let f = fp(&cfg);
    assert_eq!(
        (f.turn_k, f.near_m, f.min_unknown_m2),
        (0.5, navette_runtime::nav_loop::NEAR_M, 0.1)
    );
    for k in ["turn_k", "near_m", "min_unknown_m2"] {
        assert!(cfg.as_dict()["explore"].get(k).is_none(), "{k}");
    }
    // given: in the planner's parameters and in the dict
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let text = text.replacen(
        "[explore]\n",
        "[explore]\nturn_k = 1.5\nnear_m = 0.6\nmin_unknown_m2 = 0.3\n",
        1,
    );
    let cfg = config::parse(&text, robot_toml()).unwrap();
    let f = fp(&cfg);
    assert_eq!((f.turn_k, f.near_m, f.min_unknown_m2), (1.5, 0.6, 0.3));
    assert_eq!(cfg.as_dict()["explore"]["turn_k"], 1.5);
    assert_eq!(cfg.as_dict()["explore"]["near_m"], 0.6);
    assert_eq!(cfg.as_dict()["explore"]["min_unknown_m2"], 0.3);
    // checked: a number
    let t = text.replace("near_m = 0.6", "near_m = \"far\"");
    assert!(config::parse(&t, robot_toml()).unwrap_err().0.contains("near_m"));
}

#[test]
fn test_slam_places_moving_is_optional() {
    // absent: off, as before, and left out of meta.json's dict; given: read
    let text = std::fs::read_to_string(robot_toml()).unwrap();
    let cfg = config::load(robot_toml()).unwrap();
    assert!(!cfg.slam.places_moving);
    let slam = "[slam]\nenabled = false\nplaces_moving = true\n";
    let with = if text.contains("[slam]\n") {
        text.replacen("[slam]\n", "[slam]\nplaces_moving = true\n", 1)
    } else {
        format!("{text}\n{slam}")
    };
    match config::parse(&with, robot_toml()) {
        Ok(c) => {
            assert!(c.slam.places_moving);
            assert_eq!(c.as_dict()["slam"]["places_moving"], true);
        }
        Err(e) => panic!("{}", e.0),
    }
}
