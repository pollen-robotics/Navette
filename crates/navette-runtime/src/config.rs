//! Robot config: one TOML file per robot (robots/<name>.toml) -> typed parameters. Port of
//! `python/navette/config.py`: the same files, keys, types, ranges, defaults (none: every key is required,
//! except the optional `[slam]` table) and error messages.
//!
//! Every robot parameter the runtime uses comes from this file; a missing or misspelled key is an error at
//! load time, not a silent fallback. The `[adapter]` table is the adapter's own: it is kept as a TOML table,
//! with the entries named in `adapter.paths` resolved against the config file's folder.
//!
//! ```no_run
//! let cfg = navette_runtime::config::load("robots/reachy_poussah.toml").unwrap();
//! let safety = cfg.safety_params();
//! ```
//!
//! Python's `Config.replace(section, **values)` is plain field assignment on a clone here (the fields are
//! public); like Python's, it does not validate again.

use std::fmt;
use std::path::{Component, Path, PathBuf};

use navette_core::collision_monitor::SafetyParams;
use serde::Serialize;
use toml::Value;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct RobotCfg {
    pub name: String,
    /// Python: the module with open(cfg, out_dir, ...) and open_replay(cfg, run_dir). Kept as given.
    pub adapter: String,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Footprint {
    /// m, circle around the base frame's origin that contains the robot
    pub radius: f64,
    /// m, extra clearance kept by the collision monitor
    pub margin: f64,
}

/// Collision monitor. Stopping distance planned at speed v: v * latency + v^2 / (2 decel), with
/// latency = perception.stale_s + base_lag_s (Config::safety_params).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Safety {
    pub v_max: f64,
    pub decel: f64,
    pub base_lag_s: f64,
    pub unseen_m: f64,
    pub reverse_max: f64,
    pub step: f64,
    pub n_speeds: i64,
    /// A bearing filled by an obstacle (no floor pixel) counts at the obstacle's distance; false: at 0, which
    /// refuses every arc (the core default).
    pub no_floor_at_obstacle: bool,
    /// Something already inside radius + margin refuses only the arcs that come nearer to it, and without an arc
    /// the robot turns to a heading that leads away; false: it refuses every arc (the core default).
    pub leave_close: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Perception {
    pub stale_s: f64,
    pub imu_max_age_s: f64,
    pub up_g_s: f64,
    pub near_k: i64,
    pub near_n: i64,
    pub pose_at_capture: bool,
    pub map_size_m: f64,
    /// Goal mode plans on what is known and this much (m) around it, not the whole map
    /// (`FrontierParams::goal_margin_m`). Optional, Rust runtime only: absent = 0, the whole map.
    pub goal_margin_m: f64,
    /// The step check (`pitch_check.rs`): a sustained pitch rise while driving marks the strip ahead costly
    /// and asks for a look. Optional, Rust runtime only: absent = true, as before.
    pub pitch_check: bool,
    /// deg above the driving baseline that the step check counts as a step (`PitchCheck::with_threshold`):
    /// higher for a gait that sways (Microduck, 2026-12-30: 6 fired 6-7 times on flat tiles in 3 minutes).
    /// Optional, Rust runtime only: absent = 6 (`pitch_check::THR_DEG`), as before.
    pub pitch_check_deg: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct CameraCfg {
    pub body_z: f64,
    pub blind_m: f64,
}

/// Exploration behaviour (the arc controller). See config.py for each key.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Explore {
    pub v_set: Vec<f64>,
    pub near_known: bool,
    pub spin_flip_deg: f64,
    pub spin_lead_s: f64,
    pub spin_accel: f64,
    pub spin_w_min: f64,
    pub blocked_s: f64,
    pub blocked_progress: bool,
    pub progress_m: f64,
    pub progress_deg: f64,
    pub recover_replan: bool,
    pub recover_hold_s: f64,
    pub look360_m: f64,
    pub look_again_m: f64,
    /// s, a frontier target not reached after this long is banned (`FrontierParams::target_timeout_s`):
    /// longer for a slow robot (Microduck, 2026-12-30: 0.10 m/s and 10-14 s of each 30 s turning, so targets
    /// 3-4 m away timed out and it went back and forth between the ends of a room). Optional, Rust runtime
    /// only: absent = 30, as before.
    pub target_timeout_s: f64,
    /// Only frontiers reached through known-free space count (`FrontierParams::reachable_only`): not the inside
    /// of an object whose near side the map holds as unknown, which the blind disk bridged (Microduck,
    /// 2026-12-31: a dog bed's carpet inside its rim held the explorer for a minute). Optional, Rust runtime
    /// only: absent = false, as before.
    pub reachable_only: bool,
    /// The planner's target is banned once the explorer found no way forward (a look down, `glance::NoPath`)
    /// toward the same place this many times (`glance::NoWayBan`; 0: never). Microduck, 2026-12-31: targets at
    /// a dog bed's rim brought four looks down in a minute. Optional, Rust runtime only: absent = 0, as before.
    pub blocked_ban_n: i64,
    /// m, the arc controller slows down within this of an obstacle in the chosen arc's path (within the
    /// clearance of the arc, ahead; `ExploreParams::slow_m`; 0: off). Microduck, 2026-12-31: it drove at its
    /// full 0.3 m/s up to a dog bed's rim. Optional, Rust runtime only: absent = 0, as before.
    pub slow_m: f64,
    /// Metres of path cost per radian the robot must turn toward a frontier (`FrontierParams::turn_k`): higher
    /// prefers frontiers ahead. Microduck, 2026-12-31: half its new targets lay to the side or behind, each a
    /// turn in place (50-116 deg turned per metre driven). Optional, Rust runtime only: absent = 0.5, as before.
    pub turn_k: f64,
    /// m, a target come within this of, faced, and still a frontier 5 s later is given up from near
    /// (`FrontierParams::near_m`, `nav_loop::NEAR_TIMEOUT_S`; 0: off): one the camera cannot see from there.
    /// Optional, Rust runtime only: absent = 0 (`nav_loop::NEAR_M`), as before.
    pub near_m: f64,
    /// m^2, unknown holes smaller than this are no frontier (`FrontierParams::min_unknown_m2`). Optional, Rust
    /// runtime only: absent = 0.1, as before.
    pub min_unknown_m2: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Behaviour {
    /// "explore", "forward" or "teleop"
    pub default: String,
    pub forward_v: f64,
    pub resume_n: i64,
    pub resume_margin: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Teleop {
    pub timeout_s: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ControllerCfg {
    pub v_max: f64,
    pub w_max: f64,
    pub cmd_hz: f64,
    pub start_timeout_s: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Page {
    /// Python: the status page's port. The Rust runtime serves no page (the embedding daemon does): kept for
    /// the same files and meta.json.
    pub port: i64,
    /// s, halt a run if the page (the control handle's polls) has been silent this long; 0 = off
    pub timeout_s: f64,
    /// s between two previews (here: the snapshot's map view, see `runtime::Snapshot::view`)
    pub preview_s: f64,
}

/// Head glance at the ground just ahead (only used if the adapter provides a Head).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Glance {
    pub n_frames: i64,
    pub settle_s: f64,
    pub cooldown_s: f64,
    pub moved_m: f64,
    pub turned_deg: f64,
    pub retries: i64,
}

/// SLAM shadow mode (slam::shadow). Optional table: absent = off ([`SLAM_OFF`]); read and checked as Python
/// does so that the same files load.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Slam {
    pub enabled: bool,
    pub maps_dir: String,
    pub vocab: String,
    pub look_w: f64,
    pub look_deg: f64,
    pub view_deg: f64,
    pub live: bool,
    pub reloc: String,
    pub xfeat_model: String,
    pub xfeat_width: i64,
    /// Feed the SLAM only the frames taken standing still, by `[survey]`'s test (no command sent, odometry
    /// under still_v / still_w for still_s; needs `[survey]` on): for a robot whose camera shakes while it
    /// moves (Microduck 2026-12-26: the walking frames put the floor at the wrong distance); the survey's still
    /// frames go to it too. Optional, Rust runtime only: absent = false, every frame of a drive and none of a
    /// survey, as before it existed.
    pub still_only: bool,
    /// A turn in place spanning this much (deg) closes a local map that is matched against the earlier ones
    /// (the front end's `SlamParams::spin_deg`): lower for a robot that looks around with its head rather
    /// than its body (Microduck: +-60 deg sweeps, 100). Optional, Rust runtime only: absent = 180, as before.
    pub spin_deg: f64,
    /// Count the head's yaw toward `spin_deg` (the front end's `SlamParams::spin_camera`), for a robot that
    /// looks around with its head while its base stays put (Microduck: its survey sweeps never closed a spin,
    /// 2026-12-30). Optional, Rust runtime only: absent = false, the base's turn only, as before.
    pub spin_camera: bool,
    /// When the scan refinement of an accepted image vote is not used (its two fits disagree), keep fitting
    /// the chunk in the saved map on later disjoint stretches of ~1 m driven; two in a row that agree (and
    /// stay within 1 m of the vote) confirm its place, so it merges (Microduck 2026-12-30: a retry's halves
    /// disagreed by 2.62 m and the run was saved unmerged). Optional, Rust runtime only: absent = false, the
    /// chunk stays unconfirmed, as before.
    pub confirm_later: bool,
    /// An image vote whose floor relative pose does not solve takes the yaw between the view and its matched
    /// map image (`PlaceParams::vote_yaw`) instead of assuming the view looked where the image did (Microduck
    /// 2026-12-31: the floor pose never solved and a START look's votes disagreed in heading). Optional, Rust
    /// runtime only: absent = false, as before.
    pub vote_yaw: bool,
    /// The image votes' floor relative pose uses each map image's recorded camera attitude (pitch, height)
    /// instead of the fixed 15 deg / 0.273 m of the Reachy Mini on its base (`PlaceParams::floor_attitude`):
    /// Microduck's camera is ~22 deg down at ~0.23 m, varying with its head and gait. Optional, Rust runtime
    /// only: absent = false, as before.
    pub floor_attitude: bool,
    /// How a START that must relocalise looks: "turn" turns the body in place `look_deg` (as before it
    /// existed); "sweep" relocalises from the START survey's head sweep first and turns `look_deg` only if
    /// that is not accepted, the turn's views added to the sweep's (needs `[survey]` on with `yaw_deg` > 0).
    /// Microduck 2026-12-26 (goto6 offline): a sweep alone 7 of 10, sweep + turn 9 of 10, no false match.
    /// Optional, Rust runtime only: absent = "turn".
    pub reloc_look: String,
    /// deg: a head sweep's views of the relocalisation look (`reloc_look = "sweep"`) at every this much of
    /// camera heading from the sweep's first frame, its ends included, none within half of it of a view of the
    /// same sweep (`slam::SweepViews`). Microduck 2026-12-31: with view_deg 30 counted from the last view, a
    /// +-60 deg sweep gave 5 views at 0, +30, 0, -33, -2 deg: 3 directions, none near +-60. Optional, Rust
    /// runtime only: absent = 0, a sweep's views as a turn's (view_deg from the last), as before.
    pub sweep_view_deg: f64,
    /// The relocalisation turn ends on the net heading change from its start (unwrapped), not the sum of
    /// |heading steps| (`RelocLook`). Microduck 2026-12-31: its sway summed to 222 deg for 142 net, the turn
    /// stopped early. Optional, Rust runtime only: absent = false, the sum, as before.
    pub look_net: bool,
    /// Head sweeps in all of a START's relocalisation look (`reloc_look = "sweep"`): after a sweep not accepted,
    /// turn the body look_deg, wait to be still, sweep again and relocalise with all the look's views so far;
    /// up to this many sweeps (so one turn fewer), then give up as after a failed turn. A robot that looks with
    /// its head, its body turning slowly (Microduck). Optional, Rust runtime only: absent = 0, the sweep then one
    /// turn of look_deg and its relocalisation, as before.
    pub look_sweeps: i64,
    /// With `still_only`, the frames of a drive taken while the base is not still still give place keyframes
    /// (images for relocalisation, every 0.5 m or view_deg of camera heading); the scans stay still-only
    /// (`Slam::step_places`). Microduck 2026-12-31: its walking frames were as sharp as its still ones (8 ms
    /// exposure); 28 of them added to a 299-image map took a head sweep from 0 votes to accepted. Optional, Rust
    /// runtime only: absent = false, still frames only, as before.
    pub places_moving: bool,
}

/// Python's `SLAM_OFF`.
pub fn slam_off() -> Slam {
    Slam {
        enabled: false,
        maps_dir: "~/navette/maps".into(),
        vocab: String::new(),
        look_w: 0.4,
        look_deg: 380.0,
        view_deg: 30.0,
        live: false,
        reloc: "votes".into(),
        xfeat_model: String::new(),
        xfeat_width: 320,
        still_only: false,
        spin_deg: 180.0,
        spin_camera: false,
        confirm_later: false,
        vote_yaw: false,
        floor_attitude: false,
        reloc_look: "turn".into(),
        sweep_view_deg: 0.0,
        look_net: false,
        look_sweeps: 0,
        places_moving: false,
    }
}

/// Map only standing still, looking around with the head (`[survey]`; runtime::survey). For a robot whose
/// camera shakes while it moves (a legged robot): its frames are only put into the map while the base has been
/// still for `still_s` (unless `map_moving`); while it drives it plans and checks its commands against that map
/// and its current scan. Every `every_m` driven or `every_deg` turned (and at each START) it stops, waits to be
/// still, and looks around: straight ahead, then to `yaw_deg` left and right with the head, either at discrete
/// poses (`n_frames` frames each) or in a continuous sweep at `yaw_rate_dps`; then, with `turn_deg`, it turns
/// in place that much and looks again. Optional table: absent = off ([`survey_off`]), and nothing changes.
/// Within it, n_frames, yaw_rate_dps, turn_deg, turn_w and map_moving may be left out: their defaults are the
/// discrete survey of before.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Survey {
    pub enabled: bool,
    /// s the base must have been still (no command sent, odometry under still_v and still_w) for its frames
    /// to be mapped
    pub still_s: f64,
    /// m/s and rad/s: odometry speeds that count as still
    pub still_v: f64,
    pub still_w: f64,
    /// m driven or deg turned since the last survey that start the next one (0: never on that count)
    pub every_m: f64,
    pub every_deg: f64,
    /// deg of head yaw each side (0: straight ahead only, no head move)
    pub yaw_deg: f64,
    /// frames into the map at each head pose
    pub n_frames: i64,
    /// s after each head move, on top of the head's move_s (continuous: also mapped straight ahead before the
    /// sweep)
    pub settle_s: f64,
    /// deg/s of a continuous head sweep, ahead -> yaw_deg left -> yaw_deg right -> ahead, every still frame
    /// into the map; 0 (default): the discrete poses, n_frames each
    pub yaw_rate_dps: f64,
    /// deg turned in place (left) after a look, then a second look (default 0: one look, no turn)
    pub turn_deg: f64,
    /// rad/s of that turn, at most (it slows down over its last 30 deg; default 0.5)
    pub turn_w: f64,
    /// true: a navigator step maps its frame while the base moves too (a gait that steadies the head); the
    /// surveys still happen. Default false: only once still for still_s
    pub map_moving: bool,
}

/// `[survey]` absent: off.
pub fn survey_off() -> Survey {
    Survey {
        enabled: false,
        still_s: 0.0,
        still_v: 0.02,
        still_w: 0.05,
        every_m: 0.0,
        every_deg: 0.0,
        yaw_deg: 0.0,
        n_frames: 1,
        settle_s: 0.0,
        yaw_rate_dps: 0.0,
        turn_deg: 0.0,
        turn_w: 0.5,
        map_moving: false,
    }
}

pub const RELOC_METHODS: [&str; 2] = ["votes", "geo"];
/// `[slam] reloc_look`: how a START that must relocalise looks around (Rust runtime only).
pub const RELOC_LOOKS: [&str; 2] = ["turn", "sweep"];
pub const BEHAVIOURS: [&str; 3] = ["explore", "forward", "teleop"];
/// `[explore] turn_k` and `min_unknown_m2` when absent: `FrontierParams::default()`'s (a test holds them equal).
pub const TURN_K: f64 = 0.5;
pub const MIN_UNKNOWN_M2: f64 = 0.1;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Config {
    pub path: String,
    pub robot: RobotCfg,
    pub footprint: Footprint,
    pub safety: Safety,
    pub perception: Perception,
    pub camera: CameraCfg,
    pub explore: Explore,
    pub behaviour: Behaviour,
    pub teleop: Teleop,
    pub controller: ControllerCfg,
    pub page: Page,
    pub glance: Glance,
    /// Optional table, Rust runtime only: absent = off.
    pub survey: Survey,
    /// The adapter's own table (Python: a dict), `paths` resolved.
    pub adapter: toml::Table,
    pub slam: Slam,
}

impl Config {
    /// navette_core's SafetyParams. The latency is the oldest perception the watchdog lets drive
    /// (perception.stale_s) plus the base's own lag: raising one raises the planned stopping distance.
    pub fn safety_params(&self) -> SafetyParams {
        let s = &self.safety;
        SafetyParams {
            radius: self.footprint.radius,
            margin: self.footprint.margin,
            v_max: s.v_max,
            decel: s.decel,
            latency: self.perception.stale_s + s.base_lag_s,
            unseen_m: s.unseen_m,
            reverse_max: s.reverse_max,
            step: s.step,
            n_speeds: s.n_speeds as usize,
            no_floor_at_obstacle: s.no_floor_at_obstacle,
            leave_close: s.leave_close,
        }
    }

    /// Python's `dataclasses.asdict(cfg)`, for meta.json. `survey` (Rust only) is left out when off and as
    /// an absent table leaves it, `perception.goal_margin_m` (Rust only) when 0, `perception.pitch_check` /
    /// `perception.pitch_check_deg` (Rust only) at true / 6, `explore.target_timeout_s`
    /// (Rust only) at 30, `explore.reachable_only` / `explore.blocked_ban_n` / `explore.slow_m` (Rust only) at
    /// false / 0 / 0, `explore.turn_k` / `explore.near_m` / `explore.min_unknown_m2` (Rust only) at 0.5 / 0 / 0.1,
    /// and
    /// `slam.still_only` /
    /// `slam.spin_deg` (Rust only) at false / 180, so that a config without them gives Python's dict.
    pub fn as_dict(&self) -> serde_json::Value {
        let mut v = serde_json::to_value(self).expect("a config serialises");
        if self.survey == survey_off() {
            if let serde_json::Value::Object(m) = &mut v {
                m.shift_remove("survey");
            }
        }
        if self.perception.goal_margin_m == 0.0 {
            if let Some(serde_json::Value::Object(m)) = v.get_mut("perception") {
                m.shift_remove("goal_margin_m");
            }
        }
        if let Some(serde_json::Value::Object(m)) = v.get_mut("perception") {
            if self.perception.pitch_check {
                m.shift_remove("pitch_check");
            }
            if self.perception.pitch_check_deg == crate::pitch_check::THR_DEG {
                m.shift_remove("pitch_check_deg");
            }
        }
        if let Some(serde_json::Value::Object(m)) = v.get_mut("explore") {
            if self.explore.target_timeout_s == 30.0 {
                m.shift_remove("target_timeout_s");
            }
            if !self.explore.reachable_only {
                m.shift_remove("reachable_only");
            }
            if self.explore.blocked_ban_n == 0 {
                m.shift_remove("blocked_ban_n");
            }
            if self.explore.slow_m == 0.0 {
                m.shift_remove("slow_m");
            }
            if self.explore.turn_k == TURN_K {
                m.shift_remove("turn_k");
            }
            if self.explore.near_m == crate::nav_loop::NEAR_M {
                m.shift_remove("near_m");
            }
            if self.explore.min_unknown_m2 == MIN_UNKNOWN_M2 {
                m.shift_remove("min_unknown_m2");
            }
        }
        if let Some(serde_json::Value::Object(m)) = v.get_mut("slam") {
            if !self.slam.still_only {
                m.shift_remove("still_only");
            }
            if self.slam.spin_deg == 180.0 {
                m.shift_remove("spin_deg");
            }
            if !self.slam.spin_camera {
                m.shift_remove("spin_camera");
            }
            if !self.slam.confirm_later {
                m.shift_remove("confirm_later");
            }
            if !self.slam.vote_yaw {
                m.shift_remove("vote_yaw");
            }
            if !self.slam.floor_attitude {
                m.shift_remove("floor_attitude");
            }
            if self.slam.reloc_look == "turn" {
                m.shift_remove("reloc_look");
            }
            if self.slam.sweep_view_deg == 0.0 {
                m.shift_remove("sweep_view_deg");
            }
            if !self.slam.look_net {
                m.shift_remove("look_net");
            }
            if self.slam.look_sweeps == 0 {
                m.shift_remove("look_sweeps");
            }
            if !self.slam.places_moving {
                m.shift_remove("places_moving");
            }
        }
        v
    }
}

/// A config file that cannot be used (Python: ValueError).
#[derive(Clone, Debug, PartialEq)]
pub struct ConfigError(pub String);

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ConfigError {}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Float,
    Int,
    Str,
    Bool,
    /// A list of speeds (Python: the field type `tuple`).
    Tuple,
}

impl Kind {
    fn name(self) -> &'static str {
        match self {
            Kind::Float => "float",
            Kind::Int => "int",
            Kind::Str => "str",
            Kind::Bool => "bool",
            Kind::Tuple => "tuple",
        }
    }
}

use Kind::{Bool, Float, Int, Str, Tuple};

/// The tables and their fields in Python's dataclass order (`_SECTIONS`).
const SECTIONS: [(&str, &[(&str, Kind)]); 11] = [
    ("robot", &[("name", Str), ("adapter", Str)]),
    ("footprint", &[("radius", Float), ("margin", Float)]),
    (
        "safety",
        &[
            ("v_max", Float),
            ("decel", Float),
            ("base_lag_s", Float),
            ("unseen_m", Float),
            ("reverse_max", Float),
            ("step", Float),
            ("n_speeds", Int),
            ("no_floor_at_obstacle", Bool),
            ("leave_close", Bool),
        ],
    ),
    (
        "perception",
        &[
            ("stale_s", Float),
            ("imu_max_age_s", Float),
            ("up_g_s", Float),
            ("near_k", Int),
            ("near_n", Int),
            ("pose_at_capture", Bool),
            ("map_size_m", Float),
            ("goal_margin_m", Float),
            ("pitch_check", Bool),
            ("pitch_check_deg", Float),
        ],
    ),
    ("camera", &[("body_z", Float), ("blind_m", Float)]),
    (
        "explore",
        &[
            ("v_set", Tuple),
            ("near_known", Bool),
            ("spin_flip_deg", Float),
            ("spin_lead_s", Float),
            ("spin_accel", Float),
            ("spin_w_min", Float),
            ("blocked_s", Float),
            ("blocked_progress", Bool),
            ("progress_m", Float),
            ("progress_deg", Float),
            ("recover_replan", Bool),
            ("recover_hold_s", Float),
            ("look360_m", Float),
            ("look_again_m", Float),
            ("target_timeout_s", Float),
            ("reachable_only", Bool),
            ("blocked_ban_n", Int),
            ("slow_m", Float),
            ("turn_k", Float),
            ("near_m", Float),
            ("min_unknown_m2", Float),
        ],
    ),
    (
        "behaviour",
        &[
            ("default", Str),
            ("forward_v", Float),
            ("resume_n", Int),
            ("resume_margin", Float),
        ],
    ),
    ("teleop", &[("timeout_s", Float)]),
    (
        "controller",
        &[
            ("v_max", Float),
            ("w_max", Float),
            ("cmd_hz", Float),
            ("start_timeout_s", Float),
        ],
    ),
    (
        "page",
        &[("port", Int), ("timeout_s", Float), ("preview_s", Float)],
    ),
    (
        "glance",
        &[
            ("n_frames", Int),
            ("settle_s", Float),
            ("cooldown_s", Float),
            ("moved_m", Float),
            ("turned_deg", Float),
            ("retries", Int),
        ],
    ),
];

/// Tables that may be absent (`_OPTIONAL`; then their *_OFF default).
const SLAM_FIELDS: &[(&str, Kind)] = &[
    ("enabled", Bool),
    ("maps_dir", Str),
    ("vocab", Str),
    ("look_w", Float),
    ("look_deg", Float),
    ("view_deg", Float),
    ("live", Bool),
    ("reloc", Str),
    ("xfeat_model", Str),
    ("xfeat_width", Int),
    ("still_only", Bool),
    ("spin_deg", Float),
    ("spin_camera", Bool),
    ("confirm_later", Bool),
    ("vote_yaw", Bool),
    ("floor_attitude", Bool),
    ("reloc_look", Str),
    ("sweep_view_deg", Float),
    ("look_net", Bool),
    ("look_sweeps", Int),
    ("places_moving", Bool),
];

/// `[survey]`, optional (Rust runtime only).
const SURVEY_FIELDS: &[(&str, Kind)] = &[
    ("enabled", Bool),
    ("still_s", Float),
    ("still_v", Float),
    ("still_w", Float),
    ("every_m", Float),
    ("every_deg", Float),
    ("yaw_deg", Float),
    ("n_frames", Int),
    ("settle_s", Float),
    ("yaw_rate_dps", Float),
    ("turn_deg", Float),
    ("turn_w", Float),
    ("map_moving", Bool),
];

/// `[survey]` keys that may be left out: [`survey_off`]'s value then (the behaviour of before they existed).
const SURVEY_OPTIONAL: &[&str] = &["n_frames", "yaw_rate_dps", "turn_deg", "turn_w", "map_moving"];

/// `[survey]` as given, its optional keys that are left out set to [`survey_off`]'s values.
fn survey_defaults(raw: &Value) -> Value {
    let mut v = raw.clone();
    if let Value::Table(t) = &mut v {
        let off = survey_off();
        for key in SURVEY_OPTIONAL {
            if !t.contains_key(*key) {
                let d = match *key {
                    "n_frames" => Value::Integer(off.n_frames),
                    "yaw_rate_dps" => Value::Float(off.yaw_rate_dps),
                    "turn_deg" => Value::Float(off.turn_deg),
                    "turn_w" => Value::Float(off.turn_w),
                    "map_moving" => Value::Boolean(off.map_moving),
                    _ => unreachable!(),
                };
                t.insert((*key).to_owned(), d);
            }
        }
    }
    v
}

/// Ranges: every number is finite and >= 0; these are > 0 (`_POSITIVE`).
fn positive(section: &str, key: &str) -> bool {
    let keys: &[&str] = match section {
        "safety" => &["v_max", "decel", "step", "n_speeds"],
        "slam" => &["look_w", "look_deg", "view_deg", "spin_deg"],
        "perception" => &[
            "stale_s",
            "imu_max_age_s",
            "near_k",
            "near_n",
            "map_size_m",
            "pitch_check_deg",
        ],
        "camera" => &["body_z"],
        "explore" => &["spin_w_min", "target_timeout_s"],
        "teleop" => &["timeout_s"],
        "controller" => &["v_max", "w_max", "cmd_hz", "start_timeout_s"],
        "page" => &["port"],
        "glance" => &["n_frames"],
        "survey" => &["still_v", "still_w", "n_frames", "turn_w"],
        _ => &[],
    };
    keys.contains(&key)
}

/// Python's `repr(x)` of a float.
fn py_float(x: f64) -> String {
    if x.is_nan() {
        "nan".into()
    } else if x.is_infinite() {
        if x > 0.0 { "inf" } else { "-inf" }.into()
    } else {
        format!("{x:?}")
    }
}

/// Python's `repr` of a value as tomllib gives it (str, int, float, bool, list, dict).
fn py_repr(v: &Value) -> String {
    match v {
        Value::String(s) => format!("'{}'", s.replace('\\', "\\\\").replace('\'', "\\'")),
        Value::Integer(i) => i.to_string(),
        Value::Float(f) => py_float(*f),
        Value::Boolean(b) => if *b { "True" } else { "False" }.into(),
        Value::Datetime(d) => d.to_string(),
        Value::Array(a) => format!("[{}]", a.iter().map(py_repr).collect::<Vec<_>>().join(", ")),
        Value::Table(t) => format!(
            "{{{}}}",
            t.iter()
                .map(|(k, v)| format!("'{k}': {}", py_repr(v)))
                .collect::<Vec<_>>()
                .join(", ")
        ),
    }
}

/// Python's repr of a sorted list of names: ['a', 'b'].
fn py_list(keys: &[String]) -> String {
    format!(
        "[{}]",
        keys.iter()
            .map(|k| format!("'{k}'"))
            .collect::<Vec<_>>()
            .join(", ")
    )
}

/// A number of a table, as Python sees it: an int or a float (bool is not a number).
fn number(v: &Value) -> Option<f64> {
    match v {
        Value::Integer(i) => Some(*i as f64),
        Value::Float(f) => Some(*f),
        _ => None,
    }
}

/// One table checked (`_section`): every field present, no other key, the right type (ints accepted as
/// floats; bool is not a number), the ranges. Returns the table (validated).
fn section<'a>(name: &str, fields: &[(&str, Kind)], raw: &'a Value) -> Result<&'a toml::Table, String> {
    // a table given as something else: Python's set(raw) fails differently; here: not a table
    let Some(table) = raw.as_table() else {
        return Err(format!("[{name}]: expected a table"));
    };
    let names: Vec<&str> = fields.iter().map(|(n, _)| *n).collect();
    let mut missing: Vec<String> = names
        .iter()
        .filter(|n| !table.contains_key(**n))
        .map(|n| n.to_string())
        .collect();
    let mut extra: Vec<String> = table
        .keys()
        .filter(|k| !names.contains(&k.as_str()))
        .cloned()
        .collect();
    missing.sort();
    extra.sort();
    if !missing.is_empty() || !extra.is_empty() {
        let parts: Vec<String> = [("missing", &missing), ("unknown", &extra)]
            .iter()
            .filter(|(_, keys)| !keys.is_empty())
            .map(|(what, keys)| format!("{what} {}", py_list(keys)))
            .collect();
        return Err(format!("[{name}]: {}", parts.join("; ")));
    }
    for &(key, kind) in fields {
        let v = &table[key];
        match kind {
            Tuple => {
                // a list of speeds
                let ok = match v {
                    Value::Array(a) => {
                        !a.is_empty()
                            && a.iter()
                                .all(|x| number(x).is_some_and(|x| x.is_finite() && x > 0.0))
                    }
                    _ => false,
                };
                if !ok {
                    return Err(format!(
                        "[{name}] {key} = {}: expected a non-empty list of numbers > 0",
                        py_repr(v)
                    ));
                }
                continue;
            }
            Bool => {
                // a switch: true or false only
                if !v.is_bool() {
                    return Err(format!("[{name}] {key} = {}: expected bool", py_repr(v)));
                }
                continue;
            }
            _ => {}
        }
        let type_ok = match kind {
            Float => matches!(v, Value::Integer(_) | Value::Float(_)),
            Int => matches!(v, Value::Integer(_)),
            Str => matches!(v, Value::String(_)),
            _ => unreachable!(),
        };
        if !type_ok {
            return Err(format!(
                "[{name}] {key} = {}: expected {}",
                py_repr(v),
                kind.name()
            ));
        }
        if kind != Str {
            let x = number(v).expect("checked above");
            let pos = positive(name, key);
            if !(x.is_finite() && if pos { x > 0.0 } else { x >= 0.0 }) {
                return Err(format!(
                    "[{name}] {key} = {}: must be finite and {}",
                    py_repr(v),
                    if pos { "> 0" } else { ">= 0" }
                ));
            }
        }
    }
    if name == "page" && table["port"].as_integer().is_some_and(|p| p > 65535) {
        return Err(format!(
            "[page] port = {}: must be at most 65535",
            py_repr(&table["port"])
        ));
    }
    if name == "perception" {
        let (k, n) = (&table["near_k"], &table["near_n"]);
        if k.as_integer() > n.as_integer() {
            return Err(format!(
                "[perception] near_k = {}: must be at most near_n ({})",
                py_repr(k),
                py_repr(n)
            ));
        }
    }
    Ok(table)
}

fn f(t: &toml::Table, key: &str) -> f64 {
    number(&t[key]).expect("validated")
}

fn i(t: &toml::Table, key: &str) -> i64 {
    t[key].as_integer().expect("validated")
}

fn b(t: &toml::Table, key: &str) -> bool {
    t[key].as_bool().expect("validated")
}

fn s(t: &toml::Table, key: &str) -> String {
    t[key].as_str().expect("validated").to_owned()
}

/// Python's `os.path.normpath`: `.` and `..` resolved lexically.
fn normpath(p: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for c in p.components() {
        match c {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push("..");
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    if out.as_os_str().is_empty() {
        out.push(".");
    }
    out
}

/// Python's `os.path.abspath`.
fn abspath(p: &Path) -> PathBuf {
    if p.is_absolute() {
        normpath(p)
    } else {
        normpath(&std::env::current_dir().unwrap_or_default().join(p))
    }
}

fn path_string(p: &Path) -> String {
    p.to_string_lossy().into_owned()
}

/// Read and check a robot config (Python: `config.load`).
pub fn load(path: impl AsRef<Path>) -> Result<Config, ConfigError> {
    let path = path.as_ref();
    let text = std::fs::read_to_string(path).map_err(|e| ConfigError(format!("{}: {e}", path.display())))?;
    parse(&text, path)
}

/// [`load`] of a config's text, as if read from `path` (its messages name it, and the adapter's files resolve
/// against its folder): for a daemon that carries its robot config in its binary.
pub fn parse(text: &str, path: impl AsRef<Path>) -> Result<Config, ConfigError> {
    let path = path.as_ref();
    let shown = path.display().to_string();
    let raw: toml::Table = text.parse().map_err(|e| ConfigError(format!("{shown}: {e}")))?;
    let known: Vec<&str> = SECTIONS.iter().map(|(n, _)| *n).collect();
    let mut unknown: Vec<String> = raw
        .keys()
        .filter(|k| !known.contains(&k.as_str()) && !["slam", "survey", "adapter"].contains(&k.as_str()))
        .cloned()
        .collect();
    let mut absent: Vec<String> = known
        .iter()
        .filter(|n| !raw.contains_key(**n))
        .map(|n| n.to_string())
        .collect();
    unknown.sort();
    absent.sort();
    if !unknown.is_empty() || !absent.is_empty() {
        let parts: Vec<String> = [("missing tables", &absent), ("unknown tables", &unknown)]
            .iter()
            .filter(|(_, keys)| !keys.is_empty())
            .map(|(what, keys)| format!("{what} {}", py_list(keys)))
            .collect();
        return Err(ConfigError(format!("{shown}: {}", parts.join("; "))));
    }
    let err = |e: String| ConfigError(format!("{shown}: {e}"));
    // [perception] goal_margin_m may be left out (Rust runtime only): 0, the whole map, as before it existed
    let mut raw = raw;
    if let Some(toml::Value::Table(t)) = raw.get_mut("perception") {
        t.entry("goal_margin_m").or_insert(toml::Value::Float(0.0));
        // pitch_check / pitch_check_deg likewise: on at 6 deg, as before they existed
        t.entry("pitch_check").or_insert(toml::Value::Boolean(true));
        t.entry("pitch_check_deg")
            .or_insert(toml::Value::Float(crate::pitch_check::THR_DEG));
    }
    // [explore] target_timeout_s may be left out (Rust runtime only): 30 s, as before it existed; reachable_only
    // blocked_ban_n and slow_m likewise: off; turn_k, near_m and min_unknown_m2: the planner's values before them
    if let Some(toml::Value::Table(t)) = raw.get_mut("explore") {
        t.entry("target_timeout_s").or_insert(toml::Value::Float(30.0));
        t.entry("reachable_only").or_insert(toml::Value::Boolean(false));
        t.entry("blocked_ban_n").or_insert(toml::Value::Integer(0));
        t.entry("slow_m").or_insert(toml::Value::Float(0.0));
        t.entry("turn_k").or_insert(toml::Value::Float(TURN_K));
        t.entry("near_m")
            .or_insert(toml::Value::Float(crate::nav_loop::NEAR_M));
        t.entry("min_unknown_m2")
            .or_insert(toml::Value::Float(MIN_UNKNOWN_M2));
    }
    // [slam] still_only, spin_deg and reloc_look may be left out (Rust runtime only): every frame, 180 deg and
    // a turn, as before
    if let Some(toml::Value::Table(t)) = raw.get_mut("slam") {
        t.entry("still_only").or_insert(toml::Value::Boolean(false));
        t.entry("spin_deg").or_insert(toml::Value::Float(180.0));
        t.entry("spin_camera").or_insert(toml::Value::Boolean(false));
        t.entry("confirm_later").or_insert(toml::Value::Boolean(false));
        t.entry("vote_yaw").or_insert(toml::Value::Boolean(false));
        t.entry("floor_attitude").or_insert(toml::Value::Boolean(false));
        t.entry("reloc_look")
            .or_insert(toml::Value::String("turn".into()));
        t.entry("sweep_view_deg").or_insert(toml::Value::Float(0.0));
        t.entry("look_net").or_insert(toml::Value::Boolean(false));
        t.entry("look_sweeps").or_insert(toml::Value::Integer(0));
        t.entry("places_moving").or_insert(toml::Value::Boolean(false));
    }
    let mut tables = Vec::new();
    for (name, fields) in SECTIONS {
        tables.push(section(name, fields, &raw[name]).map_err(err)?);
    }
    let survey = match raw.get("survey") {
        Some(v) => {
            let filled = survey_defaults(v);
            let t = section("survey", SURVEY_FIELDS, &filled).map_err(err)?;
            Survey {
                enabled: b(t, "enabled"),
                still_s: f(t, "still_s"),
                still_v: f(t, "still_v"),
                still_w: f(t, "still_w"),
                every_m: f(t, "every_m"),
                every_deg: f(t, "every_deg"),
                yaw_deg: f(t, "yaw_deg"),
                n_frames: i(t, "n_frames"),
                settle_s: f(t, "settle_s"),
                yaw_rate_dps: f(t, "yaw_rate_dps"),
                turn_deg: f(t, "turn_deg"),
                turn_w: f(t, "turn_w"),
                map_moving: b(t, "map_moving"),
            }
        }
        None => survey_off(),
    };
    if survey.yaw_deg > 90.0 {
        return Err(ConfigError(format!(
            "{shown}: [survey] yaw_deg = {}: must be at most 90",
            survey.yaw_deg
        )));
    }
    let slam_table = match raw.get("slam") {
        Some(v) => Some(section("slam", SLAM_FIELDS, v).map_err(err)?),
        None => None,
    };
    let [robot, footprint, safety, perception, camera, explore, behaviour, teleop, controller, page, glance] =
        tables[..]
    else {
        unreachable!()
    };
    let default = s(behaviour, "default");
    if !BEHAVIOURS.contains(&default.as_str()) {
        return Err(ConfigError(format!(
            "{shown}: [behaviour] default must be 'explore', 'forward' or 'teleop'"
        )));
    }
    let folder = abspath(path).parent().map(Path::to_path_buf).unwrap_or_default();
    let mut adapter = match raw.get("adapter") {
        Some(Value::Table(t)) => t.clone(),
        Some(other) => {
            return Err(ConfigError(format!(
                "{shown}: [adapter] must be a table, got {}",
                py_repr(other)
            )))
        }
        None => toml::Table::new(),
    };
    // files of the adapter, relative to the config file
    let paths: Vec<String> = match adapter.get("paths") {
        Some(Value::Array(a)) => a.iter().filter_map(|k| k.as_str().map(str::to_owned)).collect(),
        _ => Vec::new(),
    };
    for key in paths {
        let Some(rel) = adapter.get(&key).and_then(Value::as_str) else {
            return Err(ConfigError(format!(
                "{shown}: [adapter] paths names '{key}', which is not a string"
            )));
        };
        let resolved = path_string(&normpath(&folder.join(rel)));
        adapter.insert(key, Value::String(resolved));
    }
    let mut slam = match slam_table {
        Some(t) => Slam {
            enabled: b(t, "enabled"),
            maps_dir: s(t, "maps_dir"),
            vocab: s(t, "vocab"),
            look_w: f(t, "look_w"),
            look_deg: f(t, "look_deg"),
            view_deg: f(t, "view_deg"),
            live: b(t, "live"),
            reloc: s(t, "reloc"),
            xfeat_model: s(t, "xfeat_model"),
            xfeat_width: i(t, "xfeat_width"),
            still_only: b(t, "still_only"),
            spin_deg: f(t, "spin_deg"),
            spin_camera: b(t, "spin_camera"),
            confirm_later: b(t, "confirm_later"),
            vote_yaw: b(t, "vote_yaw"),
            floor_attitude: b(t, "floor_attitude"),
            reloc_look: s(t, "reloc_look"),
            sweep_view_deg: f(t, "sweep_view_deg"),
            look_net: b(t, "look_net"),
            look_sweeps: i(t, "look_sweeps"),
            places_moving: b(t, "places_moving"),
        },
        None => slam_off(),
    };
    if slam_table.is_some() {
        if !slam.vocab.is_empty() {
            slam.vocab = path_string(&normpath(&folder.join(&slam.vocab)));
        }
        if !RELOC_METHODS.contains(&slam.reloc.as_str()) {
            return Err(ConfigError(format!(
                "{shown}: [slam] reloc must be one of {}",
                RELOC_METHODS.join(", ")
            )));
        }
        if slam.reloc == "geo" && slam.xfeat_model.is_empty() {
            return Err(ConfigError(format!(
                "{shown}: [slam] reloc = 'geo' needs xfeat_model"
            )));
        }
        if !slam.xfeat_model.is_empty() {
            slam.xfeat_model = path_string(&normpath(&folder.join(&slam.xfeat_model)));
        }
        if !(slam.spin_deg > 0.0 && slam.spin_deg <= 360.0) {
            return Err(ConfigError(format!(
                "{shown}: [slam] spin_deg = {}: must be above 0 and at most 360",
                slam.spin_deg
            )));
        }
        if slam.still_only && !survey.enabled {
            return Err(ConfigError(format!(
                "{shown}: [slam] still_only needs [survey] enabled (its still test)"
            )));
        }
        if !RELOC_LOOKS.contains(&slam.reloc_look.as_str()) {
            return Err(ConfigError(format!(
                "{shown}: [slam] reloc_look must be one of {}",
                RELOC_LOOKS.join(", ")
            )));
        }
        if slam.reloc_look == "sweep" && !(survey.enabled && survey.yaw_deg > 0.0) {
            return Err(ConfigError(format!(
                "{shown}: [slam] reloc_look = 'sweep' needs [survey] enabled with a head (yaw_deg > 0)"
            )));
        }
        if slam.look_sweeps > 0 && slam.reloc_look != "sweep" {
            return Err(ConfigError(format!(
                "{shown}: [slam] look_sweeps > 0 needs reloc_look = 'sweep'"
            )));
        }
    }
    Ok(Config {
        path: path_string(&abspath(path)),
        robot: RobotCfg {
            name: s(robot, "name"),
            adapter: s(robot, "adapter"),
        },
        footprint: Footprint {
            radius: f(footprint, "radius"),
            margin: f(footprint, "margin"),
        },
        safety: Safety {
            v_max: f(safety, "v_max"),
            decel: f(safety, "decel"),
            base_lag_s: f(safety, "base_lag_s"),
            unseen_m: f(safety, "unseen_m"),
            reverse_max: f(safety, "reverse_max"),
            step: f(safety, "step"),
            n_speeds: i(safety, "n_speeds"),
            no_floor_at_obstacle: b(safety, "no_floor_at_obstacle"),
            leave_close: b(safety, "leave_close"),
        },
        perception: Perception {
            stale_s: f(perception, "stale_s"),
            imu_max_age_s: f(perception, "imu_max_age_s"),
            up_g_s: f(perception, "up_g_s"),
            near_k: i(perception, "near_k"),
            near_n: i(perception, "near_n"),
            pose_at_capture: b(perception, "pose_at_capture"),
            map_size_m: f(perception, "map_size_m"),
            goal_margin_m: f(perception, "goal_margin_m"),
            pitch_check: b(perception, "pitch_check"),
            pitch_check_deg: f(perception, "pitch_check_deg"),
        },
        camera: CameraCfg {
            body_z: f(camera, "body_z"),
            blind_m: f(camera, "blind_m"),
        },
        explore: Explore {
            v_set: explore["v_set"]
                .as_array()
                .expect("validated")
                .iter()
                .map(|x| number(x).expect("validated"))
                .collect(),
            near_known: b(explore, "near_known"),
            spin_flip_deg: f(explore, "spin_flip_deg"),
            spin_lead_s: f(explore, "spin_lead_s"),
            spin_accel: f(explore, "spin_accel"),
            spin_w_min: f(explore, "spin_w_min"),
            blocked_s: f(explore, "blocked_s"),
            blocked_progress: b(explore, "blocked_progress"),
            progress_m: f(explore, "progress_m"),
            progress_deg: f(explore, "progress_deg"),
            recover_replan: b(explore, "recover_replan"),
            recover_hold_s: f(explore, "recover_hold_s"),
            look360_m: f(explore, "look360_m"),
            look_again_m: f(explore, "look_again_m"),
            target_timeout_s: f(explore, "target_timeout_s"),
            reachable_only: b(explore, "reachable_only"),
            blocked_ban_n: i(explore, "blocked_ban_n"),
            slow_m: f(explore, "slow_m"),
            turn_k: f(explore, "turn_k"),
            near_m: f(explore, "near_m"),
            min_unknown_m2: f(explore, "min_unknown_m2"),
        },
        behaviour: Behaviour {
            default,
            forward_v: f(behaviour, "forward_v"),
            resume_n: i(behaviour, "resume_n"),
            resume_margin: f(behaviour, "resume_margin"),
        },
        teleop: Teleop {
            timeout_s: f(teleop, "timeout_s"),
        },
        controller: ControllerCfg {
            v_max: f(controller, "v_max"),
            w_max: f(controller, "w_max"),
            cmd_hz: f(controller, "cmd_hz"),
            start_timeout_s: f(controller, "start_timeout_s"),
        },
        page: Page {
            port: i(page, "port"),
            timeout_s: f(page, "timeout_s"),
            preview_s: f(page, "preview_s"),
        },
        glance: Glance {
            n_frames: i(glance, "n_frames"),
            settle_s: f(glance, "settle_s"),
            cooldown_s: f(glance, "cooldown_s"),
            moved_m: f(glance, "moved_m"),
            turned_deg: f(glance, "turned_deg"),
            retries: i(glance, "retries"),
        },
        survey,
        adapter,
        slam,
    })
}
