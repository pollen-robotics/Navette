//! The SLAM (docs/SLAM.md), ported from python/navette/slam and runtime/slam_*.py: the front end (submaps,
//! scan matching, pose graph: [`frontend`]), the place database and relocalisation ([`places`], [`reloc`],
//! [`georeloc`], [`reloc_worker`]), the saved maps ([`mapstore`]), the shadow mode that the loop feeds
//! ([`shadow`]: [`shadow::SlamShadow`] implements [`Slam`]) and the live correction of the navigator ([`live`]:
//! [`live::Live`] implements [`SlamLive`]). The runtime builds a shadow when `[slam] enabled` (runtime.rs); the
//! loop makes its calls at the same points, in the same order, as the Python's `loop.run`.
//!
//! Defined here: the traits the loop calls, `RelocLook` (slam_shadow.py, the START's relocalisation turn, a
//! navigator wrapper) and the pose helpers `compose` / `inverse` / `wrap` (slam/metrics.py).

pub mod data;
pub mod extract;
pub mod frontend;
pub mod georeloc;
pub mod live;
pub mod mapstore;
pub mod maptools;
pub mod metrics;
pub mod npz;
pub mod places;
pub mod reloc;
pub mod reloc_worker;
pub mod shadow;
pub mod view;
pub mod xfeat;

use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

use navette_core::geometry::Point2;
use navette_core::occupancy_grid::OccupancyGrid;
use navette_core::scan::Scan;

use crate::config::Slam as SlamCfg;
use crate::controller::Log;
use crate::interfaces::ImuSample;
use crate::nav_loop::{Nav, NavOut};
use crate::numpy::{cos_sin, py_mod};

/// A pose (x, y, theta) as slam/metrics.py's arrays (..., 3).
pub type Pose3 = [f64; 3];

/// Angle to [-pi, pi) (slam/metrics.py `wrap`: numpy's floor modulo).
pub fn wrap(a: f64) -> f64 {
    py_mod(a + PI, 2.0 * PI) - PI
}

/// a o b: b expressed in a's frame, put in a's parent frame (slam/metrics.py `compose`).
pub fn compose(a: Pose3, b: Pose3) -> Pose3 {
    let (c, s) = cos_sin(a[2]);
    [
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap(a[2] + b[2]),
    ]
}

/// slam/metrics.py `inverse`.
pub fn inverse(a: Pose3) -> Pose3 {
    let (c, s) = cos_sin(a[2]);
    [-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2])]
}

/// The calls the loop makes on the SLAM shadow (Python's `SlamShadow`). See slam_shadow.py for what each
/// does there.
pub trait Slam: Send {
    /// An identity of the current chunk (Python compares the chunk objects: `slam.chunk is nav_chunk`).
    fn chunk_id(&self) -> u64;
    /// The robot stopped: save the map now (in the shadow's worker), not only at exit.
    fn request_checkpoint(&mut self);
    fn add_imu(&mut self, samples: &[ImuSample]);
    fn set_moving(&mut self, moving: bool, t: f64);
    /// A START with this pose should relocalise first (first START with a saved map, after a handling).
    fn needs_reloc(&self) -> bool;
    /// The relocalisation is running in the shadow's worker.
    fn relocalising(&self) -> bool;
    fn mark_stuck(&mut self, t: f64);
    /// One navigation step: odometry pose, scan, camera height and heading, grey picture (w, h, pixels),
    /// whether the robot drives (and is not relocalising), 'up' in the camera frame, the camera's offset from
    /// the base (forward, left), whether this is the explorer's full look.
    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self,
        t: f64,
        pose: (f64, f64, f64),
        scan: &Scan,
        cam_h: f64,
        cam_heading: f64,
        gray: Option<(usize, usize, Vec<u8>)>,
        driving: bool,
        up_c: [f64; 3],
        cam_offset: (f64, f64),
        full_look: bool,
    );
    /// `[slam] places_moving`: a frame of a drive the scans do not take (the base not still) for a place
    /// keyframe only, step's arguments (the scan is not mapped). Nothing by default.
    #[allow(clippy::too_many_arguments)]
    fn step_places(
        &mut self,
        _t: f64,
        _pose: (f64, f64, f64),
        _scan: &Scan,
        _cam_h: f64,
        _cam_heading: f64,
        _gray: Option<(usize, usize, Vec<u8>)>,
        _up_c: [f64; 3],
        _cam_offset: (f64, f64),
    ) {
    }
    /// The status line shown with the run's.
    fn status(&self) -> String;
    /// The shadow's picture (JPEG), if any.
    fn view_jpg(&self) -> Option<Arc<Vec<u8>>>;
    /// Its pixels -> map frame (SlamView.frame), for a goal picked on it.
    fn view_frame(&self) -> Option<serde_json::Value>;
    fn goal(&self) -> Option<Pose3>;
    fn set_goal(&mut self, goal: Option<Pose3>);
    /// Save the map (at exit).
    fn save(&mut self) -> Result<(), String>;
    /// The current chunk's placement T (map <- the chunk's corrected frame), None before it is placed.
    fn chunk_placement(&self) -> Option<Pose3>;
    /// The latest published loop correction (corrected <- odom) if it is the current chunk's (Python:
    /// `slam.correction` when `chunks[c.chunk] is slam.chunk`: its `T[-1]`), else None.
    fn chunk_correction(&self) -> Option<Pose3>;
    /// The saved map's walls and seen cells (map frame), for a goto's prior.
    fn prior_points(&self) -> (Vec<Point2>, Vec<Point2>);
    /// RelocLook: the look starts at this camera pose.
    fn begin_look(&mut self, pose: Pose3);
    /// RelocLook after a head sweep that was not accepted (`[slam] reloc_look = "sweep"`): the turn starts at
    /// this camera pose, its views added to the sweep's. Default: a fresh look (an implementation without it).
    fn resume_look(&mut self, pose: Pose3) {
        self.begin_look(pose)
    }
    /// RelocLook: the turn is over, relocalise (in the worker).
    fn request_end_look(&mut self);
    /// `[slam] sweep_view_deg`: the look's next frames are a head sweep's, viewed by [`SweepViews`] (until the
    /// look ends or is resumed). Default: nothing, they are viewed as a turn's (an implementation without it).
    fn sweep_views(&mut self) {}
    /// `[slam] live`: the navigator's pose and map follow the loop closures (Python: `SlamLive(slam, log)`).
    fn make_live(&mut self) -> Box<dyn SlamLive>;
}

/// The SLAM shared between the loop and a RelocLook (Python shares the object).
pub type SharedSlam = Arc<Mutex<Box<dyn Slam>>>;

/// The calls the loop makes on Python's `SlamLive` (slam_live.py; the port: live::Live).
pub trait SlamLive: Send {
    /// A START (keep: the new navigator keeps the map).
    fn start(&mut self, keep: bool);
    /// The SLAM-corrected pose of the odometry pose at t.
    fn pose(&mut self, t: f64, pose: (f64, f64, f64)) -> (f64, f64, f64);
    /// Between navigator calls: a corrected map swapped in, or its rebuild started.
    fn poll(&mut self, nav: &mut dyn Nav);
    fn status(&self) -> String;
    /// The loop correction the navigator's poses hold (`held.T[-1]`).
    fn held(&self) -> Pose3;
}

/// `[slam] sweep_view_deg`: which frames of a head sweep become views of the relocalisation look. A view at
/// every `spacing` of camera heading from the sweep's first frame (the first frame past each such heading),
/// and at each end of the sweep (the frame furthest along, once the heading has come back half a spacing: a
/// head that stops short of its yaw still has its end viewed); none within half a spacing of a view already
/// taken in this sweep, so the way back adds nothing. Microduck 2026-12-31: view_deg (30) counted from the last
/// view gave 0, +30, 0, -33, -2 deg for a +-60 deg sweep: 3 directions, its ends missed by a degree.
///
/// Generic over the frame (`T`: what the caller makes a view of), so that only the frames taken are worked on.
pub struct SweepViews<T> {
    /// rad between views
    spacing: f64,
    /// the first frame's heading (rad, relative to the look's anchor): the headings of the views are counted
    /// from it, the frames' as `u` = their heading from it (a sweep spans less than a half turn)
    origin: Option<f64>,
    /// the previous frame's u
    prev: Option<f64>,
    /// +1 / -1: the way the heading goes; 0 until it is half a spacing from the origin
    dir: f64,
    /// the frame furthest along `dir` since the last end: (u, heading, frame)
    peak: Option<(f64, f64, T)>,
    /// the headings viewed in this sweep
    taken: Vec<f64>,
}

impl<T: Clone> SweepViews<T> {
    pub fn new(spacing_deg: f64) -> Self {
        Self {
            spacing: spacing_deg.to_radians(),
            origin: None,
            prev: None,
            dir: 0.0,
            peak: None,
            taken: Vec::new(),
        }
    }

    /// A frame of the sweep at heading `rel` (rad, relative to the look's anchor): the frames to view now as
    /// (heading, frame), an end that this frame confirms first.
    pub fn frame(&mut self, rel: f64, item: T) -> Vec<(f64, T)> {
        let s = self.spacing;
        let origin = *self.origin.get_or_insert(rel);
        let u = wrap(rel - origin);
        let mut out = Vec::new();
        if self.dir == 0.0 && u.abs() >= s / 2.0 {
            self.dir = u.signum(); // the sweep is under way
        }
        if self.dir != 0.0 {
            match &self.peak {
                // back half a spacing from the furthest frame: that was an end
                Some((pu, ..)) if (pu - u) * self.dir >= s / 2.0 => {
                    let (_, prel, pitem) = self.peak.take().expect("a peak");
                    if self.is_new(prel) {
                        self.taken.push(prel);
                        out.push((prel, pitem));
                    }
                    self.dir = -self.dir;
                    self.peak = Some((u, rel, item.clone()));
                }
                Some((pu, ..)) if (u - pu) * self.dir <= 0.0 => {} // not further along
                _ => self.peak = Some((u, rel, item.clone())),
            }
        }
        // a multiple of the spacing passed since the previous frame (the first frame is on one: u = 0)
        let crossed = self
            .prev
            .is_none_or(|p| (p.min(u) / s).ceil() <= (p.max(u) / s).floor());
        self.prev = Some(u);
        if crossed && self.is_new(rel) {
            self.taken.push(rel);
            out.push((rel, item));
        }
        out
    }

    /// No view of this sweep within half a spacing of `rel`.
    fn is_new(&self, rel: f64) -> bool {
        self.taken
            .iter()
            .all(|&t| wrap(rel - t).abs() >= self.spacing / 2.0)
    }
}

/// A navigator wrapper for a START that relocalises first (slam_shadow.py `RelocLook`): once the controller
/// drives, turn in place look_deg at look_w, feeding the navigator's map (observe) and the shadow's views;
/// then shadow.request_end_look() while the robot holds still (shadow.relocalising); then the navigator
/// takes over, or with then_stop the output says finished.
///
/// after_sweep (`[slam] reloc_look = "sweep"`): the START survey's head sweep was the look (the loop began it
/// and ended it): hold while it relocalises; accepted, no turn; not accepted, the turn resumes that look, its
/// views added to the sweep's.
///
/// `[slam] look_sweeps` N > 0: sweep, turn, sweep. A sweep not accepted is followed, while fewer than N were
/// made, by a turn of look_deg (resuming the look) that ends without relocalising: the wrapper then asks the
/// loop for a head sweep ([`Nav::take_reloc_sweep`]; the survey waits to be still and sweeps, its views join
/// the look) and holds; the loop ends that look with the sweep ([`Nav::end_reloc_sweep`]), and its result
/// decides as the first sweep's did. After the N-th sweep not accepted: give up (drive on, the shadow retries
/// while driving), as after a failed turn.
///
/// `[slam] look_net`: the turn ends on the net heading change from its start (unwrapped) instead of the summed
/// |heading steps|, which a swaying gait inflates; capped so that a robot that cannot turn does not turn for
/// ever: also at summed steps of LOOK_CAP_SUM x look_deg or after LOOK_CAP_TIME x look_deg / look_w seconds
/// (logged), then as at its end.
pub struct RelocLook {
    pub nav: Box<dyn Nav>,
    shadow: SharedSlam,
    cfg: SlamCfg,
    is_driving: Box<dyn Fn() -> bool + Send>,
    /// The current turn: summed |heading steps| and their signed sum (the net change, unwrapped).
    turned: f64,
    net: f64,
    last_h: Option<f64>,
    /// `[slam] look_net`: when the current turn began (its cap in time)
    t_turn: f64,
    log: Option<Log>,
    pub done: bool,
    then_stop: bool,
    /// The sweep's relocalisation: None without one; Some(false) until its result is known; Some(true) after.
    sweep_checked: Option<bool>,
    /// `[slam] look_sweeps`: head sweeps made in this look (the START survey's included).
    swept: usize,
    /// `[slam] look_sweeps`: a head sweep asked of the loop.
    sweep: SweepAsk,
}

/// `[slam] look_net`: the turn also ends at summed |heading steps| of this many look_deg (a sway summed 1.56 x
/// the net on the Microduck, 2026-12-31) ...
pub const LOOK_CAP_SUM: f64 = 2.0;
/// ... or after this many times look_deg / look_w (s): a robot that cannot turn.
pub const LOOK_CAP_TIME: f64 = 3.0;

/// A RelocLook's head sweep asked of the loop (`[slam] look_sweeps`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SweepAsk {
    None,
    /// Asked, the loop has not begun it.
    Wanted,
    /// Begun by the loop, not over.
    Running,
}

impl RelocLook {
    pub fn new(
        nav: Box<dyn Nav>,
        shadow: SharedSlam,
        cfg: &SlamCfg,
        is_driving: Box<dyn Fn() -> bool + Send>,
        then_stop: bool,
    ) -> Self {
        Self {
            nav,
            shadow,
            cfg: cfg.clone(),
            is_driving,
            turned: 0.0,
            net: 0.0,
            last_h: None,
            t_turn: 0.0,
            log: None,
            done: false,
            then_stop,
            sweep_checked: None,
            swept: 0,
            sweep: SweepAsk::None,
        }
    }

    /// The look was the START survey's head sweep (`[slam] reloc_look = "sweep"`): its result first, then the
    /// turn only if it was not accepted.
    pub fn after_sweep(mut self) -> Self {
        self.sweep_checked = Some(false);
        self.swept = 1;
        self
    }

    /// Where a capped turn is logged (`[slam] look_net`).
    pub fn with_log(mut self, log: Log) -> Self {
        self.log = Some(log);
        self
    }

    /// `[slam] look_sweeps`: head sweeps made in this look so far (the START survey's included).
    pub fn sweeps(&self) -> usize {
        self.swept
    }

    fn reloc(finished: bool) -> NavOut {
        NavOut::new(0.0, 0.0, 0.0, 0.0, "RELOC", finished)
    }
}

impl Nav for RelocLook {
    fn step(
        &mut self,
        t: f64,
        dt: f64,
        pose: [f64; 3],
        scan: &Scan,
        cam_h: f64,
        a: f64,
        v: f64,
        w: f64,
        v_prev: f64,
    ) -> NavOut {
        let relocalising = self
            .shadow
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .relocalising();
        if self.sweep != SweepAsk::None {
            // [slam] look_sweeps: the loop sweeps the head (it steps no navigator meanwhile): hold still
            self.nav.observe(t, pose, scan, cam_h);
            return Self::reloc(false);
        }
        if self.sweep_checked == Some(false) {
            // the sweep's look is relocalising (the loop ended it with the survey): hold still
            if relocalising || !(self.is_driving)() {
                self.nav.observe(t, pose, scan, cam_h);
                return Self::reloc(false);
            }
            self.sweep_checked = Some(true);
            // accepted (the chunk is placed): no turn
            self.done = !self
                .shadow
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .needs_reloc();
            // [slam] look_sweeps: not accepted after the last sweep: give up, no turn (its end_look was the
            // last relocalisation; the shadow retries while driving)
            let sweeps = self.cfg.look_sweeps.max(0) as usize;
            if sweeps > 0 && self.swept >= sweeps {
                self.done = true;
            }
        }
        if self.done && relocalising {
            // relocalising: hold still
            self.nav.observe(t, pose, scan, cam_h);
            return Self::reloc(false);
        }
        if self.done && self.then_stop {
            // relocalised (or not): the relocalise mode is over
            self.nav.observe(t, pose, scan, cam_h);
            return Self::reloc(true);
        }
        if self.done {
            return self.nav.step(t, dt, pose, scan, cam_h, a, v, w, v_prev);
        }
        if !(self.is_driving)() {
            return Self::reloc(false);
        }
        let last_h = match self.last_h {
            Some(h) => h,
            None => {
                // the look starts now (after the stand-up's sway): its anchor = this camera pose; after a sweep
                // not accepted, the turn adds its views to the sweep's
                let mut sh = self.shadow.lock().unwrap_or_else(|e| e.into_inner());
                if self.sweep_checked.is_some() {
                    sh.resume_look(pose);
                } else {
                    sh.begin_look(pose);
                }
                self.t_turn = t;
                pose[2]
            }
        };
        let d = wrap(pose[2] - last_h);
        self.turned += d.abs();
        self.net += d;
        self.last_h = Some(pose[2]);
        self.nav.observe(t, pose, scan, cam_h);
        // [slam] look_net: the net change from the turn's start, which a sway back and forth does not inflate
        let look = self.cfg.look_deg.to_radians();
        let turned = if self.cfg.look_net {
            // capped: summed steps of LOOK_CAP_SUM x look_deg, or LOOK_CAP_TIME x its time at look_w
            let limit_s = LOOK_CAP_TIME * look / self.cfg.look_w;
            if self.net.abs() < look && (self.turned >= LOOK_CAP_SUM * look || t - self.t_turn >= limit_s) {
                if let Some(log) = &self.log {
                    log(&format!(
                        "relocalisation turn capped: {:.0} deg net, {:.0} summed, in {:.1} s (look_deg {:.0})",
                        self.net.abs().to_degrees(),
                        self.turned.to_degrees(),
                        t - self.t_turn,
                        self.cfg.look_deg
                    ));
                }
                look
            } else {
                self.net.abs()
            }
        } else {
            self.turned
        };
        if turned >= look {
            if self.cfg.look_sweeps > 0 {
                // [slam] look_sweeps: the turn is over, a head sweep next (the look stays open: the sweep's
                // views join it; the loop ends it with the sweep, its result decides)
                self.sweep = SweepAsk::Wanted;
                (self.turned, self.net, self.last_h) = (0.0, 0.0, None);
                return Self::reloc(false);
            }
            self.done = true;
            self.shadow
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .request_end_look();
            return Self::reloc(false);
        }
        NavOut::new(0.0, self.cfg.look_w, 0.0, self.cfg.look_w, "RELOC", false)
    }

    // __getattr__: everything else is the navigator's
    fn observe(&mut self, t: f64, pose: [f64; 3], scan: &Scan, cam_h: f64) {
        self.nav.observe(t, pose, scan, cam_h)
    }
    // the loop's [survey] switch (still frames only, unless map_moving) must reach the navigator once it
    // drives: the trait's default ignores it, and START never unwraps a RelocLook
    fn set_mapping(&mut self, on: bool) {
        self.nav.set_mapping(on)
    }
    fn set_request(&mut self, v: f64, w: f64, t: f64) {
        self.nav.set_request(v, w, t)
    }
    fn set_goal(&mut self, x: f64, y: f64, theta: f64) {
        self.nav.set_goal(x, y, theta)
    }
    fn goal_state(&self) -> String {
        self.nav.goal_state()
    }
    fn has_request_look(&self) -> bool {
        self.nav.has_request_look()
    }
    fn request_look(&mut self) {
        self.nav.request_look()
    }
    fn ban_target(&mut self, t: f64) {
        self.nav.ban_target(t)
    }
    fn grid(&self) -> Option<&OccupancyGrid> {
        self.nav.grid()
    }
    fn grid_mut(&mut self) -> Option<&mut OccupancyGrid> {
        self.nav.grid_mut()
    }
    fn with_grid(&self, f: &mut dyn FnMut(Option<&OccupancyGrid>)) {
        self.nav.with_grid(f)
    }
    fn with_grid_mut(&mut self, f: &mut dyn FnMut(Option<&mut OccupancyGrid>)) {
        self.nav.with_grid_mut(f)
    }
    fn frontier_vec(&self) -> Option<Vec<Point2>> {
        self.nav.frontier_vec()
    }
    fn path_vec(&self) -> Option<Vec<Point2>> {
        self.nav.path_vec()
    }
    fn target(&self) -> Option<Point2> {
        self.nav.target()
    }
    fn frontier(&self) -> Option<&[Point2]> {
        self.nav.frontier()
    }
    fn path(&self) -> Option<&[Point2]> {
        self.nav.path()
    }
    fn reloc_done(&self) -> Option<bool> {
        Some(self.done)
    }
    fn take_reloc_sweep(&mut self) -> bool {
        if self.sweep == SweepAsk::Wanted {
            self.sweep = SweepAsk::Running;
            return true;
        }
        false
    }
    fn end_reloc_sweep(&mut self) {
        if self.sweep == SweepAsk::Running {
            // its look relocalising: hold until its result is known, then as after the first sweep
            self.sweep = SweepAsk::None;
            self.sweep_checked = Some(false);
            self.swept += 1;
        }
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}
