//! Pure-logic core for the v0.5 4-joint desktop robot arm:
//! - Joint/PWM/ADC calibration and zero-jump startup pose from live pot wipers
//! - Joint & coupled collision limits (from `limits.json`)
//! - Two-phase move planner, discrete trapezoidal profile, non-reversing STOP
//! - Forward & inverse kinematics (`L1 = 85`, `PAD_X = 125`, `SHOULDER_Z = 92.5` mm)
//! - Command parser (`J`, `P`, `S`, `H`, `K`, `C`, `A`, `B`, `U`) & 50 Hz recorder
//! - QWP encoder for live QuestDB telemetry (`arm_joints` + shared `health` table)
//!
//! Tested on the host: `cargo test --lib --target x86_64-unknown-linux-gnu`
#![cfg_attr(not(test), no_std)]

use core::fmt::Write;
use libm::{acosf, asinf, atan2f, cosf, fabsf, fmaxf, fminf, roundf, sinf, sqrtf};
use qwp_embedded as qwp;

pub const N: usize = 4;
pub const YAW: usize = 0;
pub const SHOULDER: usize = 1;
pub const ELBOW: usize = 2;
pub const GRIP: usize = 3;

pub const NAMES: [&str; N] = ["yaw", "shoulder", "elbow", "gripper"];
pub const BOOT_ORDER: [usize; N] = [GRIP, YAW, SHOULDER, ELBOW];

// ---- Geometry (mm), from arm.py v0.5 ----
pub const L1: f32 = 85.0;
pub const PAD_X: f32 = 125.0;
pub const PAD_N: f32 = 4.6;
pub const PAD_LAT: f32 = 4.1;
pub const SHOULDER_Z: f32 = 95.8;
pub const MIN_PAD_Z: f32 = 15.0;
pub const MIN_PAD_R: f32 = 72.0;

// ---- Joint limits & dynamics ----
pub const HOME_JOINT: [f32; N] = [0.0, 90.0, -90.0, 0.0];
pub const JMIN: [f32; N] = [-90.0, 0.0, -140.0, 0.0];
pub const JMAX: [f32; N] = [90.0, 180.0, 0.0, 35.0];
pub const VMAX: [f32; N] = [60.0, 90.0, 90.0, 90.0];
pub const AMAX: [f32; N] = [300.0, 400.0, 400.0, 600.0];

pub const FRAME_MS: u64 = 20; // 50 Hz control & telemetry
pub const DT_S: f32 = 0.02;
pub const IDLE_PARK_MS: u64 = 120_000;
pub const PWM_BITS: u32 = 14;
pub const PWM_MAX_DUTY: u32 = 1 << PWM_BITS; // 16384 counts per 20,000 us -> 1.22 us/step
pub const MAX_FRAMES: usize = 1500; // 30 s at 50 Hz (~18 KB)

/// Coupled elbow limit from `limits.py` v0.5 (`limits.json`).
/// Use the row at or BELOW the shoulder angle; never interpolate.
pub const CPL_SH: [f32; 14] = [
    0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0,
];
pub const CPL_EL: [f32; 14] = [
    -40.0, -50.0, -60.0, -70.0, -80.0, -95.0, -105.0, -105.0, -110.0, -120.0, -125.0, -135.0,
    -135.0, -140.0,
];

const DEG_TO_RAD: f32 = core::f32::consts::PI / 180.0;
const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;

pub const DEVICE: &str = "robot-arm";
pub const SYMBOLS: [&str; 1] = [DEVICE];

// ---- Helpers ----

#[inline]
pub fn clampf(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

pub fn elbow_min_for(shoulder: f32) -> f32 {
    let mut m = CPL_EL[0];
    for i in 0..CPL_SH.len() {
        if shoulder >= CPL_SH[i] {
            m = CPL_EL[i];
        }
    }
    m
}

pub fn limit_pose(p: &mut [f32; N]) {
    for j in 0..N {
        p[j] = clampf(p[j], JMIN[j], JMAX[j]);
    }
    let em = elbow_min_for(p[SHOULDER]);
    if p[ELBOW] < em {
        p[ELBOW] = em;
    }
}

/// Convert pulse width in microseconds (0 = off/limp) to 14-bit LEDC hardware duty count.
pub fn us_to_duty(us: f32) -> u32 {
    if us <= 0.0 || !us.is_finite() {
        return 0;
    }
    roundf(clampf(us, 400.0, 2600.0) * (PWM_MAX_DUTY as f32) / 20_000.0) as u32
}

// ---- Kinematics ----

/// Forward kinematics: pad position `(x, y, z)` in mm (origin: base axis on desk).
pub fn fk(q: &[f32; N]) -> (f32, f32, f32) {
    let s = q[SHOULDER] * DEG_TO_RAD;
    let e = q[ELBOW] * DEG_TO_RAD;
    let yaw = q[YAW] * DEG_TO_RAD;
    let a = s + e;
    let r = L1 * cosf(s) + PAD_X * cosf(a) - PAD_N * sinf(a);
    let z = SHOULDER_Z + L1 * sinf(s) + PAD_X * sinf(a) + PAD_N * cosf(a);
    let x = r * cosf(yaw) - PAD_LAT * sinf(yaw);
    let y = r * sinf(yaw) + PAD_LAT * cosf(yaw);
    (x, y, z)
}

/// Inverse kinematics: finger pads to `(x, y, z)` mm.
pub fn ik(x: f32, y: f32, z: f32) -> Result<[f32; N], &'static str> {
    let rho = sqrtf(x * x + y * y);
    if rho < MIN_PAD_R {
        return Err("too close to the base");
    }
    if z < MIN_PAD_Z {
        return Err("too low");
    }
    let r = sqrtf(rho * rho - PAD_LAT * PAD_LAT);
    let yaw = atan2f(y, x) - asinf(PAD_LAT / rho);
    let zz = z - SHOULDER_Z;
    let l2 = sqrtf(PAD_X * PAD_X + PAD_N * PAD_N);
    let phi = atan2f(PAD_N, PAD_X);
    let d = (r * r + zz * zz - L1 * L1 - l2 * l2) / (2.0 * L1 * l2);
    if d > 1.0 || d < -1.0 {
        return Err("out of reach");
    }
    let t2p = -acosf(d);
    let t1 = atan2f(zz, r) - atan2f(l2 * sinf(t2p), L1 + l2 * cosf(t2p));
    let q = [
        yaw * RAD_TO_DEG,
        t1 * RAD_TO_DEG,
        (t2p - phi) * RAD_TO_DEG,
        0.0,
    ];
    if q[ELBOW] > -5.0 {
        return Err("too close to straight (singular)");
    }
    for j in 0..GRIP {
        if q[j] < JMIN[j] || q[j] > JMAX[j] {
            return Err(match j {
                YAW => "yaw limit",
                SHOULDER => "shoulder limit",
                _ => "elbow limit",
            });
        }
    }
    if q[ELBOW] < elbow_min_for(q[SHOULDER]) {
        return Err("would hit the desk or base");
    }
    Ok(q)
}

// ---- Calibration ----

#[derive(Clone, Copy, Debug)]
pub struct Cal {
    pub us_center: [f32; N],
    pub us_per_deg: [f32; N],
    pub dir_sign: [i8; N],
    pub adc_center_mv: [f32; N],
    /// Signed mV/deg after 10k/10k divider. `0.0` = pot feedback not calibrated/wired.
    pub adc_mv_per_deg: [f32; N],
    pub park_pose: [f32; N],
}

impl Default for Cal {
    fn default() -> Self {
        Self::new()
    }
}

impl Cal {
    pub const fn new() -> Self {
        Self {
            us_center: [1500.0; N],
            us_per_deg: [11.1; N],
            dir_sign: [-1, 1, 1, 1],
            adc_center_mv: [1250.0; N],
            adc_mv_per_deg: [0.0; N],
            park_pose: HOME_JOINT,
        }
    }

    pub fn joint_to_us(&self, j: usize, angle: f32) -> f32 {
        let us = self.us_center[j]
            + (self.dir_sign[j] as f32) * (angle - HOME_JOINT[j]) * self.us_per_deg[j];
        clampf(us, 450.0, 2550.0)
    }

    pub fn us_to_joint(&self, j: usize, us: f32) -> f32 {
        HOME_JOINT[j] + (us - self.us_center[j]) / ((self.dir_sign[j] as f32) * self.us_per_deg[j])
    }

    /// Decode a real joint angle from a calibrated ADC1 millivolt reading (after 10k/10k divider).
    /// Returns `None` if pot feedback is uncalibrated or the rail looks disconnected (<50 or >3200 mV).
    pub fn adc_mv_to_joint(&self, j: usize, mv: f32) -> Option<f32> {
        if fabsf(self.adc_mv_per_deg[j]) < 0.05 || !mv.is_finite() || !(50.0..=3200.0).contains(&mv)
        {
            return None;
        }
        Some(HOME_JOINT[j] + (mv - self.adc_center_mv[j]) / self.adc_mv_per_deg[j])
    }
}

// ---- Motion controller & command handler ----

#[derive(Clone, Copy, Default)]
pub struct Frame {
    pub t_ms: u32,
    pub a: [i16; N], // centidegrees
}

pub struct Arm {
    pub cal: Cal,
    pub pos: [f32; N],
    pub vel: [f32; N],
    pub target: [f32; N],
    pub meas: [f32; N], // NAN when uncalibrated or fault
    pub enabled: [bool; N],
    pub stopped: bool,
    pub stopping: bool,
    pub bench_mode: bool,
    pub bench_us: [f32; N],
    pub last_cmd_ms: u64,
    pub last_error: &'static str,
    pending: [f32; N],
    has_pending: bool,
    rec: [Frame; MAX_FRAMES],
    pub rec_len: usize,
    rec_start_ms: u64,
    pub recording: bool,
    pub play_idx: Option<usize>,
    play_start_ms: u64,
}

impl Default for Arm {
    fn default() -> Self {
        Self::new(Cal::new())
    }
}

impl Arm {
    pub const fn new(cal: Cal) -> Self {
        Self {
            pos: cal.park_pose,
            vel: [0.0; N],
            target: cal.park_pose,
            meas: [f32::NAN; N],
            enabled: [false; N],
            stopped: false,
            stopping: false,
            bench_mode: false,
            bench_us: [0.0; N],
            last_cmd_ms: 0,
            last_error: "",
            pending: [0.0; N],
            has_pending: false,
            rec: [Frame {
                t_ms: 0,
                a: [0; N],
            }; MAX_FRAMES],
            rec_len: 0,
            rec_start_ms: 0,
            recording: false,
            play_idx: None,
            play_start_ms: 0,
            cal,
        }
    }

    /// Initialize startup pose from live ADC millivolts (zero-jump boot from any physical pose).
    /// Uncalibrated joints stay at `cal.park_pose`. Returns `true` if any joint booted from ADC.
    pub fn init_from_adc(&mut self, adc_mv: [f32; N]) -> bool {
        let mut any = false;
        self.pos = self.cal.park_pose;
        self.vel = [0.0; N];
        for j in 0..N {
            if let Some(a) = self.cal.adc_mv_to_joint(j, adc_mv[j]) {
                self.meas[j] = a;
                self.pos[j] = clampf(a, JMIN[j], JMAX[j]);
                any = true;
            } else {
                self.meas[j] = f32::NAN;
            }
        }
        limit_pose(&mut self.pos);
        self.target = self.pos;
        any
    }

    /// Update live measured joint angles from fresh ADC1 millivolt readings.
    pub fn update_adc(&mut self, adc_mv: [f32; N]) {
        for j in 0..N {
            self.meas[j] = self.cal.adc_mv_to_joint(j, adc_mv[j]).unwrap_or(f32::NAN);
        }
    }

    /// Current pulse width (µs) to write to each joint's LEDC channel (`0.0` = off/limp).
    pub fn output_us(&self) -> [f32; N] {
        let mut out = [0.0; N];
        for j in 0..N {
            out[j] = if self.bench_mode {
                self.bench_us[j]
            } else if !self.enabled[j] {
                0.0
            } else {
                self.cal.joint_to_us(j, self.pos[j])
            };
        }
        out
    }

    pub fn set_target(&mut self, p: [f32; N]) {
        let mut t = [0.0; N];
        for j in 0..N {
            t[j] = if p[j].is_finite() { p[j] } else { self.pos[j] };
        }
        limit_pose(&mut t);
        self.has_pending = false;
        self.stopping = false;
        self.target = t;
        if t[SHOULDER] < self.pos[SHOULDER] && self.pos[ELBOW] < elbow_min_for(t[SHOULDER]) {
            self.pending = t;
            self.target[SHOULDER] = self.pos[SHOULDER];
            self.has_pending = true;
        } else if t[SHOULDER] > self.pos[SHOULDER]
            && t[ELBOW] < elbow_min_for(self.pos[SHOULDER])
        {
            self.pending = t;
            self.target[ELBOW] = fmaxf(self.pos[ELBOW], elbow_min_for(self.pos[SHOULDER]));
            self.has_pending = true;
        }
        self.stopped = false;
    }

    pub fn at_target(&self) -> bool {
        for j in 0..N {
            if fabsf(self.target[j] - self.pos[j]) > 0.05 || self.vel[j] != 0.0 {
                return false;
            }
        }
        true
    }

    /// Brake smoothly at 3× AMAX, stay latched stopped, and never reverse a stationary elbow upward.
    pub fn stop_now(&mut self) {
        self.has_pending = false;
        self.stopping = true;
        for j in 0..N {
            let a = 3.0 * AMAX[j];
            let dist = (self.vel[j] * self.vel[j]) / (2.0 * a) + fabsf(self.vel[j]) * DT_S / 2.0;
            let raw = self.pos[j] + if self.vel[j] >= 0.0 { dist } else { -dist };
            self.target[j] = clampf(raw, JMIN[j], JMAX[j]);
        }
        if self.target[ELBOW] < elbow_min_for(self.target[SHOULDER]) {
            if self.target[SHOULDER] < self.pos[SHOULDER] {
                self.target[SHOULDER] = self.pos[SHOULDER];
                self.vel[SHOULDER] = 0.0;
            }
            let em = elbow_min_for(self.target[SHOULDER]);
            if self.target[ELBOW] < em {
                self.target[ELBOW] = em;
            }
        }
        self.play_idx = None;
        self.stopped = true;
    }

    pub fn start_recording(&mut self, now_ms: u64) {
        self.last_cmd_ms = now_ms;
        self.recording = true;
        self.rec_len = 0;
        self.rec_start_ms = now_ms;
    }

    pub fn stop_recording(&mut self, now_ms: u64) {
        self.last_cmd_ms = now_ms;
        self.recording = false;
    }

    pub fn start_playback(&mut self, now_ms: u64) {
        self.last_cmd_ms = now_ms;
        if self.rec_len > 0 {
            self.recording = false;
            self.play_idx = Some(0);
            self.play_start_ms = now_ms;
            self.stopped = false;
        }
    }

    /// One 50 Hz control tick: playback, idle auto-park, trapezoidal motion, recording.
    pub fn tick(&mut self, now_ms: u64, dt: f32) {
        if !self.bench_mode {
            if let Some(mut idx) = self.play_idx {
                let t = now_ms.saturating_sub(self.play_start_ms) as u32;
                while idx + 1 < self.rec_len && self.rec[idx + 1].t_ms <= t {
                    idx += 1;
                }
                let mut p = [0.0; N];
                for j in 0..N {
                    p[j] = self.rec[idx].a[j] as f32 / 100.0;
                }
                self.set_target(p);
                self.play_idx = if idx + 1 >= self.rec_len {
                    None
                } else {
                    Some(idx)
                };
            }

            if IDLE_PARK_MS > 0
                && !self.stopped
                && self.play_idx.is_none()
                && !self.recording
                && now_ms.saturating_sub(self.last_cmd_ms) > IDLE_PARK_MS
            {
                let mut at_park = true;
                for j in 0..N {
                    if fabsf(self.target[j] - self.cal.park_pose[j]) > 0.5 {
                        at_park = false;
                    }
                }
                if !at_park {
                    self.set_target(self.cal.park_pose);
                }
                self.last_cmd_ms = now_ms;
            }

            self.step_motion(dt);
        }

        if self.recording {
            if self.rec_len >= MAX_FRAMES {
                self.recording = false;
            } else {
                let mut a = [0i16; N];
                for j in 0..N {
                    a[j] = roundf(self.pos[j] * 100.0) as i16;
                }
                self.rec[self.rec_len] = Frame {
                    t_ms: now_ms.saturating_sub(self.rec_start_ms) as u32,
                    a,
                };
                self.rec_len += 1;
            }
        }
    }

    fn step_motion(&mut self, dt: f32) {
        let mut nxt = [0.0; N];
        for j in 0..N {
            let d = self.target[j] - self.pos[j];
            let acc = if self.stopping {
                3.0 * AMAX[j]
            } else {
                AMAX[j]
            };
            let h = acc * dt / 2.0;
            let v_stop = -h + sqrtf(h * h + 2.0 * acc * fabsf(d));
            let v_des = if d >= 0.0 { 1.0 } else { -1.0 } * fminf(VMAX[j], v_stop);
            let dv = clampf(v_des - self.vel[j], -acc * dt, acc * dt);
            self.vel[j] += dv;
            nxt[j] = self.pos[j] + self.vel[j] * dt;
            if fabsf(self.target[j] - nxt[j]) < 0.05 && fabsf(self.vel[j]) < AMAX[j] * dt {
                nxt[j] = self.target[j];
                self.vel[j] = 0.0;
            }
            nxt[j] = clampf(nxt[j], JMIN[j], JMAX[j]);
        }
        if nxt[ELBOW] < elbow_min_for(nxt[SHOULDER]) {
            if self.pos[ELBOW] < elbow_min_for(nxt[SHOULDER]) {
                nxt[SHOULDER] = self.pos[SHOULDER];
                self.vel[SHOULDER] = 0.0;
            }
            let em = elbow_min_for(nxt[SHOULDER]);
            if nxt[ELBOW] < em {
                nxt[ELBOW] = em;
            }
        }
        for j in 0..N {
            self.vel[j] = (nxt[j] - self.pos[j]) / dt;
            self.pos[j] = nxt[j];
        }
        if self.has_pending && self.at_target() {
            self.has_pending = false;
            self.target = self.pending;
        }
    }

    /// Handle a text command (`J`, `P`, `S`, `H`, `K`, `C`, `A`, `B`, `U`).
    pub fn handle_command(&mut self, line: &str, now_ms: u64) -> &'static str {
        self.last_cmd_ms = now_ms;
        let line = line.trim();
        let Some(cmd) = line.bytes().next() else {
            return "error: empty";
        };
        let mut v = [0.0f32; 5];
        let mut nv = 0usize;
        if line.len() > 2 && line.as_bytes()[1] == b',' {
            for tok in line[2..].split(',') {
                if nv >= v.len() {
                    break;
                }
                match tok.trim().parse::<f32>() {
                    Ok(x) if x.is_finite() => {
                        v[nv] = x;
                        nv += 1;
                    }
                    _ => return "error: bad number",
                }
            }
        }
        if matches!(cmd, b'J' | b'P' | b'H') && self.bench_mode {
            return "error: bench mode is on (B,0 to leave)";
        }
        match cmd {
            b'J' if nv >= 4 => {
                self.set_target([v[0], v[1], v[2], v[3]]);
                self.last_error = "";
                "ok"
            }
            b'P' if nv >= 4 => match ik(v[0], v[1], v[2]) {
                Ok(mut q) => {
                    q[GRIP] = v[3];
                    self.set_target(q);
                    self.last_error = "";
                    "ok"
                }
                Err(e) => {
                    self.last_error = e;
                    e
                }
            },
            b'S' => {
                self.stop_now();
                "stopped"
            }
            b'H' => {
                self.set_target(self.cal.park_pose);
                "parking"
            }
            b'K' => {
                self.cal.park_pose = self.pos;
                "park pose saved"
            }
            b'C' if nv >= 4 => {
                let j = v[0] as i32;
                if !(0..N as i32).contains(&j) {
                    return "error: joint";
                }
                if !(800.0..=2200.0).contains(&v[1]) || !(5.0..=20.0).contains(&v[2]) {
                    return "error: center 800-2200 us, us_per_deg 5-20";
                }
                let j = j as usize;
                self.cal.us_center[j] = v[1];
                self.cal.us_per_deg[j] = v[2];
                self.cal.dir_sign[j] = if v[3] < 0.0 { -1 } else { 1 };
                "calibration saved"
            }
            b'A' if nv >= 3 => {
                let j = v[0] as i32;
                if !(0..N as i32).contains(&j) {
                    return "error: joint";
                }
                if !(100.0..=3000.0).contains(&v[1]) || fabsf(v[2]) > 50.0 {
                    return "error: center 100-3000 mV, |mv_per_deg| <= 50";
                }
                let j = j as usize;
                self.cal.adc_center_mv[j] = v[1];
                self.cal.adc_mv_per_deg[j] = v[2];
                "adc calibration saved"
            }
            b'B' if nv >= 1 => {
                self.bench_mode = v[0] != 0.0;
                if self.bench_mode {
                    self.bench_us = [0.0; N];
                    "bench mode ON: only U commands move servos"
                } else {
                    "bench mode off"
                }
            }
            b'U' if nv >= 2 => {
                if !self.bench_mode {
                    return "error: U needs bench mode (B,1); remove horns first";
                }
                let j = v[0] as i32;
                if !(0..N as i32).contains(&j) || !(400.0..=2600.0).contains(&v[1]) {
                    return "error: joint 0-3, 400-2600 us";
                }
                self.bench_us[j as usize] = v[1];
                "ok"
            }
            _ => "error: unknown command",
        }
    }

    /// Format JSON `/state` payload into `out`. Returns bytes written.
    pub fn state_json(&self, out: &mut [u8]) -> usize {
        let (x, y, z) = fk(&self.pos);
        let mut w = SliceBuf { out, n: 0 };
        let res = (|| -> core::fmt::Result {
            write!(
                w,
                "{{\"pos\":[{:.2},{:.2},{:.2},{:.2}],\"meas\":[",
                self.pos[0], self.pos[1], self.pos[2], self.pos[3]
            )?;
            for j in 0..N {
                if j > 0 {
                    w.write_str(",")?;
                }
                if self.meas[j].is_finite() {
                    write!(w, "{:.1}", self.meas[j])?;
                } else {
                    w.write_str("null")?;
                }
            }
            write!(
                w,
                "],\"target\":[{:.1},{:.1},{:.1},{:.1}],\"pad\":[{:.1},{:.1},{:.1}],\"stopped\":{},\"rec\":{},\"frames\":{},\"moving\":{},\"err\":\"{}\"}}",
                self.target[0],
                self.target[1],
                self.target[2],
                self.target[3],
                x,
                y,
                z,
                self.stopped as u8,
                self.recording as u8,
                self.rec_len,
                self.play_idx.is_some() as u8,
                self.last_error
            )
        })();
        if res.is_ok() { w.n } else { 0 }
    }
}

struct SliceBuf<'a> {
    out: &'a mut [u8],
    n: usize,
}

impl Write for SliceBuf<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.n + s.len();
        if end > self.out.len() {
            return Err(core::fmt::Error);
        }
        self.out[self.n..end].copy_from_slice(s.as_bytes());
        self.n = end;
        Ok(())
    }
}

// ---- Embedded Web UI ----

pub const WEB_UI_HTML: &str = r#"<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot arm v0.5</title><style>body{font-family:sans-serif;max-width:440px;margin:auto;padding:12px}
label{display:block;margin-top:12px}input[type=range]{width:100%}button{margin:6px 4px 0 0;padding:10px 14px}
#stop{background:#c62828;color:#fff;font-weight:bold;width:100%;padding:16px;font-size:18px}</style></head><body>
<h2>Robot arm v0.5</h2><button id="stop" onclick="cmd('S')">STOP</button><div id="s"></div>
<button onclick="cmd('H')">Park</button><button onclick="cmd('K')">Save park</button>
<button onclick="fetch('/rec?on=1')">Record</button><button onclick="fetch('/rec?on=0')">Stop rec</button><button onclick="fetch('/play')">Play</button>
<h3>Move pads to (mm)</h3><input id="x" size=4 value=145> <input id="y" size=4 value=0> <input id="z" size=4 value=40>
<button onclick="cmd('P,'+x.value+','+y.value+','+z.value+','+r3.value)">Go</button><p id="st"></p>
<script>
const N=["yaw","shoulder","elbow","gripper"],MIN=[-90,0,-140,0],MAX=[90,180,0,35];let h="",busy=false;
N.forEach((n,j)=>{h+=`<label>${n}: <span id="v${j}"></span>&deg; <small id="m${j}"></small><input type="range" min="${MIN[j]}" max="${MAX[j]}" step="1" id="r${j}" oninput="mv()" onchange="mv(true)"></label>`});
s.innerHTML=h;
function cmd(c){return fetch('/cmd?c='+encodeURIComponent(c)).then(r=>r.text()).then(t=>st.textContent=t)}
function mv(force){if(busy&&!force)return;busy=true;cmd('J,'+[0,1,2,3].map(j=>document.getElementById('r'+j).value).join(',')).finally(()=>busy=false)}
let first=true;setInterval(async()=>{const d=await(await fetch('/state')).json();
 d.pos.forEach((a,j)=>{document.getElementById('v'+j).textContent=a.toFixed(1);
  document.getElementById('m'+j).textContent=d.meas[j]!==null?`(real ${d.meas[j].toFixed(1)}°)`:'';
  if(first||d.moving)document.getElementById('r'+j).value=d.target[j]});first=false;
 st.textContent=(d.stopped?'STOPPED ':'')+(d.rec?'recording '+d.frames+' ':'')+'pads: '+d.pad.map(v=>v.toFixed(0)).join(', ')+' mm'+(d.err?' | '+d.err:'')},300);
</script></body></html>"#;

/// Decode percent-encoded query param `c=` from an HTTP request line (e.g. `GET /cmd?c=J%2C0%2C90%2C-90%2C0 HTTP/1.1`).
pub fn decode_query_param<'a>(path: &str, key: &str, out: &'a mut [u8]) -> Option<&'a str> {
    let (_, query) = path.split_once('?')?;
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=')
            && k == key
        {
            let b = v.as_bytes();
            let (mut i, mut n) = (0, 0);
            while i < b.len() && n < out.len() {
                if b[i] == b'%' && i + 2 < b.len() {
                    let hi = hex_val(b[i + 1])?;
                    let lo = hex_val(b[i + 2])?;
                    out[n] = (hi << 4) | lo;
                    i += 3;
                } else if b[i] == b'+' {
                    out[n] = b' ';
                    i += 1;
                } else {
                    out[n] = b[i];
                    i += 1;
                }
                n += 1;
            }
            return core::str::from_utf8(&out[..n]).ok();
        }
    }
    None
}

fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

// ---- QWP Telemetry (QuestDB over WebSocket) ----

pub const HEALTH_COLUMNS: [&str; 14] = [
    "dropped",
    "tx_bytes",
    "encode_us",
    "rssi_dbm",
    "wifi_channel",
    "heap_free",
    "wifi_disconnects",
    "qwp_reconnects",
    "ring_len",
    "qwp_acks",
    "qwp_rejected",
    "qwp_last_error",
    "uptime_s",
    "reset_reason",
];

#[derive(Clone, Copy)]
pub enum Rec {
    /// 50 Hz snapshot of commanded, real pot-wiper measured, and target joint angles (degrees).
    Joints {
        t_us: i64,
        pos: [f32; N],
        meas: [f32; N],
        target: [f32; N],
        stopped: bool,
    },
    /// 1 Hz board & Wi-Fi/QWP health into the shared `health` table.
    Health {
        t_us: i64,
        ap_bssid: u64,
        values: [i32; HEALTH_COLUMNS.len()],
    },
}

/// Encodes records into QuestDB QWP table blocks: `arm_joints` and `health`.
pub fn encode(e: &mut qwp::Encoder<'_>, recs: &[Rec]) -> Result<(), qwp::Full> {
    use qwp::{BYTE, FLOAT, LONG, SYMBOL};

    let joints = || {
        recs.iter().filter_map(|r| match r {
            Rec::Joints {
                t_us,
                pos,
                meas,
                target,
                stopped,
            } => Some((*t_us, pos, meas, target, *stopped)),
            _ => None,
        })
    };
    let rows = joints().count();
    if rows > 0 {
        e.table(
            "arm_joints",
            rows,
            &[
                ("device", SYMBOL),
                ("cmd_yaw", FLOAT),
                ("cmd_sh", FLOAT),
                ("cmd_el", FLOAT),
                ("cmd_grip", FLOAT),
                ("real_yaw", FLOAT),
                ("real_sh", FLOAT),
                ("real_el", FLOAT),
                ("real_grip", FLOAT),
                ("tgt_yaw", FLOAT),
                ("tgt_sh", FLOAT),
                ("tgt_el", FLOAT),
                ("tgt_grip", FLOAT),
                ("stopped", BYTE),
            ],
        )?;
        e.symbols(joints().map(|_| 0))?;
        for j in 0..N {
            e.f32s(joints().map(|(_, p, ..)| p[j]))?;
        }
        for j in 0..N {
            e.f32s(joints().map(|(_, _, m, ..)| m[j]))?;
        }
        for j in 0..N {
            e.f32s(joints().map(|(_, _, _, t, _)| t[j]))?;
        }
        e.i8s(joints().map(|(.., s)| s as i8))?;
        e.timestamps(joints().map(|(t, ..)| t))?;
    }

    let health = || {
        recs.iter().filter_map(|r| match r {
            Rec::Health {
                t_us,
                ap_bssid,
                values,
            } => Some((*t_us, *ap_bssid, values)),
            _ => None,
        })
    };
    let rows = health().count();
    if rows > 0 {
        let mut cols = [("ap_bssid", LONG); 2 + HEALTH_COLUMNS.len()];
        cols[0] = ("device", SYMBOL);
        for (c, name) in cols[2..].iter_mut().zip(HEALTH_COLUMNS) {
            *c = (name, LONG);
        }
        e.table("health", rows, &cols)?;
        e.symbols(health().map(|_| 0))?;
        e.i64s(health().map(|(_, bssid, _)| bssid as i64))?;
        for c in 0..HEALTH_COLUMNS.len() {
            e.i64s(health().map(|(_, _, v)| v[c] as i64))?;
        }
        e.timestamps(health().map(|(t, ..)| t))?;
    }
    Ok(())
}

// ---- Host tests ----

#[cfg(test)]
mod tests {
    use super::*;

    fn invariants(arm: &Arm) -> bool {
        for j in 0..N {
            if arm.pos[j] < JMIN[j] - 1e-3 || arm.pos[j] > JMAX[j] + 1e-3 {
                return false;
            }
        }
        arm.pos[ELBOW] >= elbow_min_for(arm.pos[SHOULDER]) - 1e-3
    }

    fn run_for(arm: &mut Arm, now: &mut u64, ms: u64) {
        let end = *now + ms;
        while *now < end {
            *now += FRAME_MS;
            arm.tick(*now, DT_S);
        }
    }

    #[test]
    fn pulse_and_duty_mapping() {
        let c = Cal::new();
        assert!((c.joint_to_us(SHOULDER, 180.0) - (1500.0 + 90.0 * 11.1)).abs() < 0.5);
        assert!((c.joint_to_us(ELBOW, -140.0) - (1500.0 - 50.0 * 11.1)).abs() < 0.5);
        assert!(c.joint_to_us(YAW, 10.0) < 1500.0, "yaw has opposite sign");
        assert!((c.us_to_joint(ELBOW, c.joint_to_us(ELBOW, -123.4)) + 123.4).abs() < 1e-3);
        assert_eq!(us_to_duty(0.0), 0);
        // 1500 us out of 20000 us * 16384 = 1228.8 -> 1229
        assert_eq!(us_to_duty(1500.0), 1229);
    }

    #[test]
    fn joint_and_coupled_limits_on_targets() {
        let mut arm = Arm::default();
        arm.handle_command("J,0,90,-160,50", 0);
        assert!((arm.target[ELBOW] + 140.0).abs() < 1e-3);
        assert!((arm.target[GRIP] - 35.0).abs() < 1e-3);

        arm.handle_command("J,0,0,-140,0", 0);
        assert!((arm.target[ELBOW] + 40.0).abs() < 1e-3);

        arm.handle_command("J,0,42,-130,0", 0);
        assert!((arm.target[ELBOW] + 110.0).abs() < 1e-3);
    }

    #[test]
    fn coupled_limit_and_speed_hold_along_full_path() {
        let mut arm = Arm::default();
        let mut t = 0u64;
        arm.handle_command("J,0,90,-140,0", t);
        run_for(&mut arm, &mut t, 4000);
        assert!((arm.pos[SHOULDER] - 90.0).abs() < 0.01);
        assert!((arm.pos[ELBOW] + 140.0).abs() < 0.01);

        arm.handle_command("J,0,0,-40,0", t);
        let mut prev = arm.pos;
        let mut max_v = [0.0f32; N];
        for _ in 0..250 {
            t += FRAME_MS;
            arm.tick(t, DT_S);
            assert!(invariants(&arm));
            for j in 0..N {
                let v = (arm.pos[j] - prev[j]).abs() / DT_S;
                if v > max_v[j] {
                    max_v[j] = v;
                }
                prev[j] = arm.pos[j];
            }
        }
        assert!(arm.pos[SHOULDER].abs() < 0.01 && (arm.pos[ELBOW] + 40.0).abs() < 0.01);
        for j in 0..N {
            assert!(max_v[j] <= VMAX[j] * 1.02 + 0.01);
        }
    }

    #[test]
    fn fuzz_random_commands_never_break_invariants() {
        let mut arm = Arm::default();
        let mut t = 0u64;
        let mut s = 0x1234_5678u32;
        let mut next_f = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s as f32) / (u32::MAX as f32)
        };
        for _ in 0..400 {
            let cmd = [
                -120.0 + 240.0 * next_f(),
                -20.0 + 220.0 * next_f(),
                -180.0 + 200.0 * next_f(),
                -10.0 + 60.0 * next_f(),
            ];
            arm.set_target(cmd);
            let steps = 5 + (next_f() * 100.0) as usize;
            for _ in 0..steps {
                let prev = arm.pos;
                t += FRAME_MS;
                arm.tick(t, DT_S);
                assert!(invariants(&arm), "broken invariant: {:?}", arm.pos);
                for j in 0..N {
                    let v = (arm.pos[j] - prev[j]).abs() / DT_S;
                    assert!(v <= VMAX[j] * 1.02 + 0.01, "speed violation on joint {j}: {v}");
                }
            }
        }
    }

    #[test]
    fn ik_round_trip_and_workspace_reach() {
        let mut s = 0xDEAD_BEEFu32;
        let mut next_f = || {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s as f32) / (u32::MAX as f32)
        };
        let mut solved = 0;
        for _ in 0..10_000 {
            let x = -230.0 + 460.0 * next_f();
            let y = -230.0 + 460.0 * next_f();
            let z = -20.0 + 280.0 * next_f();
            if let Ok(q) = ik(x, y, z) {
                let (fx, fy, fz) = fk(&q);
                let err = sqrtf((fx - x).powi(2) + (fy - y).powi(2) + (fz - z).powi(2));
                assert!(err < 0.05, "IK round-trip err {err}");
                assert!(q[ELBOW] >= elbow_min_for(q[SHOULDER]));
                assert!(fz >= MIN_PAD_Z - 0.01);
                solved += 1;
            }
        }
        assert!(solved > 1500);
        assert!(ik(145.0, 0.0, 5.0).is_err());
        assert!(ik(50.0, 0.0, 60.0).is_err());
        assert!(ik(260.0, 0.0, 90.0).is_err());
        assert!(ik(145.0, 0.0, 40.0).is_ok());

        let reach = |z: f32| {
            let (mut lo, mut hi) = (1e9f32, 0.0f32);
            let mut r = 60.0;
            while r <= 230.0 {
                if ik(r, 0.0, z).is_ok() {
                    lo = lo.min(r);
                    hi = hi.max(r);
                }
                r += 0.5;
            }
            (lo, hi)
        };
        let (r25_lo, r25_hi) = reach(25.0);
        assert!(r25_lo < 120.0 && r25_hi > 185.0, "z=25: {r25_lo}..{r25_hi}");
        let (r40_lo, r40_hi) = reach(40.0);
        assert!(r40_lo < 100.0 && r40_hi > 195.0, "z=40: {r40_lo}..{r40_hi}");
    }

    #[test]
    fn stop_brakes_latches_and_never_reverses_elbow() {
        let mut arm = Arm::default();
        let mut t = 0u64;
        arm.handle_command("J,60,120,-60,30", t);
        run_for(&mut arm, &mut t, 200);
        assert_eq!(arm.handle_command("S", t), "stopped");
        let snap = arm.pos;
        run_for(&mut arm, &mut t, 1000);
        for j in 0..N {
            assert!((arm.pos[j] - snap[j]).abs() <= 5.0);
        }
        assert!(arm.stopped);

        // STOP latches across idle timeout (no auto-park while stopped)
        let latched = arm.pos;
        run_for(&mut arm, &mut t, 150_000);
        for j in 0..N {
            assert!((arm.pos[j] - latched[j]).abs() < 0.01);
        }

        // STOP near coupled limit never nudges a stationary elbow upward
        arm.handle_command("J,0,35,-100,0", t);
        run_for(&mut arm, &mut t, 4000);
        arm.pos[SHOULDER] = 30.2;
        arm.pos[ELBOW] = -100.0;
        arm.vel[SHOULDER] = -90.0;
        arm.vel[ELBOW] = 0.0;
        arm.handle_command("S", t);
        let el_before = arm.pos[ELBOW];
        for _ in 0..50 {
            t += FRAME_MS;
            arm.tick(t, DT_S);
            assert!(invariants(&arm));
        }
        assert!((arm.pos[ELBOW] - el_before).abs() < 0.05);
    }

    #[test]
    fn adc_pot_feedback_and_zero_jump_boot() {
        let mut arm = Arm::default();
        for j in 0..N {
            assert_eq!(
                arm.handle_command(&format!("A,{j},1250,10.0"), 0),
                "adc calibration saved"
            );
        }
        let phys = [25.0, 65.0, -70.0, 15.0];
        let mv = [
            1250.0 + (phys[0] - HOME_JOINT[0]) * 10.0,
            1250.0 + (phys[1] - HOME_JOINT[1]) * 10.0,
            1250.0 + (phys[2] - HOME_JOINT[2]) * 10.0,
            1250.0 + (phys[3] - HOME_JOINT[3]) * 10.0,
        ];
        assert!(arm.init_from_adc(mv));
        for j in 0..N {
            assert!((arm.pos[j] - phys[j]).abs() < 0.1);
            assert!((arm.meas[j] - phys[j]).abs() < 0.1);
        }
        // Disconnected ADC (0 mV) returns NAN safely
        arm.update_adc([0.0, mv[1], mv[2], mv[3]]);
        assert!(arm.meas[YAW].is_nan());
    }

    #[test]
    fn record_play_idle_park_and_bench_mode() {
        let mut arm = Arm::default();
        let mut t = 0u64;
        arm.enabled = [true; N];
        arm.start_recording(t);
        arm.handle_command("J,30,100,-80,20", t);
        run_for(&mut arm, &mut t, 3000);
        arm.stop_recording(t);
        assert!(arm.rec_len > 140 && arm.rec_len <= 155);

        arm.handle_command("J,0,90,-90,0", t);
        run_for(&mut arm, &mut t, 4000);
        arm.start_playback(t);
        run_for(&mut arm, &mut t, 3500);
        assert!((arm.pos[YAW] - 30.0).abs() < 0.2 && (arm.pos[GRIP] - 20.0).abs() < 0.2);

        // Idle auto-park after 2 min
        run_for(&mut arm, &mut t, 130_000);
        assert!((arm.pos[YAW] - arm.cal.park_pose[YAW]).abs() < 0.1);

        // Bench mode
        assert!(arm.handle_command("U,1,2400", t).starts_with("error"));
        arm.handle_command("B,1", t);
        assert!(arm.handle_command("J,0,90,-90,0", t).starts_with("error"));
        assert_eq!(arm.handle_command("U,1,2400", t), "ok");
        assert!((arm.output_us()[1] - 2400.0).abs() < 1.0);
        arm.handle_command("B,0", t);
        assert!((arm.output_us()[1] - arm.cal.joint_to_us(1, arm.pos[1])).abs() < 1.0);
        assert!(arm.handle_command("J,nan,90,-90,0", t).starts_with("error"));
        assert!(arm.handle_command("A,1,50,10", t).starts_with("error"));
    }

    #[test]
    fn qwp_encodes_joints_and_health_tables() {
        let mut buf = [0u8; 4096];
        let mut enc = qwp::Encoder::with_symbols(&mut buf, 0, &SYMBOLS).unwrap();
        let recs = [
            Rec::Joints {
                t_us: 1_700_000_000_000_000,
                pos: [10.0, 90.0, -90.0, 5.0],
                meas: [9.8, 89.2, -90.5, f32::NAN],
                target: [10.0, 90.0, -90.0, 5.0],
                stopped: false,
            },
            Rec::Health {
                t_us: 1_700_000_001_000_000,
                ap_bssid: 0x1122_3344_5566,
                values: [0; HEALTH_COLUMNS.len()],
            },
        ];
        encode(&mut enc, &recs).unwrap();
        let len = enc.finish();
        assert!(len > 64);
        assert_eq!(&buf[..4], b"QWP1");
    }

    #[test]
    fn query_param_decodes_commas() {
        let mut out = [0u8; 64];
        let c = decode_query_param("/cmd?c=J%2C10%2C90%2C-90%2C5", "c", &mut out);
        assert_eq!(c, Some("J,10,90,-90,5"));
    }
}
