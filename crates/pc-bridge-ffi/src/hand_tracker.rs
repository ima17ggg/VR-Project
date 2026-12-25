use crate::kabsch::{
    quat_mul, quat_rotate_vec, triangulate_stereo_rays, KabschCalibrator, RigidTransform3D,
};
use crate::one_euro::{quat_normalize, OneEuroQuat, OneEuroScalar, OneEuroVec3};
use crate::ControllerStateC;
use joycon_tracker::HandSnapshot;
use std::collections::VecDeque;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use vr_protocol::{
    HandTrackingPacket, HeadPose6DoF, SingleHandState, HAND_BTN_PRIMARY, HAND_BTN_SECONDARY,
    HAND_BTN_STICK_CLICK, HAND_BTN_SYSTEM, HAND_FLAG_LEFT_TRACKED, HAND_FLAG_RIGHT_TRACKED,
    HAND_SOURCE_PC_WEBCAM,
};

#[derive(Clone, Copy)]
struct TimedHeadPose {
    at: Instant,
    pose: HeadPose6DoF,
}

#[derive(Clone, Copy)]
struct TimedHandSample {
    state: SingleHandState,
    /// Pose del casco sincronizada en el instante de captura (para muestras locales al iPhone).
    capture_head: HeadPose6DoF,
    arrival_at: Option<Instant>,
    sender_ts_us: u64,
    currently_tracked: bool,
    seq: u64,
}

impl Default for TimedHandSample {
    fn default() -> Self {
        Self {
            state: SingleHandState::default(),
            capture_head: HeadPose6DoF::default(),
            arrival_at: None,
            sender_ts_us: 0,
            currently_tracked: false,
            seq: 0,
        }
    }
}

struct HandFilterBank {
    pos: OneEuroVec3,
    rot: OneEuroQuat,
    curls: [[OneEuroScalar; 3]; 5],
    splays: [OneEuroScalar; 5],
    last_filtered_seq: u64,
    last_filter_at: Option<Instant>,
    last_source_tag: u8,
    last_sender_ts_us: u64,
}

impl HandFilterBank {
    fn new() -> Self {
        Self {
            // 1€ Filter calibrado para VR: min_cutoff firme para láser de menús, beta ágil en movimientos rápidos
            pos: OneEuroVec3::new(1.35, 22.0, 1.0),
            rot: OneEuroQuat::new(1.60, 1.75, 1.0),
            curls: [[OneEuroScalar::new(2.2, 7.5, 1.0); 3]; 5],
            splays: [OneEuroScalar::new(2.0, 6.0, 1.0); 5],
            last_filtered_seq: 0,
            last_filter_at: None,
            last_source_tag: 255,
            last_sender_ts_us: 0,
        }
    }

    fn reset(&mut self) {
        self.pos.reset();
        self.rot.reset();
        for f in 0..5 {
            self.splays[f].reset();
            for j in 0..3 {
                self.curls[f][j].reset();
            }
        }
        self.last_filtered_seq = 0;
        self.last_filter_at = None;
        self.last_source_tag = 255;
        self.last_sender_ts_us = 0;
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_measurement(
        &mut self,
        now: Instant,
        seq: u64,
        source_tag: u8,
        sender_ts_us: u64,
        raw_pos: [f64; 3],
        raw_rot: [f64; 4],
        raw_curls: &[[f32; 3]; 5],
        raw_splays: &[f32; 5],
    ) {
        if seq == self.last_filtered_seq && self.pos.is_initialized() {
            return;
        }
        // Usa el dt monotónico exacto de captura del sensor (inmune a jitter de Wi-Fi/UDP) cuando
        // proviene de la misma cámara; si cambia de fuente, cae al reloj monotónico local.
        let dt_wall = self
            .last_filter_at
            .map(|prev| now.saturating_duration_since(prev).as_secs_f64().clamp(0.002, 0.20))
            .unwrap_or(1.0 / 60.0);
        let dt = if source_tag == self.last_source_tag
            && sender_ts_us > self.last_sender_ts_us
            && self.last_sender_ts_us > 0
        {
            let sensor_dt = (sender_ts_us - self.last_sender_ts_us) as f64 * 1e-6;
            if (0.002..=0.25).contains(&sensor_dt) {
                sensor_dt
            } else {
                dt_wall
            }
        } else {
            dt_wall
        };

        self.last_filter_at = Some(now);
        self.last_filtered_seq = seq;
        self.last_source_tag = source_tag;
        self.last_sender_ts_us = sender_ts_us;

        self.pos.filter(raw_pos, dt);
        self.rot.filter(raw_rot, dt);
        for f in 0..5 {
            self.splays[f].filter(raw_splays[f] as f64, dt);
            for j in 0..3 {
                self.curls[f][j].filter(raw_curls[f][j] as f64, dt);
            }
        }
    }

    fn relax_toward_rest(&mut self, now: Instant, rest_pos: [f64; 3], rest_rot: [f64; 4]) {
        let dt = self
            .last_filter_at
            .map(|prev| now.saturating_duration_since(prev).as_secs_f64().clamp(0.002, 0.10))
            .unwrap_or(1.0 / 60.0);
        self.last_filter_at = Some(now);

        self.pos.filter(rest_pos, dt);
        self.rot.filter(rest_rot, dt);
        for f in 0..5 {
            self.splays[f].filter(0.0, dt);
            for j in 0..3 {
                self.curls[f][j].filter(0.12, dt);
            }
        }
    }

    fn current_pose_and_fingers(&self, fallback_pos: [f64; 3]) -> ([f64; 3], [f64; 4], [[f32; 3]; 5], [f32; 5]) {
        let pos = self.pos.value(fallback_pos);
        let rot = self.rot.value();
        let mut curls = [[0.10f32; 3]; 5];
        let mut splays = [0.0f32; 5];
        for f in 0..5 {
            splays[f] = self.splays[f].value(0.0) as f32;
            for j in 0..3 {
                curls[f][j] = self.curls[f][j].value(0.10) as f32;
            }
        }
        (pos, rot, curls, splays)
    }
}

struct HandTrackerInner {
    ever_active: bool,
    seq_counter: u64,
    last_packet_any: Option<Instant>,
    head_history: VecDeque<TimedHeadPose>,
    pc_hands: [TimedHandSample; 2],
    ios_hands: [TimedHandSample; 2],
    filters: [HandFilterBank; 2],
    kabsch: KabschCalibrator,
}

impl HandTrackerInner {
    fn new() -> Self {
        Self {
            ever_active: false,
            seq_counter: 0,
            last_packet_any: None,
            head_history: VecDeque::with_capacity(64),
            pc_hands: [TimedHandSample::default(); 2],
            ios_hands: [TimedHandSample::default(); 2],
            filters: [HandFilterBank::new(), HandFilterBank::new()],
            kabsch: KabschCalibrator::new(),
        }
    }

    fn lookup_head_pose_at(&self, target_time: Instant) -> HeadPose6DoF {
        let mut best: Option<TimedHeadPose> = None;
        let mut best_diff = Duration::from_secs(999);
        for item in &self.head_history {
            let diff = if item.at >= target_time {
                item.at - target_time
            } else {
                target_time - item.at
            };
            if diff <= best_diff {
                best_diff = diff;
                best = Some(*item);
            }
        }
        best.map(|b| b.pose).unwrap_or_default()
    }
}

pub struct OpticalHandTracker {
    inner: Mutex<HandTrackerInner>,
}

impl OpticalHandTracker {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(HandTrackerInner::new()),
        }
    }

    pub fn record_head_pose(&self, pose: HeadPose6DoF) {
        let Ok(mut guard) = self.inner.lock() else {
            return;
        };
        if guard.head_history.len() >= 64 {
            guard.head_history.pop_front();
        }
        guard.head_history.push_back(TimedHeadPose {
            at: Instant::now(),
            pose,
        });
    }

    pub fn reset_calibration(&self) {
        if let Ok(mut guard) = self.inner.lock() {
            guard.kabsch.reset();
            guard.filters[0].reset();
            guard.filters[1].reset();
        }
    }

    pub fn ingest_packet(&self, pkt: HandTrackingPacket) {
        let Ok(mut guard) = self.inner.lock() else {
            return;
        };
        let now = Instant::now();
        guard.ever_active = true;
        guard.last_packet_any = Some(now);

        let tracked_flags = [
            (pkt.flags & HAND_FLAG_LEFT_TRACKED) != 0,
            (pkt.flags & HAND_FLAG_RIGHT_TRACKED) != 0,
        ];

        // El procesamiento de visión en el iPhone tarda ~14 ms tras la captura del frame de ARKit;
        // buscamos la pose del casco de ese instante exacto para no arrastrar las manos al girar la cabeza.
        let capture_head = if pkt.source != HAND_SOURCE_PC_WEBCAM {
            let shutter_time = now.checked_sub(Duration::from_millis(14)).unwrap_or(now);
            guard.lookup_head_pose_at(shutter_time)
        } else {
            guard.lookup_head_pose_at(now)
        };

        for idx in 0..2 {
            guard.seq_counter = guard.seq_counter.wrapping_add(1);
            let seq = guard.seq_counter;

            let slot = if pkt.source == HAND_SOURCE_PC_WEBCAM {
                &mut guard.pc_hands[idx]
            } else {
                &mut guard.ios_hands[idx]
            };

            if tracked_flags[idx] {
                *slot = TimedHandSample {
                    state: pkt.hands[idx],
                    capture_head,
                    arrival_at: Some(now),
                    sender_ts_us: pkt.timestamp_us,
                    currently_tracked: true,
                    seq,
                };
            } else {
                slot.currently_tracked = false;
            }

            // Si ambas vistas (iPhone + Webcam PC) vieron la misma mano con diferencia <= 50 ms,
            // alimentamos el calibrador rígido SE(3) de Kabsch.
            let pc_s = guard.pc_hands[idx];
            let ios_s = guard.ios_hands[idx];
            if pc_s.currently_tracked && ios_s.currently_tracked {
                if let (Some(t_pc), Some(t_ios)) = (pc_s.arrival_at, ios_s.arrival_at) {
                    let sync_gap = if t_pc >= t_ios {
                        t_pc - t_ios
                    } else {
                        t_ios - t_pc
                    };
                    if sync_gap <= Duration::from_millis(50)
                        && pc_s.state.confidence >= 150
                        && ios_s.state.confidence >= 150
                    {
                        let p_pc_cam = [
                            pc_s.state.pos[0] as f64,
                            pc_s.state.pos[1] as f64,
                            pc_s.state.pos[2] as f64,
                        ];
                        let (p_ios_world, _) = ios_sample_to_world(&ios_s);
                        let pair_weight = (pc_s.state.depth_quality as f64)
                            * (ios_s.state.depth_quality as f64)
                            * ((pc_s.state.confidence as f64 / 255.0)
                                * (ios_s.state.confidence as f64 / 255.0));
                        guard.kabsch.add_synchronized_pair(p_pc_cam, p_ios_world, pair_weight);
                    }
                }
            }
        }
    }

    pub fn resolve_controller_state(
        &self,
        hand_idx: usize,
        head_pos: [f64; 3],
        head_rot: [f64; 4],
        jc_snap: HandSnapshot,
        jc_pos: [f64; 3],
    ) -> ControllerStateC {
        if hand_idx >= 2 {
            return ControllerStateC::default();
        }
        let Ok(mut guard) = self.inner.lock() else {
            return ControllerStateC::default();
        };

        let now = Instant::now();
        let is_right = hand_idx == 1;
        let side = if is_right { 1.0 } else { -1.0 };

        let optical_session_alive = guard.ever_active
            && guard
                .last_packet_any
                .map(|t| now.saturating_duration_since(t) <= Duration::from_secs(15))
                .unwrap_or(false);

        if !optical_session_alive {
            if !jc_snap.connected {
                return ControllerStateC::default();
            }
            let curls = synthesize_curls_from_buttons(jc_snap.trigger, jc_snap.grip);
            return ControllerStateC {
                connected: true,
                has_skeleton: true,
                pos: jc_pos,
                rot: jc_snap.rot,
                stick_x: jc_snap.stick_x,
                stick_y: jc_snap.stick_y,
                trigger: jc_snap.trigger,
                grip: jc_snap.grip,
                joint_curls: curls,
                finger_splays: [0.0; 5],
                btn_primary: jc_snap.btn_primary,
                btn_secondary: jc_snap.btn_secondary,
                btn_system: jc_snap.btn_system,
                btn_stick: jc_snap.btn_stick,
            };
        }

        let pc = guard.pc_hands[hand_idx];
        let ios = guard.ios_hands[hand_idx];
        let pc_extrinsics = guard.kabsch.extrinsics(head_pos);
        let kabsch_ready = guard.kabsch.is_calibrated();

        let pc_age = pc
            .arrival_at
            .map(|t| now.saturating_duration_since(t))
            .unwrap_or(Duration::from_secs(999));
        let ios_age = ios
            .arrival_at
            .map(|t| now.saturating_duration_since(t))
            .unwrap_or(Duration::from_secs(999));

        let pc_live = pc.currently_tracked && pc_age <= Duration::from_millis(320);
        let ios_live = ios.currently_tracked && ios_age <= Duration::from_millis(280);
        let pc_hold = pc_age <= Duration::from_millis(620);
        let ios_hold = ios_age <= Duration::from_millis(520);

        let fused_obs = fuse_views(
            &ios,
            ios_live,
            ios_hold,
            &pc,
            pc_live,
            pc_hold,
            &pc_extrinsics,
            kabsch_ready,
        );

        let rest_pos = if jc_snap.connected {
            jc_pos
        } else {
            [
                head_pos[0] + side * 0.22,
                head_pos[1] - 0.46,
                head_pos[2] - 0.20,
            ]
        };

        if let Some(obs) = fused_obs {
            guard.filters[hand_idx].apply_measurement(
                now,
                obs.combined_seq,
                obs.source_tag,
                obs.sender_ts_us,
                obs.world_pos,
                obs.world_rot,
                &obs.curls,
                &obs.splays,
            );
            let (f_pos, f_rot, f_curls, f_splays) =
                guard.filters[hand_idx].current_pose_and_fingers(obs.world_pos);

            let final_rot = if jc_snap.connected { jc_snap.rot } else { f_rot };
            let stick_x = if jc_snap.connected && jc_snap.stick_x.abs() > 0.08 {
                jc_snap.stick_x
            } else {
                obs.controls.stick_x
            };
            let stick_y = if jc_snap.connected && jc_snap.stick_y.abs() > 0.08 {
                jc_snap.stick_y
            } else {
                obs.controls.stick_y
            };
            let trigger = if jc_snap.connected {
                jc_snap.trigger.max(obs.controls.trigger)
            } else {
                obs.controls.trigger
            };
            let grip = if jc_snap.connected {
                jc_snap.grip.max(obs.controls.grip)
            } else {
                obs.controls.grip
            };

            ControllerStateC {
                connected: true,
                has_skeleton: true,
                pos: f_pos,
                rot: final_rot,
                stick_x,
                stick_y,
                trigger,
                grip,
                joint_curls: f_curls,
                finger_splays: f_splays,
                btn_primary: (obs.controls.buttons & HAND_BTN_PRIMARY) != 0
                    || (jc_snap.connected && jc_snap.btn_primary),
                btn_secondary: (obs.controls.buttons & HAND_BTN_SECONDARY) != 0
                    || (jc_snap.connected && jc_snap.btn_secondary),
                btn_system: (obs.controls.buttons & HAND_BTN_SYSTEM) != 0
                    || (jc_snap.connected && jc_snap.btn_system),
                btn_stick: (obs.controls.buttons & HAND_BTN_STICK_CLICK) != 0
                    || (jc_snap.connected && jc_snap.btn_stick),
            }
        } else {
            let rest_rot = if jc_snap.connected {
                jc_snap.rot
            } else {
                head_rot_yaw_only(head_rot)
            };
            guard.filters[hand_idx].relax_toward_rest(now, rest_pos, rest_rot);
            let (f_pos, f_rot, f_curls, f_splays) =
                guard.filters[hand_idx].current_pose_and_fingers(rest_pos);

            ControllerStateC {
                connected: true,
                has_skeleton: true,
                pos: f_pos,
                rot: f_rot,
                stick_x: if jc_snap.connected { jc_snap.stick_x } else { 0.0 },
                stick_y: if jc_snap.connected { jc_snap.stick_y } else { 0.0 },
                trigger: if jc_snap.connected { jc_snap.trigger } else { 0.0 },
                grip: if jc_snap.connected { jc_snap.grip } else { 0.0 },
                joint_curls: f_curls,
                finger_splays: f_splays,
                btn_primary: jc_snap.connected && jc_snap.btn_primary,
                btn_secondary: jc_snap.connected && jc_snap.btn_secondary,
                btn_system: jc_snap.connected && jc_snap.btn_system,
                btn_stick: jc_snap.connected && jc_snap.btn_stick,
            }
        }
    }
}

struct FusedHandObservation {
    world_pos: [f64; 3],
    world_rot: [f64; 4],
    curls: [[f32; 3]; 5],
    splays: [f32; 5],
    controls: SingleHandState,
    combined_seq: u64,
    source_tag: u8,
    sender_ts_us: u64,
}

#[allow(clippy::too_many_arguments)]
fn fuse_views(
    ios: &TimedHandSample,
    ios_live: bool,
    ios_hold: bool,
    pc: &TimedHandSample,
    pc_live: bool,
    pc_hold: bool,
    pc_ext: &RigidTransform3D,
    kabsch_calibrated: bool,
) -> Option<FusedHandObservation> {
    match (ios_live, pc_live) {
        (true, true) => {
            let (p_ios, r_ios) = ios_sample_to_world(ios);
            let (p_pc, r_pc) = pc_sample_to_world(pc, pc_ext);

            // Verificar sincronización temporal entre ambas cámaras (<= 55 ms)
            let synced = match (ios.arrival_at, pc.arrival_at) {
                (Some(t1), Some(t2)) => {
                    let gap = if t1 >= t2 { t1 - t2 } else { t2 - t1 };
                    gap <= Duration::from_millis(55)
                }
                _ => false,
            };

            // 1. Posición 3D: Si Kabsch ya alineó los marcos y están sincronizadas, triangulamos
            //    los rayos proyectivos de ambas cámaras; si los rayos son colineales o aún no calibra,
            //    usamos el iPhone como primario (o ponderado por calidad LiDAR/SQPnP).
            let world_pos = if kabsch_calibrated && synced {
                let o_ios = ios.capture_head.pos;
                let d_ios = quat_rotate_vec(
                    ios.capture_head.rot,
                    [
                        ios.state.ray_uv[0] as f64,
                        ios.state.ray_uv[1] as f64,
                        -1.0,
                    ],
                );
                let o_pc = pc_ext.trans;
                let d_pc = pc_ext.transform_dir([
                    pc.state.ray_uv[0] as f64,
                    pc.state.ray_uv[1] as f64,
                    -1.0,
                ]);
                let w_ios_ray = (ios.state.confidence as f64 / 255.0).max(0.1);
                let w_pc_ray = (pc.state.confidence as f64 / 255.0).max(0.1);

                if let Some(p_tri) =
                    triangulate_stereo_rays(o_ios, d_ios, w_ios_ray, o_pc, d_pc, w_pc_ray)
                {
                    // Si el iPhone tiene LiDAR directo (depth_quality >= 0.98), combinamos 75% triangulación + 25% LiDAR
                    if ios.state.depth_quality >= 0.98 {
                        [
                            p_tri[0] * 0.75 + p_ios[0] * 0.25,
                            p_tri[1] * 0.75 + p_ios[1] * 0.25,
                            p_tri[2] * 0.75 + p_ios[2] * 0.25,
                        ]
                    } else {
                        p_tri
                    }
                } else {
                    let wi = (ios.state.depth_quality as f64).powi(2);
                    let wp = (pc.state.depth_quality as f64).powi(2) * 0.65;
                    let ws = (wi + wp).max(1e-6);
                    [
                        (wi * p_ios[0] + wp * p_pc[0]) / ws,
                        (wi * p_ios[1] + wp * p_pc[1]) / ws,
                        (wi * p_ios[2] + wp * p_pc[2]) / ws,
                    ]
                }
            } else {
                // Antes de calibrar Kabsch, el iPhone manda sin mezclar marcos no alineados
                p_ios
            };

            // 2. Ponderación anti-oclusión por ángulo de visión de palma:
            //    Cuando una mano está de canto hacia una cámara (palm_view_cos ~ 0.1), sus dedos
            //    se tapan unos a otros; le damos el peso dominante a la cámara que ve la palma abierta.
            let vis_ios = (ios.state.confidence as f32 / 255.0)
                * (0.15 + 0.85 * ios.state.palm_view_cos * ios.state.palm_view_cos);
            let vis_pc = (pc.state.confidence as f32 / 255.0)
                * (0.15 + 0.85 * pc.state.palm_view_cos * pc.state.palm_view_cos);
            let vis_sum = (vis_ios + vis_pc).max(1e-5);
            let t_pc = vis_pc / vis_sum;
            let t_ios = 1.0 - t_pc;

            let mut curls = [[0.0f32; 3]; 5];
            let mut splays = [0.0f32; 5];
            for f in 0..5 {
                splays[f] = ios.state.finger_splays[f] * t_ios + pc.state.finger_splays[f] * t_pc;
                for j in 0..3 {
                    curls[f][j] =
                        ios.state.joint_curls[f][j] * t_ios + pc.state.joint_curls[f][j] * t_pc;
                }
            }

            let world_rot = if kabsch_calibrated {
                blend_quat(r_ios, r_pc, t_pc as f64)
            } else {
                r_ios
            };

            let controls = if vis_ios >= vis_pc {
                ios.state
            } else {
                pc.state
            };

            Some(FusedHandObservation {
                world_pos,
                world_rot,
                curls,
                splays,
                controls,
                combined_seq: ios.seq.wrapping_add(pc.seq),
                source_tag: 2,
                sender_ts_us: ios.sender_ts_us,
            })
        }
        // Solo iPhone ve la mano (primario)
        (true, false) => {
            let (world_pos, world_rot) = ios_sample_to_world(ios);
            Some(FusedHandObservation {
                world_pos,
                world_rot,
                curls: ios.state.joint_curls,
                splays: ios.state.finger_splays,
                controls: ios.state,
                combined_seq: ios.seq,
                source_tag: 1,
                sender_ts_us: ios.sender_ts_us,
            })
        }
        // Webcam de la PC actúa como respaldo calibrado con Kabsch cuando la mano sale del iPhone
        // (o como tracker principal si la carcasa VR tapa la cámara del iPhone).
        (false, true) => {
            let (world_pos, world_rot) = pc_sample_to_world(pc, pc_ext);
            Some(FusedHandObservation {
                world_pos,
                world_rot,
                curls: pc.state.joint_curls,
                splays: pc.state.finger_splays,
                controls: pc.state,
                combined_seq: pc.seq,
                source_tag: 0,
                sender_ts_us: pc.sender_ts_us,
            })
        }
        (false, false) if ios_hold => {
            let (world_pos, world_rot) = ios_sample_to_world(ios);
            Some(FusedHandObservation {
                world_pos,
                world_rot,
                curls: ios.state.joint_curls,
                splays: ios.state.finger_splays,
                controls: ios.state,
                combined_seq: ios.seq,
                source_tag: 1,
                sender_ts_us: ios.sender_ts_us,
            })
        }
        (false, false) if pc_hold => {
            let (world_pos, world_rot) = pc_sample_to_world(pc, pc_ext);
            Some(FusedHandObservation {
                world_pos,
                world_rot,
                curls: pc.state.joint_curls,
                splays: pc.state.finger_splays,
                controls: pc.state,
                combined_seq: pc.seq,
                source_tag: 0,
                sender_ts_us: pc.sender_ts_us,
            })
        }
        _ => None,
    }
}

fn ios_sample_to_world(sample: &TimedHandSample) -> ([f64; 3], [f64; 4]) {
    let p_local = [
        sample.state.pos[0] as f64,
        sample.state.pos[1] as f64,
        sample.state.pos[2] as f64,
    ];
    let r_local = [
        sample.state.rot[0] as f64,
        sample.state.rot[1] as f64,
        sample.state.rot[2] as f64,
        sample.state.rot[3] as f64,
    ];
    let head = sample.capture_head;
    let offset = quat_rotate_vec(head.rot, p_local);
    let world_pos = [
        head.pos[0] + offset[0],
        head.pos[1] + offset[1],
        head.pos[2] + offset[2],
    ];
    let world_rot = quat_normalize(quat_mul(head.rot, r_local));
    (world_pos, world_rot)
}

fn pc_sample_to_world(sample: &TimedHandSample, ext: &RigidTransform3D) -> ([f64; 3], [f64; 4]) {
    let p_cam = [
        sample.state.pos[0] as f64,
        sample.state.pos[1] as f64,
        sample.state.pos[2] as f64,
    ];
    let r_cam = [
        sample.state.rot[0] as f64,
        sample.state.rot[1] as f64,
        sample.state.rot[2] as f64,
        sample.state.rot[3] as f64,
    ];
    (ext.transform_point(p_cam), ext.transform_quat(r_cam))
}

fn blend_quat(a: [f64; 4], mut b: [f64; 4], t_b: f64) -> [f64; 4] {
    let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if dot < 0.0 {
        for c in &mut b {
            *c = -*c;
        }
    }
    quat_normalize([
        a[0] + (b[0] - a[0]) * t_b,
        a[1] + (b[1] - a[1]) * t_b,
        a[2] + (b[2] - a[2]) * t_b,
        a[3] + (b[3] - a[3]) * t_b,
    ])
}

fn head_rot_yaw_only(head_rot: [f64; 4]) -> [f64; 4] {
    let [w, x, y, z] = head_rot;
    let fwd_x = -2.0 * (x * z + w * y);
    let fwd_z = -(w * w - x * x - y * y + z * z);
    let yaw = fwd_x.atan2(-fwd_z);
    let half = 0.5 * (-yaw);
    [half.cos(), 0.0, half.sin(), 0.0]
}

fn synthesize_curls_from_buttons(trigger: f32, grip: f32) -> [[f32; 3]; 5] {
    let t = trigger.clamp(0.0, 1.0);
    let g = grip.clamp(0.0, 1.0);
    let thumb = (0.15 + 0.65 * t.max(g * 0.7)).clamp(0.0, 1.0);
    let idx = (0.10 + 0.85 * t).clamp(0.0, 1.0);
    let grp = (0.12 + 0.88 * g).clamp(0.0, 1.0);
    [
        [thumb * 0.7, thumb, thumb],
        [idx, idx, idx],
        [grp, grp, grp],
        [grp, grp, grp],
        [grp, grp, grp],
    ]
}
