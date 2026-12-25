use joycon_tracker::HandSnapshot;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use vr_protocol::{
    HandTrackingPacket, SingleHandState, HAND_BTN_PRIMARY, HAND_BTN_SECONDARY,
    HAND_BTN_STICK_CLICK, HAND_BTN_SYSTEM, HAND_FLAG_HEAD_LOCAL_SPACE, HAND_FLAG_LEFT_TRACKED,
    HAND_FLAG_RIGHT_TRACKED, HAND_SOURCE_IOS_VISION, HAND_SOURCE_PC_WEBCAM,
};

use crate::ControllerStateC;

#[derive(Clone, Copy)]
struct TimedHandSample {
    state: SingleHandState,
    head_local: bool,
    updated_at: Option<Instant>,
    currently_tracked: bool,
}

impl Default for TimedHandSample {
    fn default() -> Self {
        Self {
            state: SingleHandState::default(),
            head_local: false,
            updated_at: None,
            currently_tracked: false,
        }
    }
}

#[derive(Clone, Copy)]
struct SmoothedHand {
    initialized: bool,
    pos: [f64; 3],
    rot: [f64; 4],
    joint_curls: [[f32; 3]; 5],
    finger_splays: [f32; 5],
    last_eval_at: Option<Instant>,
}

impl Default for SmoothedHand {
    fn default() -> Self {
        Self {
            initialized: false,
            pos: [0.0, 1.1, -0.25],
            rot: [1.0, 0.0, 0.0, 0.0],
            joint_curls: [[0.10; 3]; 5],
            finger_splays: [0.0; 5],
            last_eval_at: None,
        }
    }
}

struct HandTrackerInner {
    ever_active: bool,
    last_packet_any: Option<Instant>,
    pc_hands: [TimedHandSample; 2],
    ios_hands: [TimedHandSample; 2],
    smoothed: [SmoothedHand; 2],
}

impl Default for HandTrackerInner {
    fn default() -> Self {
        Self {
            ever_active: false,
            last_packet_any: None,
            pc_hands: [TimedHandSample::default(); 2],
            ios_hands: [TimedHandSample::default(); 2],
            smoothed: [SmoothedHand::default(); 2],
        }
    }
}

pub struct OpticalHandTracker {
    inner: Mutex<HandTrackerInner>,
}

impl OpticalHandTracker {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(HandTrackerInner::default()),
        }
    }

    pub fn ingest_packet(&self, pkt: HandTrackingPacket) {
        let Ok(mut guard) = self.inner.lock() else {
            return;
        };
        let now = Instant::now();
        guard.ever_active = true;
        guard.last_packet_any = Some(now);

        let head_local = (pkt.flags & HAND_FLAG_HEAD_LOCAL_SPACE) != 0
            || pkt.source == HAND_SOURCE_IOS_VISION;
        let tracked_flags = [
            (pkt.flags & HAND_FLAG_LEFT_TRACKED) != 0,
            (pkt.flags & HAND_FLAG_RIGHT_TRACKED) != 0,
        ];

        let target_slots = if pkt.source == HAND_SOURCE_PC_WEBCAM {
            &mut guard.pc_hands
        } else {
            &mut guard.ios_hands
        };

        for idx in 0..2 {
            if tracked_flags[idx] {
                target_slots[idx] = TimedHandSample {
                    state: pkt.hands[idx],
                    head_local,
                    updated_at: Some(now),
                    currently_tracked: true,
                };
            } else {
                target_slots[idx].currently_tracked = false;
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

        let pc = guard.pc_hands[hand_idx];
        let ios = guard.ios_hands[hand_idx];

        let pc_age = pc
            .updated_at
            .map(|t| now.saturating_duration_since(t))
            .unwrap_or(Duration::from_secs(999));
        let ios_age = ios
            .updated_at
            .map(|t| now.saturating_duration_since(t))
            .unwrap_or(Duration::from_secs(999));

        let pc_live = pc.currently_tracked && pc_age <= Duration::from_millis(350);
        let ios_live = ios.currently_tracked && ios_age <= Duration::from_millis(300);
        let pc_hold = pc_age <= Duration::from_millis(650);
        let ios_hold = ios_age <= Duration::from_millis(550);

        // Si el tracker óptico nunca se encendió, o lleva > 15s cerrado y hay Joy-Cons, usamos Joy-Cons puros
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

        // Selección / fusión inteligente entre Cámara PC y Cámara iPhone (Vision)
        let active_sample: Option<(SingleHandState, [f64; 3], [f64; 4])> = match (pc_live, ios_live)
        {
            (true, true) => {
                let (p_pc, r_pc) = sample_to_world(&pc, head_pos, head_rot);
                let (p_ios, r_ios) = sample_to_world(&ios, head_pos, head_rot);
                let w_ios = 0.28;
                let w_pc = 1.0 - w_ios;
                let pos = [
                    p_pc[0] * w_pc + p_ios[0] * w_ios,
                    p_pc[1] * w_pc + p_ios[1] * w_ios,
                    p_pc[2] * w_pc + p_ios[2] * w_ios,
                ];
                let rot = quat_nlerp(r_pc, r_ios, w_ios);
                let mut merged = pc.state;
                if ios.state.confidence > pc.state.confidence {
                    merged.joint_curls = ios.state.joint_curls;
                    merged.finger_splays = ios.state.finger_splays;
                }
                Some((merged, pos, rot))
            }
            (true, false) => {
                let (p, r) = sample_to_world(&pc, head_pos, head_rot);
                Some((pc.state, p, r))
            }
            (false, true) => {
                let (p, r) = sample_to_world(&ios, head_pos, head_rot);
                Some((ios.state, p, r))
            }
            (false, false) if pc_hold => {
                let (p, r) = sample_to_world(&pc, head_pos, head_rot);
                Some((pc.state, p, r))
            }
            (false, false) if ios_hold => {
                let (p, r) = sample_to_world(&ios, head_pos, head_rot);
                Some((ios.state, p, r))
            }
            _ => None,
        };

        let sm = &mut guard.smoothed[hand_idx];
        let _dt = sm
            .last_eval_at
            .map(|t| now.saturating_duration_since(t).as_secs_f64().clamp(0.002, 0.1))
            .unwrap_or(0.016);
        sm.last_eval_at = Some(now);

        if let Some((raw, target_pos, target_rot)) = active_sample {
            if !sm.initialized {
                sm.pos = target_pos;
                sm.rot = target_rot;
                sm.joint_curls = raw.joint_curls;
                sm.finger_splays = raw.finger_splays;
                sm.initialized = true;
            } else {
                let dx = target_pos[0] - sm.pos[0];
                let dy = target_pos[1] - sm.pos[1];
                let dz = target_pos[2] - sm.pos[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();

                // Filtro adaptativo tipo One-Euro: muy firme cuando la mano está quieta (apuntar menús)
                // y muy rápido cuando mueves el brazo con velocidad.
                let alpha_pos = ((dist - 0.003) / 0.035).clamp(0.0, 1.0) * 0.55 + 0.22;
                for k in 0..3 {
                    sm.pos[k] += (target_pos[k] - sm.pos[k]) * alpha_pos;
                }
                sm.rot = quat_nlerp(sm.rot, target_rot, 0.42);

                let alpha_finger = 0.48f32;
                for f in 0..5 {
                    sm.finger_splays[f] +=
                        (raw.finger_splays[f] - sm.finger_splays[f]) * alpha_finger;
                    for j in 0..3 {
                        sm.joint_curls[f][j] +=
                            (raw.joint_curls[f][j] - sm.joint_curls[f][j]) * alpha_finger;
                    }
                }
            }

            // Si además el usuario encendió un Joy-Con, fusionamos botones/sticks/rotación rápida
            let final_rot = if jc_snap.connected {
                jc_snap.rot
            } else {
                sm.rot
            };
            let stick_x = if jc_snap.connected && jc_snap.stick_x.abs() > 0.08 {
                jc_snap.stick_x
            } else {
                raw.stick_x
            };
            let stick_y = if jc_snap.connected && jc_snap.stick_y.abs() > 0.08 {
                jc_snap.stick_y
            } else {
                raw.stick_y
            };
            let trigger = if jc_snap.connected {
                jc_snap.trigger.max(raw.trigger)
            } else {
                raw.trigger
            };
            let grip = if jc_snap.connected {
                jc_snap.grip.max(raw.grip)
            } else {
                raw.grip
            };

            ControllerStateC {
                connected: true,
                has_skeleton: true,
                pos: sm.pos,
                rot: final_rot,
                stick_x,
                stick_y,
                trigger,
                grip,
                joint_curls: sm.joint_curls,
                finger_splays: sm.finger_splays,
                btn_primary: (raw.buttons & HAND_BTN_PRIMARY) != 0
                    || (jc_snap.connected && jc_snap.btn_primary),
                btn_secondary: (raw.buttons & HAND_BTN_SECONDARY) != 0
                    || (jc_snap.connected && jc_snap.btn_secondary),
                btn_system: (raw.buttons & HAND_BTN_SYSTEM) != 0
                    || (jc_snap.connected && jc_snap.btn_system),
                btn_stick: (raw.buttons & HAND_BTN_STICK_CLICK) != 0
                    || (jc_snap.connected && jc_snap.btn_stick),
            }
        } else {
            // Mano temporalmente fuera de cuadro: descansa suavemente a un costado sin desconectar el mando de SteamVR
            let rest_pos = if jc_snap.connected {
                jc_pos
            } else {
                [
                    head_pos[0] + side * 0.22,
                    head_pos[1] - 0.46,
                    head_pos[2] - 0.20,
                ]
            };
            let rest_rot = if jc_snap.connected {
                jc_snap.rot
            } else {
                [1.0, 0.0, 0.0, 0.0]
            };

            for k in 0..3 {
                sm.pos[k] += (rest_pos[k] - sm.pos[k]) * 0.10;
            }
            sm.rot = quat_nlerp(sm.rot, rest_rot, 0.12);
            for f in 0..5 {
                sm.finger_splays[f] *= 0.85;
                for j in 0..3 {
                    sm.joint_curls[f][j] += (0.12 - sm.joint_curls[f][j]) * 0.15;
                }
            }

            ControllerStateC {
                connected: true,
                has_skeleton: true,
                pos: sm.pos,
                rot: sm.rot,
                stick_x: if jc_snap.connected { jc_snap.stick_x } else { 0.0 },
                stick_y: if jc_snap.connected { jc_snap.stick_y } else { 0.0 },
                trigger: if jc_snap.connected { jc_snap.trigger } else { 0.0 },
                grip: if jc_snap.connected { jc_snap.grip } else { 0.0 },
                joint_curls: sm.joint_curls,
                finger_splays: sm.finger_splays,
                btn_primary: jc_snap.connected && jc_snap.btn_primary,
                btn_secondary: jc_snap.connected && jc_snap.btn_secondary,
                btn_system: jc_snap.connected && jc_snap.btn_system,
                btn_stick: jc_snap.connected && jc_snap.btn_stick,
            }
        }
    }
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

fn sample_to_world(
    sample: &TimedHandSample,
    head_pos: [f64; 3],
    head_rot: [f64; 4],
) -> ([f64; 3], [f64; 4]) {
    let p = [
        sample.state.pos[0] as f64,
        sample.state.pos[1] as f64,
        sample.state.pos[2] as f64,
    ];
    let r = [
        sample.state.rot[0] as f64,
        sample.state.rot[1] as f64,
        sample.state.rot[2] as f64,
        sample.state.rot[3] as f64,
    ];

    if sample.head_local {
        // Coordenadas locales de la cámara trasera del iPhone -> espacio mundo SteamVR usando pose 6DoF de ARKit
        let world_offset = quat_rotate_vec(head_rot, p);
        let world_pos = [
            head_pos[0] + world_offset[0],
            head_pos[1] + world_offset[1],
            head_pos[2] + world_offset[2],
        ];
        let world_rot = quat_mul(head_rot, r);
        (world_pos, quat_normalize(world_rot))
    } else {
        // Coordenadas relativas al torso/pecho capturadas por la webcam fija de la PC
        let chest_anchor = [head_pos[0], head_pos[1] - 0.22, head_pos[2]];
        let world_pos = [
            chest_anchor[0] + p[0],
            chest_anchor[1] + p[1],
            chest_anchor[2] + p[2],
        ];
        (world_pos, quat_normalize(r))
    }
}

fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-9 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

fn quat_nlerp(a: [f64; 4], mut b: [f64; 4], t: f64) -> [f64; 4] {
    let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if dot < 0.0 {
        for c in &mut b {
            *c = -*c;
        }
    }
    let out = [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
    ];
    quat_normalize(out)
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

fn quat_rotate_vec(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [w, qx, qy, qz] = q;
    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);
    [
        v[0] + w * tx + (qy * tz - qz * ty),
        v[1] + w * ty + (qz * tx - qx * tz),
        v[2] + w * tz + (qx * ty - qy * tx),
    ]
}
