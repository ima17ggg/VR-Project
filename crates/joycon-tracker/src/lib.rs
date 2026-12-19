pub mod arm_kinematics;
pub mod hid_driver;
pub mod imu_fusion;

use arm_kinematics::estimate_hand_position;
use hid_driver::{
    initialize_joycon, parse_report_0x30, send_rumble, ImuCalibration, JOYCON_L_PID, JOYCON_R_PID,
    NINTENDO_VID,
};
use hidapi::{HidApi, HidDevice};
use imu_fusion::ImuFusion;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Clone, Copy)]
pub struct HandSnapshot {
    pub connected: bool,
    pub rot: [f64; 4],
    pub stick_x: f32,
    pub stick_y: f32,
    pub trigger: f32,
    pub grip: f32,
    pub btn_primary: bool,
    pub btn_secondary: bool,
    pub btn_system: bool,
    pub btn_stick: bool,
}

impl Default for HandSnapshot {
    fn default() -> Self {
        Self {
            connected: false,
            rot: [1.0, 0.0, 0.0, 0.0],
            stick_x: 0.0,
            stick_y: 0.0,
            trigger: 0.0,
            grip: 0.0,
            btn_primary: false,
            btn_secondary: false,
            btn_system: false,
            btn_stick: false,
        }
    }
}

struct ActiveJoyCon {
    dev: HidDevice,
    pkt_num: u8,
    cal: ImuCalibration,
    fusion: ImuFusion,
    last_packet_at: Instant,
    was_recenter_pressed: bool,
    rumble_stop_at: Option<Instant>,
}

pub struct JoyConManager {
    hands: [Mutex<HandSnapshot>; 2], // 0 = Izquierda, 1 = Derecha
    pending_haptic: [Mutex<Option<f32>>; 2],
    head_rot_ref: Mutex<[f64; 4]>,
}

impl JoyConManager {
    pub fn start() -> Arc<Self> {
        let mgr = Arc::new(Self {
            hands: [
                Mutex::new(HandSnapshot::default()),
                Mutex::new(HandSnapshot::default()),
            ],
            pending_haptic: [Mutex::new(None), Mutex::new(None)],
            head_rot_ref: Mutex::new([1.0, 0.0, 0.0, 0.0]),
        });

        let worker = Arc::clone(&mgr);
        let _ = thread::Builder::new()
            .name("joycon-200hz-tracker".into())
            .spawn(move || worker.poll_loop());

        mgr
    }

    pub fn request_haptic(&self, hand_idx: usize, amplitude: f32) {
        if hand_idx < 2 {
            if let Ok(mut guard) = self.pending_haptic[hand_idx].lock() {
                *guard = Some(amplitude.clamp(0.0, 1.0));
            }
        }
    }

    /// Devuelve rotación + posición cinemática 3D calculada respecto a la pose actual del iPhone
    pub fn controller_pose_and_inputs(
        &self,
        hand_idx: usize,
        head_pos: [f64; 3],
        head_rot: [f64; 4],
    ) -> (HandSnapshot, [f64; 3]) {
        if let Ok(mut hr) = self.head_rot_ref.lock() {
            *hr = head_rot;
        }
        let snap = if hand_idx < 2 {
            self.hands[hand_idx].lock().map(|g| *g).unwrap_or_default()
        } else {
            HandSnapshot::default()
        };

        let pos = if snap.connected {
            estimate_hand_position(head_pos, head_rot, snap.rot, hand_idx == 1)
        } else {
            [0.0, 0.0, 0.0]
        };
        (snap, pos)
    }

    fn poll_loop(&self) {
        let Ok(mut api) = HidApi::new() else {
            return;
        };

        let mut devices: [Option<ActiveJoyCon>; 2] = [None, None];
        let mut last_scan = Instant::now() - Duration::from_secs(5);
        let mut buf = [0u8; 64];

        loop {
            // 1. Hot-plug: cada 2 segundos busca Joy-Cons faltantes conectados por Bluetooth
            if (devices[0].is_none() || devices[1].is_none())
                && last_scan.elapsed() >= Duration::from_secs(2)
            {
                let _ = api.refresh_devices();
                for (idx, pid) in [(0usize, JOYCON_L_PID), (1usize, JOYCON_R_PID)] {
                    if devices[idx].is_none() {
                        if let Ok(dev) = api.open(NINTENDO_VID, pid) {
                            let mut pkt_num = 0u8;
                            let cal = initialize_joycon(&dev, &mut pkt_num);
                            let mut fusion = ImuFusion::new();
                            let head_rot = self
                                .head_rot_ref
                                .lock()
                                .map(|g| *g)
                                .unwrap_or([1.0, 0.0, 0.0, 0.0]);
                            fusion.recenter_to_head(head_rot);

                            devices[idx] = Some(ActiveJoyCon {
                                dev,
                                pkt_num,
                                cal,
                                fusion,
                                last_packet_at: Instant::now(),
                                was_recenter_pressed: false,
                                rumble_stop_at: None,
                            });
                        }
                    }
                }
                last_scan = Instant::now();
            }

            // 2. Drena todos los paquetes HID de ambos Joy-Cons sin bloquear
            let mut any_activity = false;
            for idx in 0..2 {
                let is_right = idx == 1;
                let mut disconnected = false;

                if let Some(jc) = devices[idx].as_mut() {
                    // Procesa vibración solicitada por SteamVR
                    if let Ok(mut hap) = self.pending_haptic[idx].lock() {
                        if let Some(amp) = hap.take() {
                            send_rumble(&jc.dev, &mut jc.pkt_num, amp);
                            jc.rumble_stop_at = Some(Instant::now() + Duration::from_millis(65));
                        }
                    }
                    if let Some(stop_time) = jc.rumble_stop_at {
                        if Instant::now() >= stop_time {
                            send_rumble(&jc.dev, &mut jc.pkt_num, 0.0);
                            jc.rumble_stop_at = None;
                        }
                    }

                    // Lee paquetes acumulados
                    loop {
                        match jc.dev.read(&mut buf) {
                            Ok(len) if len >= 49 => {
                                any_activity = true;
                                jc.last_packet_at = Instant::now();
                                if let Some(parsed) = parse_report_0x30(&buf[..len], is_right, &jc.cal) {
                                    // Procesa las 3 sub-muestras a 5 ms cada una (200 Hz efectivos)
                                    for sample in &parsed.imu_samples {
                                        jc.fusion.update(sample.accel_g, sample.gyro_rads, 0.005);
                                    }

                                    // Botón Home / Capture (flanco de subida) -> Recentra frente al iPhone
                                    if parsed.btn_recenter && !jc.was_recenter_pressed {
                                        let head_rot = self
                                            .head_rot_ref
                                            .lock()
                                            .map(|g| *g)
                                            .unwrap_or([1.0, 0.0, 0.0, 0.0]);
                                        jc.fusion.recenter_to_head(head_rot);
                                    }
                                    jc.was_recenter_pressed = parsed.btn_recenter;

                                    if let Ok(mut snap) = self.hands[idx].lock() {
                                        *snap = HandSnapshot {
                                            connected: true,
                                            rot: jc.fusion.orientation(),
                                            stick_x: parsed.stick_x,
                                            stick_y: parsed.stick_y,
                                            trigger: parsed.trigger,
                                            grip: parsed.grip,
                                            btn_primary: parsed.btn_primary,
                                            btn_secondary: parsed.btn_secondary,
                                            btn_system: parsed.btn_system,
                                            btn_stick: parsed.btn_stick,
                                        };
                                    }
                                }
                            }
                            Ok(_) => break,
                            Err(_) => {
                                disconnected = true;
                                break;
                            }
                        }
                    }

                    // Si pasan 3 segundos sin paquetes Bluetooth, marcamos desconectado para reconectar limpio
                    if jc.last_packet_at.elapsed() > Duration::from_secs(3) {
                        disconnected = true;
                    }
                }

                if disconnected {
                    devices[idx] = None;
                    if let Ok(mut snap) = self.hands[idx].lock() {
                        snap.connected = false;
                    }
                }
            }

            if !any_activity {
                thread::sleep(Duration::from_millis(2));
            }
        }
    }
}
