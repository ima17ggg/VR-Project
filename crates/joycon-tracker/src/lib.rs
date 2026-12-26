pub mod arm_kinematics;
pub mod hid_driver;
pub mod imu_fusion;

use arm_kinematics::estimate_hand_position;
use hid_driver::{
    initialize_joycon, parse_joycon_report, send_enable_imu, send_full_report_mode, send_rumble,
    JoyConCalibration, JOYCON_L_PID, JOYCON_R_PID, NINTENDO_VID,
};
use hidapi::{HidApi, HidDevice};
use imu_fusion::ImuFusion;
use std::sync::atomic::{AtomicBool, Ordering};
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
    cal: JoyConCalibration,
    fusion: ImuFusion,
    last_packet_at: Instant,
    last_valid_imu_at: Option<Instant>,
    last_write_at: Instant,
    last_recovery_at: Instant,
    recovery_step: u8,
    consecutive_basic_0x3f: u32,
    consecutive_zero_imu: u32,
    consecutive_read_errors: u32,
    was_recenter_pressed: bool,
    rumble_stop_at: Option<Instant>,
    stick_warmup_samples: u32,
    stick_warmup_sum: [f32; 2],
    initial_yaw_synced: bool,
}

fn open_joycon_device(api: &HidApi, pid: u16) -> Option<HidDevice> {
    // Recorre todas las interfaces HID presentes para este VID/PID (evita fallar si Windows HidBth
    // dejó una ruta fantasma previa tras una reconexión Bluetooth del Joy-Con R).
    for info in api.device_list() {
        if info.vendor_id() == NINTENDO_VID && info.product_id() == pid {
            if let Ok(dev) = info.open_device(api) {
                return Some(dev);
            }
        }
    }
    api.open(NINTENDO_VID, pid).ok()
}

pub struct JoyConManager {
    hands: [Mutex<HandSnapshot>; 2],
    pending_haptic: [Mutex<Option<f32>>; 2],
    head_rot_ref: Mutex<[f64; 4]>,
    head_recenter_requested: AtomicBool,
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
            head_recenter_requested: AtomicBool::new(false),
        });

        let worker = Arc::clone(&mgr);
        let _ = thread::Builder::new()
            .name("joycon-200hz-tracker".into())
            .spawn(move || worker.poll_loop());

        mgr
    }

    pub fn take_head_recenter_request(&self) -> bool {
        self.head_recenter_requested.swap(false, Ordering::Relaxed)
    }

    pub fn request_haptic(&self, hand_idx: usize, amplitude: f32) {
        if hand_idx < 2 {
            if let Ok(mut guard) = self.pending_haptic[hand_idx].lock() {
                *guard = Some(amplitude.clamp(0.0, 1.0));
            }
        }
    }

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
            if (devices[0].is_none() || devices[1].is_none())
                && last_scan.elapsed() >= Duration::from_millis(1200)
            {
                let _ = api.refresh_devices();
                for (idx, pid) in [(0usize, JOYCON_L_PID), (1usize, JOYCON_R_PID)] {
                    if devices[idx].is_none() {
                        if let Some(dev) = open_joycon_device(&api, pid) {
                            let mut pkt_num = 0u8;
                            let cal = initialize_joycon(&dev, &mut pkt_num, idx == 1);
                            let now = Instant::now();
                            devices[idx] = Some(ActiveJoyCon {
                                dev,
                                pkt_num,
                                cal,
                                fusion: ImuFusion::new(),
                                last_packet_at: now,
                                last_valid_imu_at: None,
                                last_write_at: now,
                                last_recovery_at: now,
                                recovery_step: 0,
                                consecutive_basic_0x3f: 0,
                                consecutive_zero_imu: 0,
                                consecutive_read_errors: 0,
                                was_recenter_pressed: false,
                                rumble_stop_at: None,
                                stick_warmup_samples: 0,
                                stick_warmup_sum: [0.0, 0.0],
                                initial_yaw_synced: false,
                            });
                        }
                    }
                }
                last_scan = Instant::now();
            }

            let mut any_activity = false;
            for idx in 0..2 {
                let is_right = idx == 1;
                let mut disconnected = false;

                if let Some(jc) = devices[idx].as_mut() {
                    // Máquina de recuperación de 2 pasos con espaciado mínimo de 45 ms entre escrituras HID.
                    // JAMÁS envía ráfagas dobles de 0x01 ni resetea el IMU cada 4s cuando 0x30 ya fluye,
                    // evitando el bloqueo L2CAP/UART (`HidBth Event 2`) específico del Joy-Con (R).
                    if jc.recovery_step == 1 && jc.last_write_at.elapsed() >= Duration::from_millis(45) {
                        send_enable_imu(&jc.dev, &mut jc.pkt_num);
                        jc.last_write_at = Instant::now();
                        jc.recovery_step = 2;
                    } else if jc.recovery_step == 2
                        && jc.last_write_at.elapsed() >= Duration::from_millis(45)
                    {
                        send_full_report_mode(&jc.dev, &mut jc.pkt_num);
                        let now_w = Instant::now();
                        jc.last_write_at = now_w;
                        jc.last_recovery_at = now_w;
                        jc.recovery_step = 0;
                    } else if jc.recovery_step == 0
                        && jc.last_write_at.elapsed() >= Duration::from_millis(25)
                    {
                        if let Ok(mut hap) = self.pending_haptic[idx].lock() {
                            if let Some(amp) = hap.take() {
                                send_rumble(&jc.dev, &mut jc.pkt_num, amp);
                                let now_w = Instant::now();
                                jc.last_write_at = now_w;
                                jc.rumble_stop_at = Some(now_w + Duration::from_millis(65));
                            }
                        }
                        if let Some(stop_time) = jc.rumble_stop_at {
                            if Instant::now() >= stop_time
                                && jc.last_write_at.elapsed() >= Duration::from_millis(25)
                            {
                                send_rumble(&jc.dev, &mut jc.pkt_num, 0.0);
                                jc.last_write_at = Instant::now();
                                jc.rumble_stop_at = None;
                            }
                        }
                    }

                    loop {
                        match jc.dev.read(&mut buf) {
                            Ok(0) => {
                                jc.consecutive_read_errors = 0;
                                break;
                            }
                            Ok(len) => {
                                any_activity = true;
                                let now = Instant::now();
                                jc.last_packet_at = now;
                                jc.consecutive_read_errors = 0;

                                // Si el mando cayó a modo básico 0x3F (< 49 bytes), contamos varios paquetes
                                // y agendamos recuperación espaciada (con enfriamiento de 900 ms para no ametrallar
                                // al Joy-Con R con paquetes 0x3F acumulados en el buffer de Windows).
                                if buf[0] == 0x3F || len < 49 {
                                    jc.consecutive_basic_0x3f =
                                        jc.consecutive_basic_0x3f.saturating_add(1);
                                    if jc.consecutive_basic_0x3f >= 6
                                        && jc.recovery_step == 0
                                        && jc.last_recovery_at.elapsed()
                                            >= Duration::from_millis(900)
                                    {
                                        jc.recovery_step = 1;
                                        jc.consecutive_basic_0x3f = 0;
                                    }
                                    continue;
                                }

                                jc.consecutive_basic_0x3f = 0;

                                if let Some(parsed) =
                                    parse_joycon_report(&buf[..len], is_right, &jc.cal)
                                {
                                    if jc.stick_warmup_samples < 24 {
                                        if (900..=3200).contains(&parsed.raw_stick_x)
                                            && (900..=3200).contains(&parsed.raw_stick_y)
                                        {
                                            jc.stick_warmup_sum[0] += parsed.raw_stick_x as f32;
                                            jc.stick_warmup_sum[1] += parsed.raw_stick_y as f32;
                                            jc.stick_warmup_samples += 1;
                                            if jc.stick_warmup_samples == 24 {
                                                jc.cal.stick.center_x =
                                                    jc.stick_warmup_sum[0] / 24.0;
                                                jc.cal.stick.center_y =
                                                    jc.stick_warmup_sum[1] / 24.0;
                                            }
                                        }
                                    }

                                    if parsed.has_imu_frame {
                                        let valid_count =
                                            parsed.imu_samples.iter().filter(|s| s.valid).count();

                                        if valid_count > 0 {
                                            jc.consecutive_zero_imu = 0;
                                            let pkt_dt = jc
                                                .last_valid_imu_at
                                                .map(|prev| {
                                                    now.duration_since(prev)
                                                        .as_secs_f32()
                                                        .clamp(0.003, 0.045)
                                                })
                                                .unwrap_or(0.015);
                                            jc.last_valid_imu_at = Some(now);

                                            let sub_dt = pkt_dt / (valid_count as f32);
                                            for sample in &parsed.imu_samples {
                                                if sample.valid {
                                                    jc.fusion.update(
                                                        sample.accel_g,
                                                        sample.gyro_rads,
                                                        sub_dt,
                                                    );
                                                }
                                            }

                                            if !jc.initial_yaw_synced {
                                                let head_rot = self
                                                    .head_rot_ref
                                                    .lock()
                                                    .map(|g| *g)
                                                    .unwrap_or([1.0, 0.0, 0.0, 0.0]);
                                                jc.fusion.recenter_to_head(head_rot);
                                                jc.initial_yaw_synced = true;
                                            }
                                        } else {
                                            // Solo reactiva el IMU si lleva >= 20 paquetes 0x30 seguidos en cero
                                            // y respetando el enfriamiento de 900 ms.
                                            jc.consecutive_zero_imu =
                                                jc.consecutive_zero_imu.saturating_add(1);
                                            if jc.consecutive_zero_imu >= 20
                                                && jc.recovery_step == 0
                                                && jc.last_recovery_at.elapsed()
                                                    >= Duration::from_millis(900)
                                            {
                                                jc.recovery_step = 1;
                                                jc.consecutive_zero_imu = 0;
                                            }
                                        }
                                    }

                                    if parsed.btn_recenter && !jc.was_recenter_pressed {
                                        self.head_recenter_requested.store(true, Ordering::Relaxed);
                                        let head_rot = self
                                            .head_rot_ref
                                            .lock()
                                            .map(|g| *g)
                                            .unwrap_or([1.0, 0.0, 0.0, 0.0]);
                                        jc.fusion.recenter_to_head(head_rot);
                                        if (900..=3200).contains(&parsed.raw_stick_x)
                                            && (900..=3200).contains(&parsed.raw_stick_y)
                                        {
                                            jc.cal.stick.center_x = parsed.raw_stick_x as f32;
                                            jc.cal.stick.center_y = parsed.raw_stick_y as f32;
                                        }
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
                            Err(_) => {
                                jc.consecutive_read_errors =
                                    jc.consecutive_read_errors.saturating_add(1);
                                if jc.consecutive_read_errors >= 16 {
                                    disconnected = true;
                                }
                                break;
                            }
                        }
                    }

                    if jc.last_packet_at.elapsed() > Duration::from_secs(6) {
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
