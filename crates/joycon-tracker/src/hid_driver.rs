use hidapi::HidDevice;
use std::thread;
use std::time::Duration;

pub const NINTENDO_VID: u16 = 0x057E;
pub const JOYCON_L_PID: u16 = 0x2006;
pub const JOYCON_R_PID: u16 = 0x2007;

pub const NEUTRAL_RUMBLE: [u8; 8] = [0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40];

#[derive(Clone, Copy)]
pub struct StickCalibration {
    pub center_x: f32,
    pub center_y: f32,
    pub min_dx: f32,
    pub max_dx: f32,
    pub min_dy: f32,
    pub max_dy: f32,
}

impl Default for StickCalibration {
    fn default() -> Self {
        Self {
            center_x: 2048.0,
            center_y: 2048.0,
            min_dx: 1350.0,
            max_dx: 1350.0,
            min_dy: 1350.0,
            max_dy: 1350.0,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct JoyConCalibration {
    pub imu: ImuCalibration,
    pub stick: StickCalibration,
}

#[derive(Clone, Copy)]
pub struct ImuCalibration {
    pub gyro_offset: [f32; 3],
    pub gyro_scale: [f32; 3],
    pub accel_offset: [f32; 3],
    pub accel_scale: [f32; 3],
}

impl Default for ImuCalibration {
    fn default() -> Self {
        let deg_to_rad = std::f32::consts::PI / 180.0;
        Self {
            gyro_offset: [0.0; 3],
            gyro_scale: [(936.0 * deg_to_rad) / 15335.0; 3],
            accel_offset: [0.0; 3],
            accel_scale: [1.0 / 4096.0; 3], // 4096 LSB = 1.0 G (16384 = rango 4G)
        }
    }
}

#[derive(Clone, Copy)]
pub struct RawImuSample {
    pub valid: bool,
    pub accel_g: [f32; 3],
    pub gyro_rads: [f32; 3],
}

pub struct ParsedJoyConPacket {
    pub has_imu_frame: bool,
    pub raw_stick_x: u16,
    pub raw_stick_y: u16,
    pub stick_x: f32,
    pub stick_y: f32,
    pub trigger: f32,
    pub grip: f32,
    pub btn_primary: bool,
    pub btn_secondary: bool,
    pub btn_system: bool,
    pub btn_stick: bool,
    pub btn_recenter: bool,
    pub imu_samples: [RawImuSample; 3],
}

pub fn send_subcommand(dev: &HidDevice, pkt_num: &mut u8, subcmd: u8, args: &[u8]) {
    let mut buf = [0u8; 49];
    buf[0] = 0x01;
    buf[1] = *pkt_num & 0x0F;
    *pkt_num = pkt_num.wrapping_add(1);
    buf[2..10].copy_from_slice(&NEUTRAL_RUMBLE);
    buf[10] = subcmd;
    let copy_len = args.len().min(38);
    buf[11..11 + copy_len].copy_from_slice(&args[..copy_len]);
    let _ = dev.write(&buf);
}

pub fn send_rumble(dev: &HidDevice, pkt_num: &mut u8, amplitude: f32) {
    let mut buf = [0u8; 49];
    buf[0] = 0x10;
    buf[1] = *pkt_num & 0x0F;
    *pkt_num = pkt_num.wrapping_add(1);

    if amplitude <= 0.05 {
        buf[2..10].copy_from_slice(&NEUTRAL_RUMBLE);
    } else {
        let amp_byte = (0x40 + (amplitude.clamp(0.0, 1.0) * 52.0) as u8).min(0x74);
        let pattern = [0x74, 0x00, amp_byte, 0x40, 0x74, 0x00, amp_byte, 0x40];
        buf[2..10].copy_from_slice(&pattern);
    }
    let _ = dev.write(&buf);
}

/// Paso 1 de reactivación suave del IMU (debe espaciarse >= 40 ms respecto a `send_full_report_mode`
/// para no saturar el bus UART/NFC del chip Broadcom del Joy-Con Derecho).
pub fn send_enable_imu(dev: &HidDevice, pkt_num: &mut u8) {
    send_subcommand(dev, pkt_num, 0x40, &[0x01]);
}

/// Paso 2 de reactivación suave del modo completo 0x30 a 60 Hz (200 Hz IMU sub-frames).
pub fn send_full_report_mode(dev: &HidDevice, pkt_num: &mut u8) {
    send_subcommand(dev, pkt_num, 0x03, &[0x30]);
}

fn read_spi_range(dev: &HidDevice, pkt_num: &mut u8, addr: u32, len: u8) -> Option<Vec<u8>> {
    let _ = dev.set_blocking_mode(false);
    let mut flush = [0u8; 64];
    while let Ok(n) = dev.read(&mut flush) {
        if n == 0 {
            break;
        }
    }
    let _ = dev.set_blocking_mode(true);

    let addr_le = addr.to_le_bytes();
    send_subcommand(
        dev,
        pkt_num,
        0x10,
        &[addr_le[0], addr_le[1], addr_le[2], addr_le[3], len],
    );

    let mut buf = [0u8; 64];
    for _ in 0..12 {
        if let Ok(n) = dev.read_timeout(&mut buf, 20) {
            if n >= (20 + len as usize)
                && buf[0] == 0x21
                && buf[14] == 0x10
                && buf[15..19] == addr_le
            {
                thread::sleep(Duration::from_millis(35));
                return Some(buf[20..20 + len as usize].to_vec());
            }
        }
    }
    thread::sleep(Duration::from_millis(35));
    None
}

fn parse_imu_spi_bytes(spi: &[u8]) -> ImuCalibration {
    let i16_at = |i: usize| i16::from_le_bytes([spi[i], spi[i + 1]]);
    let acc_orig = [i16_at(0), i16_at(2), i16_at(4)];
    let acc_sens = [i16_at(6), i16_at(8), i16_at(10)];
    let gyr_orig = [i16_at(12), i16_at(14), i16_at(16)];
    let gyr_sens = [i16_at(18), i16_at(20), i16_at(22)];

    // En mandos compatibles ("Wireless Gamepad") donde acc_sens == 16384 y gyr_sens == 15335
    // idénticos en los 3 ejes, el firmware interno ya resta los offsets crudos antes de enviar 0x30.
    let is_precalibrated_clone = acc_sens == [16384, 16384, 16384] && gyr_sens == [15335, 15335, 15335];

    let deg_to_rad = std::f32::consts::PI / 180.0;
    if is_precalibrated_clone {
        ImuCalibration {
            accel_offset: [0.0; 3],
            // En SPI de Switch, acc_sens (16384) representa el rango de 4.0 G -> 1G = 4096 LSB
            accel_scale: [4.0 / 16384.0; 3],
            gyro_offset: [0.0; 3],
            gyro_scale: [(936.0 * deg_to_rad) / 15335.0; 3],
        }
    } else {
        let ao = [acc_orig[0] as f32, acc_orig[1] as f32, acc_orig[2] as f32];
        let asens = [acc_sens[0] as f32, acc_sens[1] as f32, acc_sens[2] as f32];
        let go = [gyr_orig[0] as f32, gyr_orig[1] as f32, gyr_orig[2] as f32];
        let gsens = [gyr_sens[0] as f32, gyr_sens[1] as f32, gyr_sens[2] as f32];
        ImuCalibration {
            accel_offset: ao,
            // Fórmula oficial Nintendo (dekuNukem): 4.0 G / (acc_sens - acc_orig)
            accel_scale: [
                4.0 / (asens[0] - ao[0]).abs().max(4000.0),
                4.0 / (asens[1] - ao[1]).abs().max(4000.0),
                4.0 / (asens[2] - ao[2]).abs().max(4000.0),
            ],
            gyro_offset: go,
            gyro_scale: [
                (936.0 * deg_to_rad) / (gsens[0] - go[0]).abs().max(5000.0),
                (936.0 * deg_to_rad) / (gsens[1] - go[1]).abs().max(5000.0),
                (936.0 * deg_to_rad) / (gsens[2] - go[2]).abs().max(5000.0),
            ],
        }
    }
}

fn parse_stick_spi_bytes(b: &[u8], is_right: bool) -> Option<StickCalibration> {
    if b.len() < 9 {
        return None;
    }
    let d0 = (((b[1] as u16) << 8) & 0x0F00) | (b[0] as u16);
    let d1 = ((b[2] as u16) << 4) | ((b[1] as u16) >> 4);
    let d2 = (((b[4] as u16) << 8) & 0x0F00) | (b[3] as u16);
    let d3 = ((b[5] as u16) << 4) | ((b[4] as u16) >> 4);
    let d4 = (((b[7] as u16) << 8) & 0x0F00) | (b[6] as u16);
    let d5 = ((b[8] as u16) << 4) | ((b[7] as u16) >> 4);

    let (cx, cy, min_x, max_x, min_y, max_y) = if is_right {
        (d0, d1, d2, d4, d3, d5)
    } else {
        (d2, d3, d4, d0, d5, d1)
    };

    if !(1100..=3000).contains(&cx) || !(1100..=3000).contains(&cy) {
        return None;
    }

    Some(StickCalibration {
        center_x: cx as f32,
        center_y: cy as f32,
        min_dx: (min_x as f32).max(600.0),
        max_dx: (max_x as f32).max(600.0),
        min_dy: (min_y as f32).max(600.0),
        max_dy: (max_y as f32).max(600.0),
    })
}

pub fn initialize_joycon(dev: &HidDevice, pkt_num: &mut u8, is_right: bool) -> JoyConCalibration {
    // Pausa inicial tras abrir el handle Bluetooth para que Windows HidBth y el coprocesador
    // NFC/IR del Joy-Con (R) estabilicen el canal L2CAP antes de recibir subcomandos 0x01.
    thread::sleep(Duration::from_millis(65));

    let imu_cal = read_spi_range(dev, pkt_num, 0x8026, 26)
        .filter(|d| d[0] == 0xB2 && d[1] == 0xA1)
        .map(|d| parse_imu_spi_bytes(&d[2..26]))
        .or_else(|| read_spi_range(dev, pkt_num, 0x6020, 24).map(|d| parse_imu_spi_bytes(&d)))
        .unwrap_or_default();

    let (user_stick_addr, factory_stick_addr) = if is_right {
        (0x801Bu32, 0x6046u32)
    } else {
        (0x8010u32, 0x603Du32)
    };

    let stick_cal = read_spi_range(dev, pkt_num, user_stick_addr, 11)
        .filter(|d| d[0] == 0xB2 && d[1] == 0xA1)
        .and_then(|d| parse_stick_spi_bytes(&d[2..11], is_right))
        .or_else(|| {
            read_spi_range(dev, pkt_num, factory_stick_addr, 9)
                .and_then(|d| parse_stick_spi_bytes(&d, is_right))
        })
        .unwrap_or_default();

    // Espaciado >= 40 ms entre subcomandos 0x01 (obligatorio para Joy-Con R / BCM20734 + UART NFC/IR)
    send_subcommand(dev, pkt_num, 0x40, &[0x01]);
    thread::sleep(Duration::from_millis(40));
    send_subcommand(dev, pkt_num, 0x03, &[0x30]);
    thread::sleep(Duration::from_millis(40));
    // Fija LED de jugador sólido (LED 1 = Izq, LED 2 = Der) para salir del parpadeo de búsqueda
    let led_mask = if is_right { 0x02 } else { 0x01 };
    send_subcommand(dev, pkt_num, 0x30, &[led_mask]);
    thread::sleep(Duration::from_millis(40));
    send_subcommand(dev, pkt_num, 0x48, &[0x01]);
    thread::sleep(Duration::from_millis(25));

    let _ = dev.set_blocking_mode(false);
    JoyConCalibration {
        imu: imu_cal,
        stick: stick_cal,
    }
}

pub fn parse_joycon_report(
    buf: &[u8],
    is_right: bool,
    cal: &JoyConCalibration,
) -> Option<ParsedJoyConPacket> {
    // Aceptamos tanto `0x30` (modo completo 60Hz + 3 muestras IMU) como `0x21` (respuesta a subcomando,
    // que comparte exactamente los mismos bytes 0..13 de botones/joystick pero lleva ACK en 13..49).
    if buf.len() < 49 || (buf[0] != 0x30 && buf[0] != 0x21) {
        return None;
    }
    let has_imu_frame = buf[0] == 0x30;

    let (trigger, grip, btn_primary, btn_secondary, btn_system, btn_stick, btn_recenter, stick_bytes) =
        if is_right {
            let b = buf[3];
            let s = buf[4];
            (
                if (b & 0x80) != 0 { 1.0 } else { 0.0 },
                if (b & 0x40) != 0 { 1.0 } else { 0.0 },
                (b & 0x04) != 0,
                (b & 0x08) != 0,
                (s & 0x02) != 0,
                (s & 0x04) != 0,
                (s & 0x10) != 0,
                &buf[9..12],
            )
        } else {
            let b = buf[5];
            let s = buf[4];
            (
                if (b & 0x80) != 0 { 1.0 } else { 0.0 },
                if (b & 0x40) != 0 { 1.0 } else { 0.0 },
                (b & 0x01) != 0,
                (b & 0x08) != 0,
                (s & 0x01) != 0,
                (s & 0x08) != 0,
                (s & 0x20) != 0,
                &buf[6..9],
            )
        };

    let raw_x = (stick_bytes[0] as u16) | (((stick_bytes[1] & 0x0F) as u16) << 8);
    let raw_y = ((stick_bytes[1] >> 4) as u16) | ((stick_bytes[2] as u16) << 4);

    let dx = raw_x as f32 - cal.stick.center_x;
    let dy = raw_y as f32 - cal.stick.center_y;
    let nx = if dx >= 0.0 {
        (dx / cal.stick.max_dx).clamp(0.0, 1.0)
    } else {
        (dx / cal.stick.min_dx).clamp(-1.0, 0.0)
    };
    let ny = if dy >= 0.0 {
        (dy / cal.stick.max_dy).clamp(0.0, 1.0)
    } else {
        (dy / cal.stick.min_dy).clamp(-1.0, 0.0)
    };

    let deadzone = 0.24f32;
    let mag = (nx * nx + ny * ny).sqrt();
    let (stick_x, stick_y) = if mag <= deadzone {
        (0.0, 0.0)
    } else {
        let scaled = ((mag - deadzone) / (1.0 - deadzone)).min(1.0) / mag;
        (nx * scaled, ny * scaled)
    };

    let imu = &cal.imu;
    let parse_sample = |offset: usize| -> RawImuSample {
        let i16_raw = |o: usize| i16::from_le_bytes([buf[offset + o], buf[offset + o + 1]]);
        let (rx, ry, rz) = (i16_raw(0), i16_raw(2), i16_raw(4));
        let (rgx, rgy, rgz) = (i16_raw(6), i16_raw(8), i16_raw(10));

        // Slot vacío o IMU dormido en este sub-frame
        if rx == 0 && ry == 0 && rz == 0 && rgx == 0 && rgy == 0 && rgz == 0 {
            return RawImuSample {
                valid: false,
                accel_g: [0.0; 3],
                gyro_rads: [0.0; 3],
            };
        }

        let ax = (rx as f32 - imu.accel_offset[0]) * imu.accel_scale[0];
        let ay = (ry as f32 - imu.accel_offset[1]) * imu.accel_scale[1];
        let az = (rz as f32 - imu.accel_offset[2]) * imu.accel_scale[2];

        let gx = (rgx as f32 - imu.gyro_offset[0]) * imu.gyro_scale[0];
        let gy = (rgy as f32 - imu.gyro_offset[1]) * imu.gyro_scale[1];
        let gz = (rgz as f32 - imu.gyro_offset[2]) * imu.gyro_scale[2];

        if is_right {
            RawImuSample {
                valid: true,
                accel_g: [ay, -az, -ax],
                gyro_rads: [gy, -gz, -gx],
            }
        } else {
            RawImuSample {
                valid: true,
                accel_g: [-ay, az, -ax],
                gyro_rads: [-gy, gz, -gx],
            }
        }
    };

    let empty_imu = RawImuSample {
        valid: false,
        accel_g: [0.0; 3],
        gyro_rads: [0.0; 3],
    };
    let imu_samples = if has_imu_frame {
        [parse_sample(13), parse_sample(25), parse_sample(37)]
    } else {
        [empty_imu, empty_imu, empty_imu]
    };

    Some(ParsedJoyConPacket {
        has_imu_frame,
        raw_stick_x: raw_x,
        raw_stick_y: raw_y,
        stick_x,
        stick_y,
        trigger,
        grip,
        btn_primary,
        btn_secondary,
        btn_system,
        btn_stick,
        btn_recenter,
        imu_samples,
    })
}
