use hidapi::HidDevice;
use std::thread;
use std::time::Duration;

pub const NINTENDO_VID: u16 = 0x057E;
pub const JOYCON_L_PID: u16 = 0x2006;
pub const JOYCON_R_PID: u16 = 0x2007;

// Vibración neutra obligatoria en los paquetes de salida de Nintendo Switch
pub const NEUTRAL_RUMBLE: [u8; 8] = [0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40];

#[derive(Clone, Copy)]
pub struct ImuCalibration {
    pub gyro_offset: [f32; 3],
    pub gyro_scale: [f32; 3],
    pub accel_offset: [f32; 3],
    pub accel_scale: [f32; 3],
}

impl Default for ImuCalibration {
    fn default() -> Self {
        Self {
            gyro_offset: [0.0; 3],
            gyro_scale: [0.00122173; 3], // ~0.07 deg/s por LSB -> rad/s
            accel_offset: [0.0; 3],
            accel_scale: [1.0 / 4096.0; 3], // 4096 LSB = 1G
        }
    }
}

#[derive(Clone, Copy)]
pub struct RawImuSample {
    pub accel_g: [f32; 3],
    pub gyro_rads: [f32; 3],
}

pub struct ParsedJoyConPacket {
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

/// Envía un pulso de vibración HD Rumble (o vibración neutra para detener).
/// En Windows HID, todos los Output Reports del Joy-Con deben medir 49 bytes.
pub fn send_rumble(dev: &HidDevice, pkt_num: &mut u8, amplitude: f32) {
    let mut buf = [0u8; 49];
    buf[0] = 0x10; // Reporte rápido de solo vibración
    buf[1] = *pkt_num & 0x0F;
    *pkt_num = pkt_num.wrapping_add(1);

    if amplitude <= 0.05 {
        buf[2..10].copy_from_slice(&NEUTRAL_RUMBLE);
    } else {
        // Frecuencia ~160 Hz con amplitud escalada para sensación táctil VR limpia
        let amp_byte = (0x40 + (amplitude.clamp(0.0, 1.0) * 52.0) as u8).min(0x74);
        let pattern = [0x74, 0x00, amp_byte, 0x40, 0x74, 0x00, amp_byte, 0x40];
        buf[2..10].copy_from_slice(&pattern);
    }
    let _ = dev.write(&buf);
}

pub fn initialize_joycon(dev: &HidDevice, pkt_num: &mut u8) -> ImuCalibration {
    let _ = dev.set_blocking_mode(true);
    let cal = read_spi_imu_calibration(dev, pkt_num).unwrap_or_default();

    send_subcommand(dev, pkt_num, 0x40, &[0x01]); // Activar IMU 6 ejes
    thread::sleep(Duration::from_millis(20));
    send_subcommand(dev, pkt_num, 0x48, &[0x01]); // Activar vibración HD Rumble
    thread::sleep(Duration::from_millis(20));
    send_subcommand(dev, pkt_num, 0x30, &[0x01]); // LED fijo de Jugador 1
    thread::sleep(Duration::from_millis(20));
    send_subcommand(dev, pkt_num, 0x03, &[0x30]); // Modo 0x30 completo a 60 Hz (3 muestras = 200 Hz)
    thread::sleep(Duration::from_millis(10));

    let _ = dev.set_blocking_mode(false);
    cal
}

fn read_spi_imu_calibration(dev: &HidDevice, pkt_num: &mut u8) -> Option<ImuCalibration> {
    // Primero intentamos leer calibración de fábrica en SPI 0x6020 (24 bytes)
    send_subcommand(dev, pkt_num, 0x10, &[0x20, 0x60, 0x00, 0x00, 24]);

    let mut buf = [0u8; 64];
    for _ in 0..20 {
        if let Ok(len) = dev.read_timeout(&mut buf, 30) {
            if len >= 44 && buf[0] == 0x21 && buf[14] == 0x10 && buf[15] == 0x20 && buf[16] == 0x60 {
                let spi = &buf[20..44];
                let i16_at = |i: usize| i16::from_le_bytes([spi[i], spi[i + 1]]) as f32;

                let acc_orig = [i16_at(0), i16_at(2), i16_at(4)];
                let acc_sens = [i16_at(6), i16_at(8), i16_at(10)];
                let gyr_orig = [i16_at(12), i16_at(14), i16_at(16)];
                let gyr_sens = [i16_at(18), i16_at(20), i16_at(22)];

                let deg_to_rad = std::f32::consts::PI / 180.0;
                return Some(ImuCalibration {
                    accel_offset: acc_orig,
                    accel_scale: [
                        1.0 / (acc_sens[0] - acc_orig[0]).abs().max(1000.0),
                        1.0 / (acc_sens[1] - acc_orig[1]).abs().max(1000.0),
                        1.0 / (acc_sens[2] - acc_orig[2]).abs().max(1000.0),
                    ],
                    gyro_offset: gyr_orig,
                    gyro_scale: [
                        (936.0 * deg_to_rad) / (gyr_sens[0] - gyr_orig[0]).abs().max(5000.0),
                        (936.0 * deg_to_rad) / (gyr_sens[1] - gyr_orig[1]).abs().max(5000.0),
                        (936.0 * deg_to_rad) / (gyr_sens[2] - gyr_orig[2]).abs().max(5000.0),
                    ],
                });
            }
        }
    }
    None
}

pub fn parse_report_0x30(
    buf: &[u8],
    is_right: bool,
    cal: &ImuCalibration,
) -> Option<ParsedJoyConPacket> {
    if buf.len() < 49 || buf[0] != 0x30 {
        return None;
    }

    let (trigger, grip, btn_primary, btn_secondary, btn_system, btn_stick, btn_recenter, stick_bytes) =
        if is_right {
            let b = buf[3];
            let s = buf[4];
            (
                if (b & 0x80) != 0 { 1.0 } else { 0.0 }, // ZR -> Trigger
                if (b & 0x40) != 0 { 1.0 } else { 0.0 }, // R  -> Grip
                (b & 0x04) != 0,                         // B  -> Botón A en Oculus
                (b & 0x08) != 0,                         // A  -> Botón B en Oculus
                (s & 0x02) != 0,                         // +  -> Menú / Sistema
                (s & 0x04) != 0,                         // Click Stick Derecho
                (s & 0x10) != 0,                         // Home -> Recentrar mano derecha
                &buf[9..12],
            )
        } else {
            let b = buf[5];
            let s = buf[4];
            (
                if (b & 0x80) != 0 { 1.0 } else { 0.0 }, // ZL -> Trigger
                if (b & 0x40) != 0 { 1.0 } else { 0.0 }, // L  -> Grip
                (b & 0x01) != 0,                         // Abajo -> Botón X en Oculus
                (b & 0x08) != 0,                         // Izq   -> Botón Y en Oculus
                (s & 0x01) != 0,                         // -     -> Menú / Sistema
                (s & 0x08) != 0,                         // Click Stick Izquierdo
                (s & 0x20) != 0,                         // Capture -> Recentrar mano izquierda
                &buf[6..9],
            )
        };

    let raw_x = (stick_bytes[0] as u16) | (((stick_bytes[1] & 0x0F) as u16) << 8);
    let raw_y = ((stick_bytes[1] >> 4) as u16) | ((stick_bytes[2] as u16) << 4);
    let norm_axis = |v: u16| -> f32 {
        let n = ((v as f32 - 2048.0) / 1350.0).clamp(-1.0, 1.0);
        if n.abs() < 0.14 {
            0.0
        } else {
            n
        }
    };

    let parse_sample = |offset: usize| -> RawImuSample {
        let i16_le = |o: usize| i16::from_le_bytes([buf[offset + o], buf[offset + o + 1]]) as f32;
        let ax = (i16_le(0) - cal.accel_offset[0]) * cal.accel_scale[0];
        let ay = (i16_le(2) - cal.accel_offset[1]) * cal.accel_scale[1];
        let az = (i16_le(4) - cal.accel_offset[2]) * cal.accel_scale[2];

        let gx = (i16_le(6) - cal.gyro_offset[0]) * cal.gyro_scale[0];
        let gy = (i16_le(8) - cal.gyro_offset[1]) * cal.gyro_scale[1];
        let gz = (i16_le(10) - cal.gyro_offset[2]) * cal.gyro_scale[2];

        // Conversión a ejes SteamVR (+X derecha, +Y arriba, -Z frente)
        if is_right {
            RawImuSample {
                accel_g: [ay, -az, -ax],
                gyro_rads: [gy, -gz, -gx],
            }
        } else {
            RawImuSample {
                accel_g: [-ay, az, -ax],
                gyro_rads: [-gy, gz, -gx],
            }
        }
    };

    Some(ParsedJoyConPacket {
        stick_x: norm_axis(raw_x),
        stick_y: norm_axis(raw_y),
        trigger,
        grip,
        btn_primary,
        btn_secondary,
        btn_system,
        btn_stick,
        btn_recenter,
        imu_samples: [parse_sample(13), parse_sample(25), parse_sample(37)],
    })
}
