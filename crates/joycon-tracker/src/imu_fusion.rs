// crates/joycon-tracker/src/imu_fusion.rs
pub struct ImuFusion {
    q: [f32; 4],
    dynamic_bias: [f32; 3],
    gyro_avg: [f32; 3],
    still_samples: u32,
    total_samples: u32,
    gravity_initialized: bool,
    yaw_offset: f32,
}

impl ImuFusion {
    pub fn new() -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            dynamic_bias: [0.0; 3],
            gyro_avg: [0.0; 3],
            still_samples: 0,
            total_samples: 0,
            gravity_initialized: false,
            yaw_offset: 0.0,
        }
    }

    pub fn update(&mut self, accel_g: [f32; 3], gyro_rads: [f32; 3], dt: f32) {
        let acc_norm =
            (accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]).sqrt();

        if self.total_samples == 0 {
            self.gyro_avg = gyro_rads;
        } else {
            for i in 0..3 {
                self.gyro_avg[i] = self.gyro_avg[i] * 0.90 + gyro_rads[i] * 0.10;
            }
        }
        self.total_samples = self.total_samples.saturating_add(1);

        // Inicialización instantánea de inclinación (pitch/roll) con la gravedad real en el frame #1
        if !self.gravity_initialized && (0.70..1.30).contains(&acc_norm) {
            let ax = accel_g[0] / acc_norm;
            let ay = accel_g[1] / acc_norm;
            let az = accel_g[2] / acc_norm;
            // Alinea el eje +Y local con el vector de gravedad medido (ax, ay, az)
            self.q = quat_from_two_unit_vecs([ax, ay, az], [0.0, 1.0, 0.0]);
            self.gravity_initialized = true;
        }

        let dx = gyro_rads[0] - self.gyro_avg[0];
        let dy = gyro_rads[1] - self.gyro_avg[1];
        let dz = gyro_rads[2] - self.gyro_avg[2];
        let gyro_jitter = (dx * dx + dy * dy + dz * dz).sqrt();

        let avg_mag = (self.gyro_avg[0] * self.gyro_avg[0]
            + self.gyro_avg[1] * self.gyro_avg[1]
            + self.gyro_avg[2] * self.gyro_avg[2])
            .sqrt();

        // Calibración continua del bias cuando la mano está en reposo (sin congelar movimientos suaves)
        if gyro_jitter < 0.04 && avg_mag < 0.45 && (0.80..1.20).contains(&acc_norm) {
            self.still_samples = self.still_samples.saturating_add(1);
            let alpha = if self.total_samples < 40 || self.still_samples > 35 {
                0.05
            } else {
                0.01
            };
            for i in 0..3 {
                self.dynamic_bias[i] = self.dynamic_bias[i] * (1.0 - alpha) + self.gyro_avg[i] * alpha;
            }
        } else {
            self.still_samples = 0;
        }

        let mut wx = gyro_rads[0] - self.dynamic_bias[0];
        let mut wy = gyro_rads[1] - self.dynamic_bias[1];
        let mut wz = gyro_rads[2] - self.dynamic_bias[2];

        // Corrección suave de inclinación con el acelerómetro (mantiene el mando siempre nivelado con el suelo)
        if (0.75..1.25).contains(&acc_norm) {
            let ax = accel_g[0] / acc_norm;
            let ay = accel_g[1] / acc_norm;
            let az = accel_g[2] / acc_norm;

            // Vector +Y del mundo proyectado al marco local del mando: R(q)^T * [0, 1, 0]
            let [w, x, y, z] = self.q;
            let vx = 2.0 * (x * y + w * z);
            let vy = w * w - x * x + y * y - z * z;
            let vz = 2.0 * (y * z - w * x);

            let kp = 2.5;
            wx += kp * (ay * vz - az * vy);
            wy += kp * (az * vx - ax * vz);
            wz += kp * (ax * vy - ay * vx);
        }

        let [w, x, y, z] = self.q;
        let half_dt = 0.5 * dt;
        let nw = w + (-x * wx - y * wy - z * wz) * half_dt;
        let nx = x + (w * wx + y * wz - z * wy) * half_dt;
        let ny = y + (w * wy - x * wz + z * wx) * half_dt;
        let nz = z + (w * wz + x * wy - y * wx) * half_dt;

        let inv_len = 1.0 / (nw * nw + nx * nx + ny * ny + nz * nz).sqrt();
        self.q = [nw * inv_len, nx * inv_len, ny * inv_len, nz * inv_len];
    }

    pub fn recenter_to_head(&mut self, head_rot: [f64; 4]) {
        let avg_mag = (self.gyro_avg[0] * self.gyro_avg[0]
            + self.gyro_avg[1] * self.gyro_avg[1]
            + self.gyro_avg[2] * self.gyro_avg[2])
            .sqrt();
        if self.total_samples > 5 && avg_mag < 0.45 {
            self.dynamic_bias = self.gyro_avg;
        }
        let head_yaw = extract_yaw(&[
            head_rot[0] as f32,
            head_rot[1] as f32,
            head_rot[2] as f32,
            head_rot[3] as f32,
        ]);
        let ctrl_yaw = extract_yaw(&self.q);
        self.yaw_offset = head_yaw - ctrl_yaw;
    }

    pub fn orientation(&self) -> [f64; 4] {
        let half = self.yaw_offset * 0.5;
        let q_yaw = [half.cos(), 0.0, half.sin(), 0.0];
        let r = quat_mul(q_yaw, self.q);
        [r[0] as f64, r[1] as f64, r[2] as f64, r[3] as f64]
    }
}

/// Calcula el cuaternión de rotación mínima que lleva el vector unitario `from` hacia `to`
fn quat_from_two_unit_vecs(from: [f32; 3], to: [f32; 3]) -> [f32; 4] {
    let dot = from[0] * to[0] + from[1] * to[1] + from[2] * to[2];
    if dot < -0.9999 {
        return [0.0, 0.0, 0.0, 1.0];
    }
    let cx = from[1] * to[2] - from[2] * to[1];
    let cy = from[2] * to[0] - from[0] * to[2];
    let cz = from[0] * to[1] - from[1] * to[0];
    let w = 1.0 + dot;
    let inv = 1.0 / (w * w + cx * cx + cy * cy + cz * cz).sqrt();
    [w * inv, cx * inv, cy * inv, cz * inv]
}

fn extract_yaw(q: &[f32; 4]) -> f32 {
    let [w, x, y, z] = *q;
    let fwd_x = -2.0 * (x * z + w * y);
    let fwd_z = -(w * w - x * x - y * y + z * z);
    fwd_x.atan2(-fwd_z)
}

pub fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}
