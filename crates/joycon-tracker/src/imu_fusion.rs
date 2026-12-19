// crates/joycon-tracker/src/imu_fusion.rs
pub struct ImuFusion {
    q: [f32; 4],            // Cuaternión actual [w, x, y, z] en espacio del mundo
    dynamic_bias: [f32; 3], // Deriva residual aprendida cuando dejas la mano quieta
    yaw_offset: f32,        // Ángulo horizontal para alinear la mano con tu mirada (iPhone)
}

impl ImuFusion {
    pub fn new() -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            dynamic_bias: [0.0; 3],
            yaw_offset: 0.0,
        }
    }

    /// Actualiza la orientación con una sub-muestra (dt = 0.005 s = 200 Hz)
    pub fn update(&mut self, accel_g: [f32; 3], gyro_rads: [f32; 3], dt: f32) {
        let acc_norm = (accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] + accel_g[2] * accel_g[2]).sqrt();
        let gyr_norm = (gyro_rads[0] * gyro_rads[0] + gyro_rads[1] * gyro_rads[1] + gyro_rads[2] * gyro_rads[2]).sqrt();

        // 1. Autocalibración en reposo (elimina el drift lento del giroscopio)
        if gyr_norm < 0.045 && (acc_norm - 1.0).abs() < 0.08 {
            for i in 0..3 {
                self.dynamic_bias[i] = self.dynamic_bias[i] * 0.995 + gyro_rads[i] * 0.005;
            }
        }

        let mut wx = gyro_rads[0] - self.dynamic_bias[0];
        let mut wy = gyro_rads[1] - self.dynamic_bias[1];
        let mut wz = gyro_rads[2] - self.dynamic_bias[2];

        // 2. Corrección de inclinación con la gravedad (solo cuando no estás dando un golpe fuerte)
        if (0.75..1.25).contains(&acc_norm) {
            let ax = accel_g[0] / acc_norm;
            let ay = accel_g[1] / acc_norm;
            let az = accel_g[2] / acc_norm;

            // Vector "Arriba" (+Y del mundo) proyectado al marco local del mando (R^T * [0, 1, 0])
            let [w, x, y, z] = self.q;
            let vx = 2.0 * (x * y + w * z);
            let vy = w * w - x * x + y * y - z * z;
            let vz = 2.0 * (y * z - w * x);

            // Producto cruz (acelerómetro x estimado) = eje de error de inclinación
            let kp = 1.8;
            wx += kp * (ay * vz - az * vy);
            wy += kp * (az * vx - ax * vz);
            wz += kp * (ax * vy - ay * vx);
        }

        // 3. Integración de cuaternión: q += 0.5 * (q * omega) * dt
        let [w, x, y, z] = self.q;
        let half_dt = 0.5 * dt;
        let nw = w + (-x * wx - y * wy - z * wz) * half_dt;
        let nx = x + ( w * wx + y * wz - z * wy) * half_dt;
        let ny = y + ( w * wy - x * wz + z * wx) * half_dt;
        let nz = z + ( w * wz + x * wy - y * wx) * half_dt;

        let inv_len = 1.0 / (nw * nw + nx * nx + ny * ny + nz * nz).sqrt();
        self.q = [nw * inv_len, nx * inv_len, ny * inv_len, nz * inv_len];
    }

    /// Botón Home / Capture: alinea el frente del Joy-Con con el rumbo horizontal de tu iPhone
    pub fn recenter_to_head(&mut self, head_rot: [f64; 4]) {
        let head_yaw = extract_yaw(&[head_rot[0] as f32, head_rot[1] as f32, head_rot[2] as f32, head_rot[3] as f32]);
        let ctrl_yaw = extract_yaw(&self.q);
        self.yaw_offset = head_yaw - ctrl_yaw;
    }

    /// Devuelve el cuaternión final rotado con el offset de recentrado
    pub fn orientation(&self) -> [f64; 4] {
        let half = self.yaw_offset * 0.5;
        let q_yaw = [half.cos(), 0.0, half.sin(), 0.0];
        let r = quat_mul(q_yaw, self.q);
        [r[0] as f64, r[1] as f64, r[2] as f64, r[3] as f64]
    }
}

fn extract_yaw(q: &[f32; 4]) -> f32 {
    let [w, x, y, z] = *q;
    // Proyectamos el vector frente (0, 0, -1) en el plano horizontal XZ
    let fwd_x = -2.0 * (x * z + w * y);
    let fwd_z = -(w * w - x * x - y * y + z * z);
    fwd_x.atan2(-fwd_z)
}

pub fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
        a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
        a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
        a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0],
    ]
}