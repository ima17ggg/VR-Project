//! Implementación canónica en tiempo continuo del **1€ Filter**
//! (Casiez, Roussel & Vogel, CHI 2012 — https://gery.casiez.net/1euro/).
//!
//! Usa estrictamente el intervalo real `dt` (en segundos) entre muestras:
//!   tau = 1 / (2 * pi * cutoff)
//!   alpha(cutoff, dt) = 1 / (1 + tau / dt)

use std::f64::consts::TAU;

#[inline]
pub fn smoothing_factor(cutoff_hz: f64, dt: f64) -> f64 {
    let fc = cutoff_hz.max(1e-4);
    let dt_safe = dt.clamp(1e-4, 0.5);
    let r = TAU * fc * dt_safe;
    r / (r + 1.0)
}

#[derive(Clone, Copy, Debug)]
struct LowPass {
    y: f64,
    initialized: bool,
}

impl LowPass {
    const fn new() -> Self {
        Self {
            y: 0.0,
            initialized: false,
        }
    }

    fn reset(&mut self) {
        self.initialized = false;
        self.y = 0.0;
    }

    #[inline]
    fn filter(&mut self, x: f64, alpha: f64) -> f64 {
        if !self.initialized {
            self.y = x;
            self.initialized = true;
            x
        } else {
            let next = alpha * x + (1.0 - alpha) * self.y;
            self.y = next;
            next
        }
    }

    #[inline]
    fn last(&self) -> f64 {
        self.y
    }
}

/// Filtro One-Euro escalar (usado para flexiones individuales de falanges y aperturas laterales).
#[derive(Clone, Copy, Debug)]
pub struct OneEuroScalar {
    min_cutoff: f64,
    beta: f64,
    d_cutoff: f64,
    x_filt: LowPass,
    dx_filt: LowPass,
}

impl OneEuroScalar {
    pub const fn new(min_cutoff: f64, beta: f64, d_cutoff: f64) -> Self {
        Self {
            min_cutoff,
            beta,
            d_cutoff,
            x_filt: LowPass::new(),
            dx_filt: LowPass::new(),
        }
    }

    pub fn reset(&mut self) {
        self.x_filt.reset();
        self.dx_filt.reset();
    }

    pub fn filter(&mut self, x: f64, dt: f64) -> f64 {
        let dt_safe = dt.clamp(1e-4, 0.25);
        let dx = if self.x_filt.initialized {
            (x - self.x_filt.last()) / dt_safe
        } else {
            0.0
        };
        let edx = self.dx_filt.filter(dx, smoothing_factor(self.d_cutoff, dt_safe));
        let cutoff = self.min_cutoff + self.beta * edx.abs();
        self.x_filt.filter(x, smoothing_factor(cutoff, dt_safe))
    }

    pub fn value(&self, fallback: f64) -> f64 {
        if self.x_filt.initialized {
            self.x_filt.last()
        } else {
            fallback
        }
    }
}

/// Filtro One-Euro vectorial 3D isotrópico (acopla la rapidez euclidiana 3D ||v||_2
/// para no deformar trayectorias diagonales).
#[derive(Clone, Copy, Debug)]
pub struct OneEuroVec3 {
    min_cutoff: f64,
    beta: f64,
    d_cutoff: f64,
    x_filt: [LowPass; 3],
    dx_filt: [LowPass; 3],
}

impl OneEuroVec3 {
    pub const fn new(min_cutoff: f64, beta: f64, d_cutoff: f64) -> Self {
        Self {
            min_cutoff,
            beta,
            d_cutoff,
            x_filt: [LowPass::new(); 3],
            dx_filt: [LowPass::new(); 3],
        }
    }

    pub fn reset(&mut self) {
        for k in 0..3 {
            self.x_filt[k].reset();
            self.dx_filt[k].reset();
        }
    }

    /// Reinicia únicamente la derivada de velocidad al conmutar entre cámaras para evitar
    /// picos artificiales de frecuencia de corte sin perder la posición suavizada actual.
    pub fn reset_derivative(&mut self) {
        for k in 0..3 {
            self.dx_filt[k].reset();
        }
    }

    pub fn is_initialized(&self) -> bool {
        self.x_filt[0].initialized
    }

    pub fn filter(&mut self, pos: [f64; 3], dt: f64) -> [f64; 3] {
        let dt_safe = dt.clamp(1e-4, 0.25);
        let alpha_d = smoothing_factor(self.d_cutoff, dt_safe);

        let mut edx = [0.0; 3];
        for k in 0..3 {
            let dx = if self.x_filt[k].initialized {
                (pos[k] - self.x_filt[k].last()) / dt_safe
            } else {
                0.0
            };
            edx[k] = self.dx_filt[k].filter(dx, alpha_d);
        }

        let speed = (edx[0] * edx[0] + edx[1] * edx[1] + edx[2] * edx[2]).sqrt();
        let cutoff = self.min_cutoff + self.beta * speed;
        let alpha = smoothing_factor(cutoff, dt_safe);

        [
            self.x_filt[0].filter(pos[0], alpha),
            self.x_filt[1].filter(pos[1], alpha),
            self.x_filt[2].filter(pos[2], alpha),
        ]
    }

    pub fn value(&self, fallback: [f64; 3]) -> [f64; 3] {
        if self.is_initialized() {
            [
                self.x_filt[0].last(),
                self.x_filt[1].last(),
                self.x_filt[2].last(),
            ]
        } else {
            fallback
        }
    }
}

/// Filtro One-Euro en SO(3) para cuaterniones `[w, x, y, z]` usando rapidez angular geodésica y SLERP.
#[derive(Clone, Copy, Debug)]
pub struct OneEuroQuat {
    min_cutoff: f64,
    beta: f64,
    d_cutoff: f64,
    q_prev: [f64; 4],
    omega_filt: LowPass,
    initialized: bool,
}

impl OneEuroQuat {
    pub const fn new(min_cutoff: f64, beta: f64, d_cutoff: f64) -> Self {
        Self {
            min_cutoff,
            beta,
            d_cutoff,
            q_prev: [1.0, 0.0, 0.0, 0.0],
            omega_filt: LowPass::new(),
            initialized: false,
        }
    }

    pub fn reset(&mut self) {
        self.initialized = false;
        self.q_prev = [1.0, 0.0, 0.0, 0.0];
        self.omega_filt.reset();
    }

    pub fn filter(&mut self, q_raw: [f64; 4], dt: f64) -> [f64; 4] {
        let mut q = quat_normalize(q_raw);
        if !self.initialized {
            self.q_prev = q;
            self.omega_filt.filter(0.0, 1.0);
            self.initialized = true;
            return q;
        }

        let dt_safe = dt.clamp(1e-4, 0.25);
        let mut dot = self.q_prev[0] * q[0]
            + self.q_prev[1] * q[1]
            + self.q_prev[2] * q[2]
            + self.q_prev[3] * q[3];
        if dot < 0.0 {
            dot = -dot;
            for c in &mut q {
                *c = -*c;
            }
        }

        let angle = 2.0 * dot.clamp(-1.0, 1.0).acos();
        let omega = angle / dt_safe;
        let omega_hat = self
            .omega_filt
            .filter(omega, smoothing_factor(self.d_cutoff, dt_safe));

        let cutoff = self.min_cutoff + self.beta * omega_hat;
        let alpha = smoothing_factor(cutoff, dt_safe);
        let next = quat_slerp_Shortest(self.q_prev, q, dot, alpha);
        self.q_prev = next;
        next
    }

    pub fn value(&self) -> [f64; 4] {
        self.q_prev
    }
}

#[inline]
pub fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-10 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

#[allow(non_snake_case)]
fn quat_slerp_Shortest(a: [f64; 4], b_aligned: [f64; 4], dot_pos: f64, t: f64) -> [f64; 4] {
    let t = t.clamp(0.0, 1.0);
    if dot_pos > 0.9995 {
        return quat_normalize([
            a[0] + (b_aligned[0] - a[0]) * t,
            a[1] + (b_aligned[1] - a[1]) * t,
            a[2] + (b_aligned[2] - a[2]) * t,
            a[3] + (b_aligned[3] - a[3]) * t,
        ]);
    }
    let theta_0 = dot_pos.clamp(-1.0, 1.0).acos();
    let theta = theta_0 * t;
    let sin_theta = theta.sin();
    let sin_theta_0 = theta_0.sin();
    let s0 = theta.cos() - dot_pos * sin_theta / sin_theta_0;
    let s1 = sin_theta / sin_theta_0;
    quat_normalize([
        s0 * a[0] + s1 * b_aligned[0],
        s0 * a[1] + s1 * b_aligned[1],
        s0 * a[2] + s1 * b_aligned[2],
        s0 * a[3] + s1 * b_aligned[3],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_euro_is_framerate_consistent() {
        // Simulamos una rampa suave v = 0.5 m/s durante 0.4s a 30 Hz vs 120 Hz:
        // Con dt real en la fórmula de Casiez, ambos convergen a casi la misma posición final.
        let mut f_30 = OneEuroScalar::new(1.2, 10.0, 1.0);
        let mut f_120 = OneEuroScalar::new(1.2, 10.0, 1.0);

        let mut y_30 = 0.0;
        for step in 0..=12 {
            let t = step as f64 / 30.0;
            y_30 = f_30.filter(0.5 * t, 1.0 / 30.0);
        }

        let mut y_120 = 0.0;
        for step in 0..=48 {
            let t = step as f64 / 120.0;
            y_120 = f_120.filter(0.5 * t, 1.0 / 120.0);
        }

        assert!(
            (y_30 - y_120).abs() < 0.004,
            "30Hz ({y_30}) vs 120Hz ({y_120}) diverged too much"
        );
    }
}
