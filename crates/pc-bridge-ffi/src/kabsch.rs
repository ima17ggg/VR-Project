//! Calibración extrínseca rígida SE(3) mediante el **Algoritmo de Kabsch / Horn**
//! (matriz simétrica 4x4 de Davenport resuelta por rotaciones de Jacobi) y
//! **Triangulación Estéreo 3D** de rayos calibrados entre iPhone y Webcam de PC.

use crate::one_euro::quat_normalize;
use std::collections::VecDeque;

/// Transformación rígida 3D `p_world = R(rot) * p_cam + trans` (`rot` = `[w, x, y, z]`).
#[derive(Clone, Copy, Debug)]
pub struct RigidTransform3D {
    pub rot: [f64; 4],
    pub trans: [f64; 3],
    pub rms_error: f64,
}

impl Default for RigidTransform3D {
    fn default() -> Self {
        // Prior inicial: webcam sobre el monitor ~70 cm frente al jugador mirando hacia él (180° en Y)
        Self {
            rot: [0.0, 0.0, 1.0, 0.0],
            trans: [0.0, 1.35, -0.70],
            rms_error: 1.0,
        }
    }
}

impl RigidTransform3D {
    #[inline]
    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let rp = quat_rotate_vec(self.rot, p);
        [
            rp[0] + self.trans[0],
            rp[1] + self.trans[1],
            rp[2] + self.trans[2],
        ]
    }

    #[inline]
    pub fn transform_dir(&self, d: [f64; 3]) -> [f64; 3] {
        quat_rotate_vec(self.rot, d)
    }

    #[inline]
    pub fn transform_quat(&self, q_local: [f64; 4]) -> [f64; 4] {
        quat_normalize(quat_mul(self.rot, q_local))
    }
}

#[derive(Clone, Copy)]
struct PairedObservation {
    pc_cam: [f64; 3],
    ios_world: [f64; 3],
    weight: f64,
}

pub struct KabschCalibrator {
    pairs: VecDeque<PairedObservation>,
    transform: RigidTransform3D,
    calibrated: bool,
    /// Dirección frontal inicial/recentrada del jugador (`(pos, [fwd_x, fwd_z])`) para orientar
    /// la webcam virtual del monitor antes de que Kabsch reúna suficientes pares estéreo.
    anchor_pose: Option<([f64; 3], [f64; 2])>,
}

impl KabschCalibrator {
    const MAX_PAIRS: usize = 56;
    const MIN_PAIRS_FOR_SOLVE: usize = 8;

    pub fn new() -> Self {
        Self {
            pairs: VecDeque::with_capacity(Self::MAX_PAIRS),
            transform: RigidTransform3D::default(),
            calibrated: false,
            anchor_pose: None,
        }
    }

    pub fn reset(&mut self) {
        self.pairs.clear();
        self.calibrated = false;
        self.anchor_pose = None;
    }

    pub fn set_head_anchor_if_unset(&mut self, head_pos: [f64; 3], head_rot: [f64; 4]) {
        if self.anchor_pose.is_some() {
            return;
        }
        let [w, x, y, z] = head_rot;
        let raw_fx = -2.0 * (x * z + w * y);
        let raw_fz = -(w * w - x * x - y * y + z * z);
        let len = (raw_fx * raw_fx + raw_fz * raw_fz).sqrt();
        let fwd = if len > 1e-4 {
            [raw_fx / len, raw_fz / len]
        } else {
            [0.0, -1.0]
        };
        self.anchor_pose = Some((head_pos, fwd));
    }

    pub fn is_calibrated(&self) -> bool {
        self.calibrated
    }

    pub fn extrinsics(&self, head_pos: [f64; 3]) -> RigidTransform3D {
        if self.calibrated {
            self.transform
        } else {
            // Mientras aún no hay >= 8 pares co-visibles (ej. si la cámara del iPhone está tapada
            // por la carcasa), colocamos la webcam fija a 72 cm frente a la dirección de escritorio
            // del jugador, mirando hacia él.
            let (anc_pos, [fwd_x, fwd_z]) =
                self.anchor_pose.unwrap_or((head_pos, [0.0, -1.0]));
            let phi = fwd_x.atan2(fwd_z);
            let half = 0.5 * phi;
            RigidTransform3D {
                rot: [half.cos(), 0.0, half.sin(), 0.0],
                trans: [
                    anc_pos[0] + 0.72 * fwd_x,
                    head_pos[1] - 0.08,
                    anc_pos[2] + 0.72 * fwd_z,
                ],
                rms_error: 0.5,
            }
        }
    }

    /// Registra un par sincronizado `(p_pc_cam, p_ios_world)` y recalibra SE(3) con Kabsch + poda de outliers.
    pub fn add_synchronized_pair(&mut self, pc_cam: [f64; 3], ios_world: [f64; 3], weight: f64) {
        if !pc_cam.iter().all(|v| v.is_finite()) || !ios_world.iter().all(|v| v.is_finite()) {
            return;
        }

        // Exigir diversidad espacial (>= 2.5 cm respecto al último punto guardado) para no degenerar la SVD
        if let Some(last) = self.pairs.back() {
            let d2 = dist_sq(last.ios_world, ios_world);
            if d2 < 0.025 * 0.025 {
                return;
            }
        }

        if self.pairs.len() >= Self::MAX_PAIRS {
            self.pairs.pop_front();
        }
        self.pairs.push_back(PairedObservation {
            pc_cam,
            ios_world,
            weight: weight.clamp(0.1, 2.0),
        });

        if self.pairs.len() < Self::MIN_PAIRS_FOR_SOLVE {
            return;
        }

        // Verificar que la nube de puntos tenga dispersión 3D suficiente (> 7 cm de radio RMS)
        let spread = point_cloud_spread(&self.pairs);
        if spread < 0.07 {
            return;
        }

        let all_slice: Vec<PairedObservation> = self.pairs.iter().copied().collect();
        let Some(initial_fit) = solve_kabsch_horn(&all_slice) else {
            return;
        };

        // Segunda pasada robusta: filtra outliers > 14 cm (por ejemplo una mano mal etiquetada en un frame)
        let inliers: Vec<PairedObservation> = all_slice
            .iter()
            .copied()
            .filter(|obs| {
                let pred = initial_fit.transform_point(obs.pc_cam);
                dist_sq(pred, obs.ios_world) <= 0.14 * 0.14
            })
            .collect();

        let best_fit = if inliers.len() >= Self::MIN_PAIRS_FOR_SOLVE {
            solve_kabsch_horn(&inliers).unwrap_or(initial_fit)
        } else {
            initial_fit
        };

        // Guardia física de gravedad: el eje +Y de la webcam de escritorio proyectado al mundo ARKit
        // debe apuntar razonablemente hacia arriba (up_y >= 0.65 => inclinación < ~49°).
        // Esto impide que manos intercambiadas inviertan o roten 180° el marco del cuarto.
        let cam_up_in_world = quat_rotate_vec(best_fit.rot, [0.0, 1.0, 0.0]);
        if best_fit.rms_error <= 0.09 && cam_up_in_world[1] >= 0.65 {
            if !self.calibrated {
                self.transform = best_fit;
                self.calibrated = true;
            } else {
                // Suavizado exponencial suave de extrínsecos para evitar micro-saltos al entrar nuevos pares
                let alpha = 0.15;
                self.transform.rot = quat_nlerp_shortest(self.transform.rot, best_fit.rot, alpha);
                for k in 0..3 {
                    self.transform.trans[k] +=
                        (best_fit.trans[k] - self.transform.trans[k]) * alpha;
                }
                self.transform.rms_error = best_fit.rms_error;
            }
        }
    }
}

/// Resuelve `min_{R in SO(3), t} sum_i w_i || (R * p_i + t) - q_i ||^2` de forma cerrada
/// mediante el autovector dominante de la matriz 4x4 de Davenport-Horn.
fn solve_kabsch_horn(obs: &[PairedObservation]) -> Option<RigidTransform3D> {
    if obs.len() < 3 {
        return None;
    }

    let mut w_sum = 0.0;
    let mut c_p = [0.0; 3];
    let mut c_q = [0.0; 3];
    for o in obs {
        w_sum += o.weight;
        for k in 0..3 {
            c_p[k] += o.weight * o.pc_cam[k];
            c_q[k] += o.weight * o.ios_world[k];
        }
    }
    if w_sum <= 1e-9 {
        return None;
    }
    for k in 0..3 {
        c_p[k] /= w_sum;
        c_q[k] /= w_sum;
    }

    // Matriz de covarianza cruzada 3x3 S_{a,b} = sum_i w_i * (p_a - c_pa) * (q_b - c_qb)
    let mut s = [[0.0f64; 3]; 3];
    for o in obs {
        let dp = [
            o.pc_cam[0] - c_p[0],
            o.pc_cam[1] - c_p[1],
            o.pc_cam[2] - c_p[2],
        ];
        let dq = [
            o.ios_world[0] - c_q[0],
            o.ios_world[1] - c_q[1],
            o.ios_world[2] - c_q[2],
        ];
        for a in 0..3 {
            for b in 0..3 {
                s[a][b] += o.weight * dp[a] * dq[b];
            }
        }
    }

    let (sxx, sxy, sxz) = (s[0][0], s[0][1], s[0][2]);
    let (syx, syy, syz) = (s[1][0], s[1][1], s[1][2]);
    let (szx, szy, szz) = (s[2][0], s[2][1], s[2][2]);

    let mut n_mat = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];

    let rot = max_eigenvector_symmetric_4x4(&mut n_mat);
    let rc_p = quat_rotate_vec(rot, c_p);
    let trans = [c_q[0] - rc_p[0], c_q[1] - rc_p[1], c_q[2] - rc_p[2]];

    let mut err_sq_sum = 0.0;
    for o in obs {
        let pred_r = quat_rotate_vec(rot, o.pc_cam);
        let pred = [pred_r[0] + trans[0], pred_r[1] + trans[1], pred_r[2] + trans[2]];
        err_sq_sum += o.weight * dist_sq(pred, o.ios_world);
    }
    let rms = (err_sq_sum / w_sum).sqrt();

    Some(RigidTransform3D {
        rot,
        trans,
        rms_error: rms,
    })
}

/// Diagonalización exacta por barridos cíclicos de Jacobi para matriz simétrica real 4x4.
fn max_eigenvector_symmetric_4x4(a: &mut [[f64; 4]; 4]) -> [f64; 4] {
    let mut v = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];

    for _sweep in 0..24 {
        let mut max_off = 0.0f64;
        for p in 0..4 {
            for q in (p + 1)..4 {
                max_off = max_off.max(a[p][q].abs());
            }
        }
        if max_off < 1e-13 {
            break;
        }

        for p in 0..4 {
            for q in (p + 1)..4 {
                let apq = a[p][q];
                if apq.abs() < 1e-14 {
                    continue;
                }
                let app = a[p][p];
                let aqq = a[q][q];
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;

                a[p][p] = app - t * apq;
                a[q][q] = aqq + t * apq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;

                for r in 0..4 {
                    if r != p && r != q {
                        let arp = a[r][p];
                        let arq = a[r][q];
                        a[r][p] = c * arp - s * arq;
                        a[p][r] = a[r][p];
                        a[r][q] = s * arp + c * arq;
                        a[q][r] = a[r][q];
                    }
                    let vrp = v[r][p];
                    let vrq = v[r][q];
                    v[r][p] = c * vrp - s * vrq;
                    v[r][q] = s * vrp + c * vrq;
                }
            }
        }
    }

    let mut best_col = 0;
    for col in 1..4 {
        if a[col][col] > a[best_col][best_col] {
            best_col = col;
        }
    }
    quat_normalize([v[0][best_col], v[1][best_col], v[2][best_col], v[3][best_col]])
}

/// Triangula en 3D el punto de máxima aproximación entre dos rayos proyectivos calibrados:
/// Rayo 1 (iPhone): `o1 + s1 * d1`
/// Rayo 2 (Webcam PC calibrada por Kabsch): `o2 + s2 * d2`
/// Devuelve `Some(p_world)` si el paralaje estéreo es suficiente y la discrepancia entre rayos es baja.
pub fn triangulate_stereo_rays(
    o1: [f64; 3],
    d1_raw: [f64; 3],
    w1: f64,
    o2: [f64; 3],
    d2_raw: [f64; 3],
    w2: f64,
) -> Option<[f64; 3]> {
    let d1 = vec_normalize(d1_raw)?;
    let d2 = vec_normalize(d2_raw)?;

    let b = vec_dot(d1, d2);
    let denom = 1.0 - b * b; // sin^2(angulo entre rayos)
    if denom < 0.02 {
        // Ángulo de paralaje < ~8.1 grados: rayos casi paralelos, evitar amplificar ruido en profundidad
        return None;
    }

    let w0 = [o1[0] - o2[0], o1[1] - o2[1], o1[2] - o2[2]];
    let d1_w0 = vec_dot(d1, w0);
    let d2_w0 = vec_dot(d2, w0);

    let s1 = (b * d2_w0 - d1_w0) / denom;
    let s2 = (d2_w0 - b * d1_w0) / denom;

    // Verificar quiralidad física frente a ambos lentes
    if !(0.12..=1.35).contains(&s1) || !(0.15..=1.55).contains(&s2) {
        return None;
    }

    let p1 = [o1[0] + s1 * d1[0], o1[1] + s1 * d1[1], o1[2] + s1 * d1[2]];
    let p2 = [o2[0] + s2 * d2[0], o2[1] + s2 * d2[1], o2[2] + s2 * d2[2]];

    // Si los rayos se cruzan a más de 10 cm de distancia mínima, hay outlier o desincronización
    let skew_gap = dist_sq(p1, p2).sqrt();
    if skew_gap > 0.10 {
        return None;
    }

    let wt_sum = (w1 + w2).max(1e-6);
    Some([
        (w1 * p1[0] + w2 * p2[0]) / wt_sum,
        (w1 * p1[1] + w2 * p2[1]) / wt_sum,
        (w1 * p1[2] + w2 * p2[2]) / wt_sum,
    ])
}

fn point_cloud_spread(obs: &VecDeque<PairedObservation>) -> f64 {
    if obs.is_empty() {
        return 0.0;
    }
    let n = obs.len() as f64;
    let mut mean = [0.0; 3];
    for o in obs {
        for k in 0..3 {
            mean[k] += o.ios_world[k] / n;
        }
    }
    let mut var = 0.0;
    for o in obs {
        var += dist_sq(o.ios_world, mean);
    }
    (var / n).sqrt()
}

#[inline]
fn dist_sq(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

#[inline]
fn vec_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn vec_normalize(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n > 1e-8 {
        Some([v[0] / n, v[1] / n, v[2] / n])
    } else {
        None
    }
}

#[inline]
pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

#[inline]
pub fn quat_rotate_vec(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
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

fn quat_nlerp_shortest(a: [f64; 4], mut b: [f64; 4], t: f64) -> [f64; 4] {
    let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if dot < 0.0 {
        for c in &mut b {
            *c = -*c;
        }
    }
    quat_normalize([
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
        a[3] + (b[3] - a[3]) * t,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kabsch_recovers_exact_se3_with_outlier() {
        // Transformación real: rotación arbitraria + traslación del monitor
        let gt_rot = quat_normalize([0.18, 0.05, 0.96, -0.19]);
        let gt_trans = [0.12, 1.38, -0.68];
        let gt = RigidTransform3D {
            rot: gt_rot,
            trans: gt_trans,
            rms_error: 0.0,
        };

        let sample_pts_cam = [
            [-0.22, 0.05, -0.42],
            [0.19, 0.08, -0.38],
            [-0.15, -0.18, -0.55],
            [0.24, -0.12, -0.48],
            [0.02, 0.22, -0.33],
            [-0.08, 0.14, -0.61],
            [0.14, -0.22, -0.36],
            [-0.19, 0.18, -0.47],
            [0.09, -0.05, -0.57],
        ];

        let mut cal = KabschCalibrator::new();
        for p_cam in sample_pts_cam {
            let p_world = gt.transform_point(p_cam);
            cal.add_synchronized_pair(p_cam, p_world, 1.0);
        }
        // Inyectamos un outlier grosero de 45 cm para verificar la poda robusta en 2 pasadas
        cal.add_synchronized_pair([0.0, 0.0, -0.40], [0.50, 2.10, -0.10], 1.0);

        assert!(cal.is_calibrated(), "Kabsch should be calibrated");
        let est = cal.extrinsics([0.0, 1.45, 0.0]);
        let test_pt = [0.11, -0.07, -0.44];
        let p_expected = gt.transform_point(test_pt);
        let p_recovered = est.transform_point(test_pt);
        let err = dist_sq(p_expected, p_recovered).sqrt();
        assert!(err < 1e-6, "Kabsch SE(3) error too large: {err}");
    }

    #[test]
    fn stereo_triangulation_recovers_exact_3d_point() {
        let target = [0.14, 1.25, -0.38];
        let o1 = [0.0, 1.45, 0.0]; // Casco iPhone
        let o2 = [0.05, 1.35, -0.75]; // Webcam C922 en el monitor

        let d1 = [target[0] - o1[0], target[1] - o1[1], target[2] - o1[2]];
        let d2 = [target[0] - o2[0], target[1] - o2[1], target[2] - o2[2]];

        let tri = triangulate_stereo_rays(o1, d1, 1.0, o2, d2, 1.0).expect("valid intersection");
        let err = dist_sq(tri, target).sqrt();
        assert!(err < 1e-9, "Triangulation error: {err}");
    }
}
