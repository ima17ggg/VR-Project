// crates/joycon-tracker/src/arm_kinematics.rs
pub fn estimate_hand_position(
    head_pos: [f64; 3],
    head_rot: [f64; 4],
    hand_rot: [f64; 4],
    is_right: bool,
) -> [f64; 3] {
    // 1. Calculamos el ángulo horizontal del torso a partir de hacia dónde mira tu cabeza
    let [hw, hx, hy, hz] = head_rot;
    let fwd_x = -2.0 * (hx * hz + hw * hy);
    let fwd_z = -(hw * hw - hx * hx - hy * hy + hz * hz);
    let body_yaw = fwd_x.atan2(-fwd_z);

    // Vector "Derecha" del torso en el plano horizontal
    let right_x = body_yaw.cos();
    let right_z = body_yaw.sin();
    let side = if is_right { 1.0 } else { -1.0 };

    // 2. Posición del codo (19 cm al costado, 36 cm debajo de los ojos y 8 cm adelante)
    let elbow = [
        head_pos[0] + side * 0.19 * right_x + (-body_yaw.sin()) * 0.08,
        head_pos[1] - 0.36,
        head_pos[2] + side * 0.19 * right_z + (-body_yaw.cos()) * 0.08,
    ];

    // 3. Rotamos el vector del antebrazo (0, 0, -0.34m hacia adelante) con el cuaternión del Joy-Con
    let forearm = rotate_vec_by_quat([0.0, 0.04, -0.34], hand_rot);

    [
        elbow[0] + forearm[0],
        elbow[1] + forearm[1],
        elbow[2] + forearm[2],
    ]
}

fn rotate_vec_by_quat(v: [f64; 3], q: [f64; 4]) -> [f64; 3] {
    let [w, qx, qy, qz] = q;
    // Fórmula rápida de Rodrigues en cuaterniones: v' = v + 2w(q_xyz × v) + 2(q_xyz × (q_xyz × v))
    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);
    [
        v[0] + w * tx + (qy * tz - qz * ty),
        v[1] + w * ty + (qz * tx - qx * tz),
        v[2] + w * tz + (qx * ty - qy * tx),
    ]
}