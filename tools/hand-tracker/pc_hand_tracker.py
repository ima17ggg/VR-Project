#!/usr/bin/env python3
"""
PC Webcam Optical Hand & 31-Bone Skeleton Tracker para VR-Proyect (SteamVR).

Captura tus dos manos en tiempo real con la cámara de tu PC usando MediaPipe Tasks
(HandLandmarker), calcula posición 6DoF, rotación 3D de muñeca, las 15 flexiones
individuales de cada falange, las 5 aperturas laterales (splay) y gestos VR, y los
envía por UDP local (127.0.0.1:9944) directo a `driver_iosjoycon.dll`.

Controles en la ventana de vista previa:
  [Q] o [ESC] : Salir
  [R]         : Recentrar el punto neutro de tus manos frente a la cámara
  [H]         : Invertir Mano Izquierda <-> Derecha (por si tu webcam ya viene espejada)
"""

from __future__ import annotations

import argparse
import math
import os
import socket
import struct
import sys
import time
import urllib.request
from pathlib import Path
from typing import Optional

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/1/hand_landmarker.task"
)
DEFAULT_MODEL_PATH = Path(__file__).resolve().parent / "models" / "hand_landmarker.task"

HAND_MAGIC = b"SVRJ_HND"
HAND_SOURCE_PC_WEBCAM = 0
HAND_FLAG_LEFT_TRACKED = 1 << 0
HAND_FLAG_RIGHT_TRACKED = 1 << 1

BTN_PRIMARY = 1 << 0    # A (Der) / X (Izq) -> Pellizco Anular + Pulgar
BTN_SECONDARY = 1 << 1  # B (Der) / Y (Izq) -> Pellizco Meñique + Pulgar
BTN_SYSTEM = 1 << 2
BTN_STICK = 1 << 3

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
]

FINGER_CHAINS = [
    (0, 1, 2, 3, 4),     # Pulgar
    (0, 5, 6, 7, 8),     # Índice
    (0, 9, 10, 11, 12),  # Medio
    (0, 13, 14, 15, 16), # Anular
    (0, 17, 18, 19, 20), # Meñique
]

# Ángulos neutros de separación lateral de cada dedo en el plano de la palma (radianes)
NEUTRAL_SPLAY_ANGLES = [-0.58, -0.20, 0.0, 0.17, 0.34]


def ensure_model(model_path: Path) -> Path:
    if model_path.exists() and model_path.stat().st_size > 1_000_000:
        return model_path
    model_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"[HandTracker] Descargando modelo MediaPipe hand_landmarker.task en {model_path} ...")
    urllib.request.urlretrieve(MODEL_URL, str(model_path))
    print("[HandTracker] Modelo descargado correctamente.")
    return model_path


def normalize(v: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n > 1e-6:
        return v / n
    return fallback.copy()


def rotmat_to_quat_wxyz(m: np.ndarray) -> tuple[float, float, float, float]:
    """Convierte matriz de rotación 3x3 (columnas = ejes X, Y, Z) a cuaternión unitario (w, x, y, z)."""
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif (m[0, 0] > m[1, 1]) and (m[0, 0] > m[2, 2]):
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s

    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-8:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / norm, x / norm, y / norm, z / norm)


class HandGestureState:
    def __init__(self) -> None:
        self.stick_anchor: Optional[np.ndarray] = None
        self.primary_held: bool = False
        self.secondary_held: bool = False
        self.stick_latch: bool = False


def pack_single_hand(
    pos: tuple[float, float, float],
    rot: tuple[float, float, float, float],
    curls15: list[float],
    splays5: list[float],
    stick_x: float,
    stick_y: float,
    trigger: float,
    grip: float,
    buttons: int,
    confidence: int,
) -> bytes:
    floats31 = [
        pos[0], pos[1], pos[2],
        rot[0], rot[1], rot[2], rot[3],
        *curls15,
        *splays5,
        stick_x, stick_y, trigger, grip,
    ]
    return struct.pack("<31fBB2x", *floats31, buttons & 0xFF, max(0, min(255, confidence)))


EMPTY_HAND_BYTES = pack_single_hand(
    (0.0, 0.0, 0.0),
    (1.0, 0.0, 0.0, 0.0),
    [0.0] * 15,
    [0.0] * 5,
    0.0,
    0.0,
    0.0,
    0.0,
    0,
    0,
)


def compute_hand_data(
    img_lms,
    world_lms,
    is_right: bool,
    score: float,
    gesture_state: HandGestureState,
    center_offset: np.ndarray,
    fov_scale: float,
) -> tuple[bytes, np.ndarray, str]:
    # 1. Posición 3D de la muñeca en el espacio del escritorio frente a la webcam.
    #    Cámara sin espejar mirando al jugador:
    #    - X_vr (+Derecha tuya) = -(u - 0.5)
    #    - Y_vr (+Arriba)       = -(v - 0.5)
    #    - Z_vr (-Adelante hacia monitor) estimada por tamaño aparente del triángulo rígido de la palma.
    pts2d = np.array([[lm.x, lm.y] for lm in img_lms], dtype=np.float32)
    d_wi = float(np.linalg.norm(pts2d[0] - pts2d[5]))
    d_wp = float(np.linalg.norm(pts2d[0] - pts2d[17]))
    d_ip = float(np.linalg.norm(pts2d[5] - pts2d[17]))
    palm_span_norm = max((d_wi + d_wp + d_ip) / 3.0, 0.025)

    # A ~55 cm de una webcam estándar (~65° HFOV), palm_span_norm ronda ~0.125
    est_cam_dist = float(np.clip((0.068 * fov_scale) / palm_span_norm, 0.20, 0.95))

    u_w, v_w = float(pts2d[0, 0]), float(pts2d[0, 1])
    x_vr = -(u_w - 0.5) * est_cam_dist * 1.25 - float(center_offset[0])
    y_vr = -(v_w - 0.55) * est_cam_dist * 1.05 - float(center_offset[1])
    # Cuando estiras la mano hacia la webcam (est_cam_dist baja de 0.60 a 0.25), Z_vr avanza de -0.25 a -0.60 m
    z_vr = -(0.85 - est_cam_dist) - float(center_offset[2])
    z_vr = float(np.clip(z_vr, -0.78, -0.10))

    wrist_vr = np.array([x_vr, y_vr, z_vr], dtype=np.float32)

    # 2. Landmarks métricos 3D de MediaPipe convertidos a ejes OpenVR (X_vr=-X_cam, Y_vr=-Y_cam, Z_vr=+Z_cam)
    #    Determinante = +1 (rotación pura de 180° en Z, conserva quiralidad 3D exacta).
    w3 = np.array([[-lm.x, -lm.y, lm.z] for lm in world_lms], dtype=np.float32)

    # 3. Orientación 3D de la muñeca alineada al marco neutro OpenVR (handshake pose):
    #    -Z_ctrl = dirección muñeca -> nudillo medio
    #    +Y_ctrl = dirección nudillo meñique -> nudillo índice (pulgar arriba)
    #    +X_ctrl = Y_ctrl x Z_ctrl
    fwd = normalize(w3[9] - w3[0], np.array([0.0, 0.0, -1.0], dtype=np.float32))
    z_ctrl = -fwd
    up_raw = w3[5] - w3[17]
    up_proj = up_raw - float(np.dot(up_raw, z_ctrl)) * z_ctrl
    y_ctrl = normalize(up_proj, np.array([0.0, 1.0, 0.0], dtype=np.float32))
    x_ctrl = normalize(np.cross(y_ctrl, z_ctrl), np.array([1.0, 0.0, 0.0], dtype=np.float32))
    y_ctrl = normalize(np.cross(z_ctrl, x_ctrl), y_ctrl)

    rot_mat = np.column_stack((x_ctrl, y_ctrl, z_ctrl))
    quat = rotmat_to_quat_wxyz(rot_mat)

    # Compensamos el offset interno (+15 cm en Z_ctrl) del hueso wrist_r/wrist_l de OpenVR
    # para que el giro de muñeca pivote sobre tu muñeca real.
    ctrl_pos = wrist_vr - z_ctrl * 0.15

    # 4. Las 15 flexiones individuales de falanges (5 dedos x 3 articulaciones)
    curls15: list[float] = []
    for f_idx, chain in enumerate(FINGER_CHAINS):
        for j in range(3):
            p_a = w3[chain[j]]
            p_b = w3[chain[j + 1]]
            p_c = w3[chain[j + 2]]
            v1 = p_b - p_a
            v2 = p_c - p_b
            l1 = float(np.linalg.norm(v1))
            l2 = float(np.linalg.norm(v2))
            if l1 > 1e-5 and l2 > 1e-5:
                cos_ang = float(np.clip(np.dot(v1 / l1, v2 / l2), -1.0, 1.0))
                ang = math.acos(cos_ang)
                if f_idx == 0:
                    # El pulgar tiene menor rango angular por falange que los otros 4 dedos
                    min_a = 0.08 if j > 0 else 0.15
                    span_a = 0.85 if j > 0 else 0.65
                else:
                    min_a = 0.10
                    span_a = 1.42
                curl = float(np.clip((ang - min_a) / span_a, 0.0, 1.0))
            else:
                curl = 0.0
            curls15.append(curl)

    # 5. Las 5 aperturas laterales (splay) proyectadas en el plano de la palma (fwd, y_ctrl)
    splays5: list[float] = []
    for f_idx, chain in enumerate(FINGER_CHAINS):
        mcp_idx = chain[1]
        pip_idx = chain[2] if f_idx > 0 else chain[3]
        f_dir = w3[pip_idx] - w3[mcp_idx]
        comp_fwd = float(np.dot(f_dir, fwd))
        comp_lat = float(np.dot(f_dir, -y_ctrl))  # + hacia meñique, - hacia pulgar
        if abs(comp_fwd) > 1e-4 or abs(comp_lat) > 1e-4:
            lat_angle = math.atan2(comp_lat, max(comp_fwd, 1e-3))
            delta = lat_angle - NEUTRAL_SPLAY_ANGLES[f_idx]
            splay = float(np.clip(-delta / 0.35, -1.0, 1.0))
        else:
            splay = 0.0
        splays5.append(splay)

    # 6. Gestos ergonómicos con histéresis (Trigger, Grip, Botones A/B/X/Y y Joystick virtual)
    thumb_tip = w3[4]
    index_tip = w3[8]
    middle_tip = w3[12]
    ring_tip = w3[16]
    pinky_tip = w3[20]

    dist_index = float(np.linalg.norm(thumb_tip - index_tip))
    dist_middle = float(np.linalg.norm(thumb_tip - middle_tip))
    dist_ring = float(np.linalg.norm(thumb_tip - ring_tip))
    dist_pinky = float(np.linalg.norm(thumb_tip - pinky_tip))

    # Gatillo analógico (Pellizco Índice + Pulgar)
    trigger = float(np.clip((0.058 - dist_index) / 0.034, 0.0, 1.0))

    # Agarre analógico (Cerrar Medio + Anular + Meñique)
    grip_raw = (
        curls15[6] + curls15[7] +
        curls15[9] + curls15[10] +
        curls15[12] + curls15[13]
    ) / 6.0
    grip = float(np.clip((grip_raw - 0.18) / 0.68, 0.0, 1.0))

    # Botón A/X (Pellizco Anular + Pulgar con histéresis, solo cuando no es puño cerrado)
    is_fist = grip > 0.78 and curls15[3] > 0.65
    if not is_fist:
        if gesture_state.primary_held:
            gesture_state.primary_held = dist_ring < 0.035
        else:
            gesture_state.primary_held = dist_ring < 0.024

        if gesture_state.secondary_held:
            gesture_state.secondary_held = dist_pinky < 0.035
        else:
            gesture_state.secondary_held = dist_pinky < 0.024
    else:
        gesture_state.primary_held = False
        gesture_state.secondary_held = False

    # Joystick virtual en el aire (Pellizco Medio + Pulgar: mueve la mano para caminar / girar)
    if not is_fist:
        if gesture_state.stick_latch:
            gesture_state.stick_latch = dist_middle < 0.038
        else:
            gesture_state.stick_latch = dist_middle < 0.025
    else:
        gesture_state.stick_latch = False

    stick_x, stick_y = 0.0, 0.0
    if gesture_state.stick_latch:
        if gesture_state.stick_anchor is None:
            gesture_state.stick_anchor = wrist_vr.copy()
        else:
            delta = wrist_vr - gesture_state.stick_anchor
            stick_x = float(np.clip(delta[0] / 0.075, -1.0, 1.0))
            # Mover la mano hacia el monitor (-Z) = caminar hacia adelante (+Y del stick)
            stick_y = float(np.clip(-delta[2] / 0.075, -1.0, 1.0))
            if abs(stick_x) < 0.12:
                stick_x = 0.0
            if abs(stick_y) < 0.12:
                stick_y = 0.0
    else:
        gesture_state.stick_anchor = None

    buttons = 0
    if gesture_state.primary_held:
        buttons |= BTN_PRIMARY
    if gesture_state.secondary_held:
        buttons |= BTN_SECONDARY

    tags = []
    if trigger > 0.55:
        tags.append("TRIG")
    if grip > 0.55:
        tags.append("GRIP")
    if gesture_state.primary_held:
        tags.append("A" if is_right else "X")
    if gesture_state.secondary_held:
        tags.append("B" if is_right else "Y")
    if gesture_state.stick_latch:
        tags.append(f"STICK({stick_x:+.1f},{stick_y:+.1f})")

    conf_byte = int(np.clip(round(score * 255.0), 1, 255))
    packed = pack_single_hand(
        (float(ctrl_pos[0]), float(ctrl_pos[1]), float(ctrl_pos[2])),
        quat,
        curls15,
        splays5,
        stick_x,
        stick_y,
        trigger,
        grip,
        buttons,
        conf_byte,
    )
    return packed, wrist_vr, " ".join(tags)


def draw_preview(
    raw_frame: np.ndarray,
    result,
    swap_hands: bool,
    fps: float,
    hand_labels_text: dict[int, str],
) -> np.ndarray:
    vis = cv2.flip(raw_frame, 1)
    h, w = vis.shape[:2]

    if result and result.hand_landmarks:
        for i, lms in enumerate(result.hand_landmarks):
            cat = result.handedness[i][0].category_name
            # En imagen cruda sin espejar, MediaPipe invierte la etiqueta "Left"/"Right"
            is_right = (cat == "Left")
            if swap_hands:
                is_right = not is_right

            color = (80, 220, 100) if is_right else (255, 190, 60)
            pts_px = [(int((1.0 - lm.x) * w), int(lm.y * h)) for lm in lms]

            for a, b in HAND_CONNECTIONS:
                cv2.line(vis, pts_px[a], pts_px[b], color, 2, cv2.LINE_AA)
            for px, py in pts_px:
                cv2.circle(vis, (px, py), 4, (255, 255, 255), -1, cv2.LINE_AA)

            wx, wy = pts_px[0]
            tag = "DER (R)" if is_right else "IZQ (L)"
            extra = hand_labels_text.get(1 if is_right else 0, "")
            label = f"{tag} {extra}".strip()
            cv2.putText(
                vis,
                label,
                (max(10, wx - 40), max(28, wy + 24)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                color,
                2,
                cv2.LINE_AA,
            )

    cv2.rectangle(vis, (0, 0), (w, 56), (20, 20, 20), -1)
    cv2.putText(
        vis,
        f"SteamVR Hand Skeleton Tracker | {fps:4.1f} FPS | UDP 127.0.0.1:9944",
        (12, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (235, 235, 235),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        vis,
        "[R] Recentrar  [H] Invertir Izq/Der  [Q] Salir | Pellizco Indice=Click | Medio=Joystick",
        (12, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (175, 220, 255),
        1,
        cv2.LINE_AA,
    )
    return vis


def main() -> int:
    parser = argparse.ArgumentParser(description="SteamVR PC Webcam 31-Bone Hand Skeleton Tracker")
    parser.add_argument("--camera", type=int, default=0, help="Indice de webcam (0 por defecto)")
    parser.add_argument("--host", type=str, default="127.0.0.1", help="IP del driver SteamVR")
    parser.add_argument("--port", type=int, default=9944, help="Puerto UDP del driver (9944)")
    parser.add_argument("--width", type=int, default=640, help="Ancho de captura")
    parser.add_argument("--height", type=int, default=480, help="Alto de captura")
    parser.add_argument("--fov-scale", type=float, default=1.0, help="Ajuste de escala de profundidad")
    parser.add_argument("--swap-hands", action="store_true", help="Invertir mano izquierda y derecha")
    parser.add_argument("--headless", action="store_true", help="Ejecutar sin ventana de vista previa")
    parser.add_argument("--frames", type=int, default=0, help="Salir tras N fotogramas (0 = infinito)")
    args = parser.parse_args()

    model_path = ensure_model(DEFAULT_MODEL_PATH)

    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(model_path)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.45,
        min_hand_presence_confidence=0.45,
        min_tracking_confidence=0.45,
    )

    backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
    cap = cv2.VideoCapture(args.camera, backend)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"[ERROR] No se pudo abrir la camara {args.camera}. Verifica que este conectada y libre.")
        return 1

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.host, args.port)

    gestures = [HandGestureState(), HandGestureState()]
    center_offset = np.zeros(3, dtype=np.float32)
    last_wrists: list[Optional[np.ndarray]] = [None, None]
    swap_hands = args.swap_hands

    print(f"[OK] Enviando Hand Skeleton 31 huesos a {args.host}:{args.port} (Camara {args.camera})")
    print("     Controles: [R] Recentrar manos | [H] Invertir Izq/Der | [Q] Salir")

    t_start = time.perf_counter()
    prev_t = t_start
    fps = 0.0
    last_ts_ms = -1
    frame_count = 0

    with vision.HandLandmarker.create_from_options(options) as landmarker:
        while True:
            ok, raw_frame = cap.read()
            if not ok or raw_frame is None:
                time.sleep(0.005)
                continue

            now = time.perf_counter()
            dt = max(now - prev_t, 1e-4)
            prev_t = now
            fps = fps * 0.88 + (1.0 / dt) * 0.12 if fps > 0.0 else (1.0 / dt)

            ts_ms = int((now - t_start) * 1000.0)
            if ts_ms <= last_ts_ms:
                ts_ms = last_ts_ms + 1
            last_ts_ms = ts_ms

            rgb = cv2.cvtColor(raw_frame, cv2.COLOR_BGR2RGB)
            mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            result = landmarker.detect_for_video(mp_img, ts_ms)

            tracked = [False, False]
            hand_bytes = [EMPTY_HAND_BYTES, EMPTY_HAND_BYTES]
            hand_labels_text: dict[int, str] = {}

            if result and result.hand_landmarks and result.hand_world_landmarks:
                for i in range(len(result.hand_landmarks)):
                    cat = result.handedness[i][0].category_name
                    score = float(result.handedness[i][0].score)
                    is_right = (cat == "Left")
                    if swap_hands:
                        is_right = not is_right
                    h_idx = 1 if is_right else 0
                    if tracked[h_idx]:
                        continue

                    packed, wrist_pos, status_txt = compute_hand_data(
                        result.hand_landmarks[i],
                        result.hand_world_landmarks[i],
                        is_right,
                        score,
                        gestures[h_idx],
                        center_offset,
                        args.fov_scale,
                    )
                    tracked[h_idx] = True
                    hand_bytes[h_idx] = packed
                    last_wrists[h_idx] = wrist_pos
                    hand_labels_text[h_idx] = status_txt

            for h_idx in range(2):
                if not tracked[h_idx]:
                    gestures[h_idx].stick_anchor = None
                    gestures[h_idx].stick_latch = False
                    gestures[h_idx].primary_held = False
                    gestures[h_idx].secondary_held = False

            flags = 0
            if tracked[0]:
                flags |= HAND_FLAG_LEFT_TRACKED
            if tracked[1]:
                flags |= HAND_FLAG_RIGHT_TRACKED

            header = struct.pack("<8sBB2x", HAND_MAGIC, HAND_SOURCE_PC_WEBCAM, flags)
            pkt = header + hand_bytes[0] + hand_bytes[1]
            try:
                sock.sendto(pkt, target)
            except OSError:
                pass

            if not args.headless:
                vis = draw_preview(raw_frame, result, swap_hands, fps, hand_labels_text)
                cv2.imshow("VR-Proyect - Webcam Hand Skeleton Tracker", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                elif key in (ord("h"), ord("H")):
                    swap_hands = not swap_hands
                    print(f"[HandTracker] Invertir manos Izq/Der: {swap_hands}")
                elif key in (ord("r"), ord("R")):
                    active_pts = [
                        last_wrists[idx] + center_offset
                        for idx in (0, 1)
                        if tracked[idx] and last_wrists[idx] is not None
                    ]
                    if active_pts:
                        avg = sum(active_pts) / len(active_pts)
                        # Recentra X/Y al pecho neutro y Z a -0.38m adelante
                        center_offset[0] = float(avg[0])
                        center_offset[1] = float(avg[1])
                        center_offset[2] = float(avg[2] - (-0.38))
                        print("[HandTracker] Punto neutro de manos recentrado.")

            frame_count += 1
            if args.frames > 0 and frame_count >= args.frames:
                break

    cap.release()
    if not args.headless:
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
