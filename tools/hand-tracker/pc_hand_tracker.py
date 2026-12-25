#!/usr/bin/env python3
"""
PC Webcam Optical Hand & 31-Bone Skeleton Tracker v2 para VR-Proyect (SteamVR).

Mejoras v2:
  - Profundidad métrica 3D real con `cv2.solvePnP(..., flags=cv2.SOLVEPNP_SQPNP)` usando
    la matriz intrínseca K calibrada para el HFOV de 70.4° de la Logitech C922 (invariante
    a la inclinación de la palma), con respaldo por cuerda máxima de palma sin escorzo.
  - Emisión de rayos proyectivos normalizados `ray_uv`, peso anti-oclusión `palm_view_cos`
    y timestamp monotónico en microsegundos (`SVRJ_HND` v2, 308 bytes) para calibración
    automática SE(3) con Kabsch, triangulación estéreo con iPhone y filtro One-Euro con `dt`.

Controles en la ventana de vista previa:
  [Q] o [ESC] : Salir
  [R]         : Recentrar offset local
  [H]         : Invertir Mano Izquierda <-> Derecha
  [C]         : Cambiar entre cámaras físicas conectadas
"""

from __future__ import annotations

import argparse
import ctypes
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
HAND_PACKET_VERSION_V2 = 2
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

NEUTRAL_SPLAY_ANGLES = [-0.58, -0.20, 0.0, 0.17, 0.34]

# Longitudes anatómicas medias (metros) de las 4 cuerdas rígidas de la palma
# para respaldo invariante a la inclinación (al inclinar la palma, al menos una cuerda no sufre escorzo)
PALM_CHORDS_METERS = [
    (0, 5, 0.088),   # Muñeca -> Índice MCP
    (0, 9, 0.086),   # Muñeca -> Medio MCP
    (0, 17, 0.080),  # Muñeca -> Meñique MCP
    (5, 17, 0.074),  # Índice MCP <-> Meñique MCP
]


class _GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", ctypes.c_ulong),
        ("Data2", ctypes.c_ushort),
        ("Data3", ctypes.c_ushort),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _VARIANT(ctypes.Structure):
    _fields_ = [
        ("vt", ctypes.c_ushort),
        ("wReserved1", ctypes.c_ushort),
        ("wReserved2", ctypes.c_ushort),
        ("wReserved3", ctypes.c_ushort),
        ("bstrVal", ctypes.c_wchar_p),
        ("pad", ctypes.c_ulonglong),
    ]


def list_dshow_cameras() -> list[str]:
    if os.name != "nt":
        return []
    try:
        ole32 = ctypes.windll.ole32
        oleaut32 = ctypes.windll.oleaut32
        ole32.CoInitializeEx(None, 0)

        clsid_dev_enum = _GUID(
            0x62BE5D10, 0x60EB, 0x11D0,
            (ctypes.c_ubyte * 8)(0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86),
        )
        iid_dev_enum = _GUID(
            0x29840822, 0x5B84, 0x11D0,
            (ctypes.c_ubyte * 8)(0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86),
        )
        clsid_video_cat = _GUID(
            0x860BB310, 0x5D01, 0x11D0,
            (ctypes.c_ubyte * 8)(0xBD, 0x3B, 0x00, 0xA0, 0xC9, 0x11, 0xCE, 0x86),
        )
        iid_prop_bag = _GUID(
            0x55272A00, 0x42CB, 0x11CE,
            (ctypes.c_ubyte * 8)(0x81, 0x35, 0x00, 0xAA, 0x00, 0x4B, 0xB8, 0x51),
        )

        p_dev_enum = ctypes.c_void_p()
        hr = ole32.CoCreateInstance(
            ctypes.byref(clsid_dev_enum), None, 1,
            ctypes.byref(iid_dev_enum), ctypes.byref(p_dev_enum),
        )
        if hr != 0 or not p_dev_enum:
            return []

        vt = ctypes.cast(
            ctypes.cast(p_dev_enum, ctypes.POINTER(ctypes.c_void_p))[0],
            ctypes.POINTER(ctypes.c_void_p),
        )
        create_enum = ctypes.WINFUNCTYPE(
            ctypes.c_long, ctypes.c_void_p, ctypes.POINTER(_GUID),
            ctypes.POINTER(ctypes.c_void_p), ctypes.c_ulong,
        )(vt[3])
        release_dev = ctypes.WINFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p)(vt[2])

        p_enum = ctypes.c_void_p()
        hr = create_enum(p_dev_enum, ctypes.byref(clsid_video_cat), ctypes.byref(p_enum), 0)
        release_dev(p_dev_enum)
        if hr != 0 or not p_enum:
            return []

        enum_vt = ctypes.cast(
            ctypes.cast(p_enum, ctypes.POINTER(ctypes.c_void_p))[0],
            ctypes.POINTER(ctypes.c_void_p),
        )
        next_fn = ctypes.WINFUNCTYPE(
            ctypes.c_long, ctypes.c_void_p, ctypes.c_ulong,
            ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_ulong),
        )(enum_vt[3])
        release_enum = ctypes.WINFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p)(enum_vt[2])

        names: list[str] = []
        while True:
            p_mon = ctypes.c_void_p()
            fetched = ctypes.c_ulong(0)
            if next_fn(p_enum, 1, ctypes.byref(p_mon), ctypes.byref(fetched)) != 0 or fetched.value == 0:
                break
            mon_vt = ctypes.cast(
                ctypes.cast(p_mon, ctypes.POINTER(ctypes.c_void_p))[0],
                ctypes.POINTER(ctypes.c_void_p),
            )
            bind_storage = ctypes.WINFUNCTYPE(
                ctypes.c_long, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
                ctypes.POINTER(_GUID), ctypes.POINTER(ctypes.c_void_p),
            )(mon_vt[9])
            release_mon = ctypes.WINFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p)(mon_vt[2])

            p_bag = ctypes.c_void_p()
            friendly = f"Camera {len(names)}"
            if bind_storage(p_mon, None, None, ctypes.byref(iid_prop_bag), ctypes.byref(p_bag)) == 0 and p_bag:
                bag_vt = ctypes.cast(
                    ctypes.cast(p_bag, ctypes.POINTER(ctypes.c_void_p))[0],
                    ctypes.POINTER(ctypes.c_void_p),
                )
                read_fn = ctypes.WINFUNCTYPE(
                    ctypes.c_long, ctypes.c_void_p, ctypes.c_wchar_p,
                    ctypes.POINTER(_VARIANT), ctypes.c_void_p,
                )(bag_vt[3])
                release_bag = ctypes.WINFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p)(bag_vt[2])
                var = _VARIANT()
                var.vt = 0
                if read_fn(p_bag, "FriendlyName", ctypes.byref(var), None) == 0 and var.bstrVal:
                    friendly = var.bstrVal
                    oleaut32.VariantClear(ctypes.byref(var))
                release_bag(p_bag)
            release_mon(p_mon)
            names.append(friendly)

        release_enum(p_enum)
        return names
    except Exception:
        return []


def auto_select_camera(cam_names: list[str]) -> int:
    if not cam_names:
        return 0
    best_idx = 0
    best_score = -999
    for idx, name in enumerate(cam_names):
        low = name.lower()
        if "virtual" in low or "obs" in low:
            score = -100
        elif "c922" in low or "c920" in low or "brio" in low or "streamcam" in low:
            score = 100
        elif "logi" in low or "elgato" in low or "razer" in low:
            score = 80
        elif "integrated" in low or "built-in" in low or "front" in low:
            score = 10
        else:
            score = 50
        if score > best_score:
            best_score = score
            best_idx = idx
    return best_idx


def open_camera_high_fps(cam_idx: int, width: int, height: int) -> cv2.VideoCapture:
    backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
    cap = cv2.VideoCapture(cam_idx, backend)
    if not cap.isOpened():
        cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        return cap

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def build_intrinsics_matrix(width: int, height: int, hfov_deg: float) -> np.ndarray:
    f = (width / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    return np.array(
        [
            [f, 0.0, width / 2.0],
            [0.0, f, height / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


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


def pack_single_hand_v2(
    pos: tuple[float, float, float],
    rot: tuple[float, float, float, float],
    ray_uv: tuple[float, float],
    palm_view_cos: float,
    depth_quality: float,
    curls15: list[float],
    splays5: list[float],
    stick_x: float,
    stick_y: float,
    trigger: float,
    grip: float,
    buttons: int,
    confidence: int,
) -> bytes:
    floats35 = [
        pos[0], pos[1], pos[2],
        rot[0], rot[1], rot[2], rot[3],
        ray_uv[0], ray_uv[1],
        palm_view_cos, depth_quality,
        *curls15,
        *splays5,
        stick_x, stick_y, trigger, grip,
    ]
    return struct.pack("<35fBB2x", *floats35, buttons & 0xFF, max(0, min(255, confidence)))


EMPTY_HAND_BYTES = pack_single_hand_v2(
    (0.0, 0.0, -0.45),
    (1.0, 0.0, 0.0, 0.0),
    (0.0, 0.0),
    0.7,
    0.8,
    [0.0] * 15,
    [0.0] * 5,
    0.0,
    0.0,
    0.0,
    0.0,
    0,
    0,
)


def solve_hand_camera_space_pnp(
    obj_3d: np.ndarray,
    img_2d: np.ndarray,
    cam_k: np.ndarray,
) -> tuple[np.ndarray, float]:
    """
    Recupera los 21 puntos 3D en metros en el marco de la cámara OpenCV (+X der, +Y abajo, +Z prof)
    mediante `cv2.solvePnP(..., flags=cv2.SOLVEPNP_SQPNP)`. Si el frame es coplanar/degenerado,
    usa la cuerda máxima de la palma (invariante a la inclinación en pitch/yaw).
    """
    fx = float(cam_k[0, 0])
    fy = float(cam_k[1, 1])
    cx = float(cam_k[0, 2])
    cy = float(cam_k[1, 2])

    try:
        ok, rvec, tvec = cv2.solvePnP(
            obj_3d,
            img_2d,
            cam_k,
            None,
            flags=cv2.SOLVEPNP_SQPNP,
        )
        if ok:
            r_mat, _ = cv2.Rodrigues(rvec)
            pts_cv = (r_mat @ obj_3d.T).T + tvec.ravel()
            wrist_z = float(pts_cv[0, 2])

            if 0.14 <= wrist_z <= 1.40 and float(np.linalg.det(r_mat)) > 0.5:
                proj, _ = cv2.projectPoints(obj_3d, rvec, tvec, cam_k, None)
                err_px = float(
                    np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_2d) ** 2, axis=1)))
                )
                if err_px < 26.0:
                    return pts_cv.astype(np.float32), 0.85
    except cv2.error:
        pass

    # Respaldo invariante al escorzo: toma la cuerda anatómica de la palma menos deformada (máxima px/m)
    px_per_m = 45.0
    for idx_a, idx_b, real_len_m in PALM_CHORDS_METERS:
        chord_px = float(np.linalg.norm(img_2d[idx_a] - img_2d[idx_b]))
        px_per_m = max(px_per_m, chord_px / real_len_m)

    z_fb = float(np.clip(fx / px_per_m, 0.16, 1.30))
    wx = (float(img_2d[0, 0]) - cx) / fx * z_fb
    wy = (float(img_2d[0, 1]) - cy) / fy * z_fb
    wrist_cv = np.array([wx, wy, z_fb], dtype=np.float32)
    pts_cv_fb = (obj_3d - obj_3d[0]).astype(np.float32) + wrist_cv
    return pts_cv_fb, 0.45


def compute_hand_data(
    img_lms,
    world_lms,
    is_right: bool,
    score: float,
    gesture_state: HandGestureState,
    center_offset: np.ndarray,
    cam_k: np.ndarray,
    frame_w: int,
    frame_h: int,
) -> tuple[bytes, np.ndarray, str]:
    obj = np.array([[p.x, p.y, p.z] for p in world_lms], dtype=np.float64)
    img = np.array([[p.x * frame_w, p.y * frame_h] for p in img_lms], dtype=np.float64)

    # 1. Pose 3D métrica en cámara por SQPnP (Z = profundidad real en metros sin distorsión al inclinar)
    pts_cv, depth_quality = solve_hand_camera_space_pnp(obj, img, cam_k)

    # 2. Conversión del marco OpenCV (+X der, +Y abajo, +Z adentro) al marco derecho estándar de cámara
    #    OpenGL/ARKit (+X der, +Y arriba, -Z saliendo del lente; det = +1, rotación pura 180° en X).
    pts_cam = np.column_stack((pts_cv[:, 0], -pts_cv[:, 1], -pts_cv[:, 2])).astype(np.float32)
    wrist_cam = pts_cam[0] - center_offset

    # 3. Orientación 3D de muñeca en espacio cámara alineada al marco neutro OpenVR (handshake pose)
    fwd = normalize(pts_cam[9] - pts_cam[0], np.array([0.0, 0.0, -1.0], dtype=np.float32))
    z_ctrl = -fwd
    up_raw = pts_cam[5] - pts_cam[17]
    up_proj = up_raw - float(np.dot(up_raw, z_ctrl)) * z_ctrl
    y_ctrl = normalize(up_proj, np.array([0.0, 1.0, 0.0], dtype=np.float32))
    x_ctrl = normalize(np.cross(y_ctrl, z_ctrl), np.array([1.0, 0.0, 0.0], dtype=np.float32))
    y_ctrl = normalize(np.cross(z_ctrl, x_ctrl), y_ctrl)

    rot_mat = np.column_stack((x_ctrl, y_ctrl, z_ctrl))
    quat = rotmat_to_quat_wxyz(rot_mat)

    # Pivote del controlador OpenVR (+15 cm compensados hacia -z_ctrl para coincidir con wrist_r/wrist_l)
    ctrl_pos_cam = wrist_cam - z_ctrl * 0.15
    ctrl_depth = max(float(-ctrl_pos_cam[2]), 0.12)
    ray_uv = (float(ctrl_pos_cam[0]) / ctrl_depth, float(ctrl_pos_cam[1]) / ctrl_depth)

    # 4. Métrica de visibilidad anti-oclusión: |n_palma · v_vista|
    palm_normal = normalize(
        np.cross(pts_cam[5] - pts_cam[0], pts_cam[17] - pts_cam[0]),
        np.array([0.0, 0.0, 1.0], dtype=np.float32),
    )
    view_dir = normalize(wrist_cam, np.array([0.0, 0.0, -1.0], dtype=np.float32))
    palm_view_cos = float(np.clip(abs(float(np.dot(palm_normal, view_dir))), 0.05, 1.0))

    # 5. Las 15 flexiones individuales de falanges sobre los puntos 3D métricos `pts_cam`
    curls15: list[float] = []
    for f_idx, chain in enumerate(FINGER_CHAINS):
        for j in range(3):
            p_a = pts_cam[chain[j]]
            p_b = pts_cam[chain[j + 1]]
            p_c = pts_cam[chain[j + 2]]
            v1 = p_b - p_a
            v2 = p_c - p_b
            l1 = float(np.linalg.norm(v1))
            l2 = float(np.linalg.norm(v2))
            if l1 > 1e-5 and l2 > 1e-5:
                cos_ang = float(np.clip(np.dot(v1 / l1, v2 / l2), -1.0, 1.0))
                ang = math.acos(cos_ang)
                if f_idx == 0:
                    min_a = 0.08 if j > 0 else 0.15
                    span_a = 0.85 if j > 0 else 0.65
                else:
                    min_a = 0.10
                    span_a = 1.42
                curl = float(np.clip((ang - min_a) / span_a, 0.0, 1.0))
            else:
                curl = 0.0
            curls15.append(curl)

    # 6. Las 5 aperturas laterales (splay)
    splays5: list[float] = []
    for f_idx, chain in enumerate(FINGER_CHAINS):
        mcp_idx = chain[1]
        pip_idx = chain[2] if f_idx > 0 else chain[3]
        f_dir = pts_cam[pip_idx] - pts_cam[mcp_idx]
        comp_fwd = float(np.dot(f_dir, fwd))
        comp_lat = float(np.dot(f_dir, -y_ctrl))
        if abs(comp_fwd) > 1e-4 or abs(comp_lat) > 1e-4:
            lat_angle = math.atan2(comp_lat, max(comp_fwd, 1e-3))
            delta = lat_angle - NEUTRAL_SPLAY_ANGLES[f_idx]
            splay = float(np.clip(-delta / 0.35, -1.0, 1.0))
        else:
            splay = 0.0
        splays5.append(splay)

    # 7. Gestos VR con histéresis
    thumb_tip = pts_cam[4]
    index_tip = pts_cam[8]
    middle_tip = pts_cam[12]
    ring_tip = pts_cam[16]
    pinky_tip = pts_cam[20]

    dist_index = float(np.linalg.norm(thumb_tip - index_tip))
    dist_middle = float(np.linalg.norm(thumb_tip - middle_tip))
    dist_ring = float(np.linalg.norm(thumb_tip - ring_tip))
    dist_pinky = float(np.linalg.norm(thumb_tip - pinky_tip))

    trigger = float(np.clip((0.058 - dist_index) / 0.034, 0.0, 1.0))

    grip_raw = (
        curls15[6] + curls15[7] +
        curls15[9] + curls15[10] +
        curls15[12] + curls15[13]
    ) / 6.0
    grip = float(np.clip((grip_raw - 0.18) / 0.68, 0.0, 1.0))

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
            gesture_state.stick_anchor = wrist_cam.copy()
        else:
            delta = wrist_cam - gesture_state.stick_anchor
            # En marco cámara (mirando al jugador), mover a tu derecha es -X_cam, acercar al monitor es +Z_cam
            stick_x = float(np.clip(-delta[0] / 0.075, -1.0, 1.0))
            stick_y = float(np.clip(delta[2] / 0.075, -1.0, 1.0))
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

    z_cm = int(round(-float(wrist_cam[2]) * 100.0))
    tags = [f"{z_cm}cm"]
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
    packed = pack_single_hand_v2(
        (float(ctrl_pos_cam[0]), float(ctrl_pos_cam[1]), float(ctrl_pos_cam[2])),
        quat,
        ray_uv,
        palm_view_cos,
        depth_quality,
        curls15,
        splays5,
        stick_x,
        stick_y,
        trigger,
        grip,
        buttons,
        conf_byte,
    )
    return packed, pts_cam[0], " ".join(tags)


def draw_preview(
    raw_frame: np.ndarray,
    result,
    swap_hands: bool,
    fps: float,
    cam_label: str,
    hand_labels_text: dict[int, str],
) -> np.ndarray:
    h_raw, w_raw = raw_frame.shape[:2]
    if w_raw > 960:
        scale = 960.0 / w_raw
        preview_base = cv2.resize(raw_frame, (960, int(h_raw * scale)), interpolation=cv2.INTER_AREA)
    else:
        preview_base = raw_frame

    vis = cv2.flip(preview_base, 1)
    h, w = vis.shape[:2]

    if result and result.hand_landmarks:
        for i, lms in enumerate(result.hand_landmarks):
            cat = result.handedness[i][0].category_name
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
            tag = "DER" if is_right else "IZQ"
            extra = hand_labels_text.get(1 if is_right else 0, "")
            label = f"{tag} {extra}".strip()
            cv2.putText(
                vis,
                label,
                (max(10, wx - 45), max(68, wy + 24)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                2,
                cv2.LINE_AA,
            )

    cv2.rectangle(vis, (0, 0), (w, 56), (20, 20, 20), -1)
    cv2.putText(
        vis,
        f"{cam_label} | {fps:4.1f} FPS | SQPnP 3D + 1-Euro + Kabsch",
        (12, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.54,
        (120, 245, 150),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        vis,
        "[C] Camara  [R] Recentrar  [H] Invertir Izq/Der  [Q] Salir | Indice=Click | Medio=Stick",
        (12, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (175, 220, 255),
        1,
        cv2.LINE_AA,
    )
    return vis


def main() -> int:
    parser = argparse.ArgumentParser(description="SteamVR PC Webcam 31-Bone Hand Skeleton Tracker v2 (SQPnP)")
    parser.add_argument("--camera", type=int, default=-1, help="Indice de webcam (-1 = auto-detectar C922)")
    parser.add_argument("--host", type=str, default="127.0.0.1", help="IP del driver SteamVR")
    parser.add_argument("--port", type=int, default=9944, help="Puerto UDP del driver (9944)")
    parser.add_argument("--width", type=int, default=1280, help="Ancho de captura (1280 para C922 60FPS)")
    parser.add_argument("--height", type=int, default=720, help="Alto de captura (720 para C922 60FPS)")
    parser.add_argument("--hfov-deg", type=float, default=70.4, help="HFOV horizontal en grados (70.4 para C922 16:9)")
    parser.add_argument("--swap-hands", action="store_true", help="Invertir mano izquierda y derecha")
    parser.add_argument("--headless", action="store_true", help="Ejecutar sin ventana de vista previa")
    parser.add_argument("--frames", type=int, default=0, help="Salir tras N fotogramas (0 = infinito)")
    args = parser.parse_args()

    cam_names = list_dshow_cameras()
    if cam_names:
        print("[HandTracker] Camaras detectadas en Windows:")
        for idx, nm in enumerate(cam_names):
            print(f"   [{idx}] {nm}")

    physical_indices = [
        i for i, nm in enumerate(cam_names)
        if "virtual" not in nm.lower() and "obs" not in nm.lower()
    ] or [0, 1]

    cam_idx = args.camera if args.camera >= 0 else auto_select_camera(cam_names)
    cam_name = cam_names[cam_idx] if 0 <= cam_idx < len(cam_names) else f"Camera {cam_idx}"

    model_path = ensure_model(DEFAULT_MODEL_PATH)

    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(model_path)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.45,
        min_hand_presence_confidence=0.45,
        min_tracking_confidence=0.45,
    )

    cap = open_camera_high_fps(cam_idx, args.width, args.height)
    if not cap.isOpened():
        print(f"[ERROR] No se pudo abrir la camara [{cam_idx}] '{cam_name}'.")
        return 1

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or args.width)
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or args.height)
    cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.host, args.port)

    gestures = [HandGestureState(), HandGestureState()]
    center_offset = np.zeros(3, dtype=np.float32)
    last_wrists_raw: list[Optional[np.ndarray]] = [None, None]
    swap_hands = args.swap_hands

    print(
        f"[OK] Usando [{cam_idx}] {cam_name} ({actual_w}x{actual_h} MJPG 60FPS, HFOV={args.hfov_deg}°) "
        f"-> UDP v2 {args.host}:{args.port}"
    )

    t_start = time.perf_counter()
    prev_t = t_start
    fps = 0.0
    last_ts_ms = -1
    frame_count = 0

    with vision.HandLandmarker.create_from_options(options) as landmarker:
        while True:
            ok, raw_frame = cap.read()
            if not ok or raw_frame is None:
                time.sleep(0.003)
                continue

            now = time.perf_counter()
            timestamp_us = time.perf_counter_ns() // 1000
            dt = max(now - prev_t, 1e-4)
            prev_t = now
            fps = fps * 0.88 + (1.0 / dt) * 0.12 if fps > 0.0 else (1.0 / dt)

            ts_ms = int((now - t_start) * 1000.0)
            if ts_ms <= last_ts_ms:
                ts_ms = last_ts_ms + 1
            last_ts_ms = ts_ms

            fh, fw = raw_frame.shape[:2]
            if fw != actual_w or fh != actual_h:
                actual_w, actual_h = fw, fh
                cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)

            if fw > 640:
                infer_h = max(240, int(round(640.0 * fh / fw)))
                infer_bgr = cv2.resize(raw_frame, (640, infer_h), interpolation=cv2.INTER_LINEAR)
            else:
                infer_bgr = raw_frame

            rgb = cv2.cvtColor(infer_bgr, cv2.COLOR_BGR2RGB)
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

                    packed, raw_wrist_cam, status_txt = compute_hand_data(
                        result.hand_landmarks[i],
                        result.hand_world_landmarks[i],
                        is_right,
                        score,
                        gestures[h_idx],
                        center_offset,
                        cam_k,
                        actual_w,
                        actual_h,
                    )
                    tracked[h_idx] = True
                    hand_bytes[h_idx] = packed
                    last_wrists_raw[h_idx] = raw_wrist_cam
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

            header = struct.pack(
                "<8sBBBxQ",
                HAND_MAGIC,
                HAND_PACKET_VERSION_V2,
                HAND_SOURCE_PC_WEBCAM,
                flags,
                timestamp_us,
            )
            pkt = header + hand_bytes[0] + hand_bytes[1]
            try:
                sock.sendto(pkt, target)
            except OSError:
                pass

            if not args.headless:
                cam_label = f"[{cam_idx}] {cam_name} ({actual_w}x{actual_h})"
                vis = draw_preview(raw_frame, result, swap_hands, fps, cam_label, hand_labels_text)
                cv2.imshow("VR-Proyect - Webcam Hand Skeleton Tracker v2", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                elif key in (ord("h"), ord("H")):
                    swap_hands = not swap_hands
                    print(f"[HandTracker] Invertir manos Izq/Der: {swap_hands}")
                elif key in (ord("c"), ord("C")):
                    cap.release()
                    if cam_idx in physical_indices:
                        pos_in = physical_indices.index(cam_idx)
                        cam_idx = physical_indices[(pos_in + 1) % len(physical_indices)]
                    else:
                        cam_idx = physical_indices[0]
                    cam_name = cam_names[cam_idx] if 0 <= cam_idx < len(cam_names) else f"Camera {cam_idx}"
                    cap = open_camera_high_fps(cam_idx, args.width, args.height)
                    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or args.width)
                    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or args.height)
                    cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)
                    fps = 0.0
                    print(f"[HandTracker] Cambiado a [{cam_idx}] {cam_name} ({actual_w}x{actual_h})")
                elif key in (ord("r"), ord("R")):
                    active_pts = [
                        last_wrists_raw[idx]
                        for idx in (0, 1)
                        if tracked[idx] and last_wrists_raw[idx] is not None
                    ]
                    if active_pts:
                        avg = sum(active_pts) / len(active_pts)
                        center_offset[0] = float(avg[0])
                        center_offset[1] = float(avg[1] - (-0.05))
                        center_offset[2] = float(avg[2] - (-0.42))
                        print("[HandTracker] Offset local de manos recentrado.")

            frame_count += 1
            if args.frames > 0 and frame_count >= args.frames:
                break

    cap.release()
    if not args.headless:
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
