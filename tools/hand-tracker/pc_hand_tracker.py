#!/usr/bin/env python3
"""
PC Webcam Optical Hand & 31-Bone Skeleton Tracker v2.2 para VR-Proyect (SteamVR).

Correcciones de estabilidad y latencia v2.2:
  - Modo asíncrono `RunningMode.LIVE_STREAM` (`detect_async`) por defecto (con opción `--mode video`)
    para no bloquear la captura MJPEG a 60 FPS de la Logitech C922 y despachar UDP al instante.
  - Umbrales afinados de MediaPipe: `min_hand_detection_confidence=0.65` (bloquea manos fantasma y
    saltos falsos), `min_hand_presence_confidence=0.60` y `min_tracking_confidence=0.55` (evita perder
    el rastreo durante movimientos rápidos con los Joy-Cons), configurables por CLI.
  - Bloqueo espacial y temporal 3D de identidad Izquierda/Derecha (impide que las manos se
    intercambien cuando sujetas Joy-Cons que tapan el pulgar/dedos).
  - Profundidad 3D métrica sobre el núcleo rígido de la palma [0,1,5,9,13,17] + `SOLVEPNP_SQPNP`
    acotado y limitador de velocidad en Z.
  - Envía `wrist_cam` pura con bandera `HAND_FLAG_WRIST_PIVOT_V21` (el pivote de 15 cm se aplica en Rust
    con el giroscopio a 200 Hz cuando hay Joy-Cons conectados).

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
import threading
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
HAND_FLAG_WRIST_PIVOT_V21 = 1 << 4

BTN_PRIMARY = 1 << 0    # A (Der) / X (Izq)
BTN_SECONDARY = 1 << 1  # B (Der) / Y (Izq)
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

RIGID_PALM_INDICES = [0, 1, 5, 9, 13, 17]
NEUTRAL_SPLAY_ANGLES = [-0.58, -0.20, 0.0, 0.17, 0.34]

PALM_CHORDS_METERS = [
    (0, 5, 0.088),
    (0, 9, 0.086),
    (0, 17, 0.080),
    (5, 17, 0.074),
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


class HandTrackSlot:
    """Mantiene identidad temporal 3D y estado de gestos para cada mano (0=Izq, 1=Der)."""
    def __init__(self) -> None:
        self.stick_anchor: Optional[np.ndarray] = None
        self.primary_held: bool = False
        self.secondary_held: bool = False
        self.stick_latch: bool = False
        self.last_pos_cam: Optional[np.ndarray] = None
        self.last_seen_time: float = 0.0
        self.last_depth_z: Optional[float] = None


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
    prev_z: Optional[float] = None,
) -> tuple[np.ndarray, float]:
    """
    Estima la posición 3D métrica en cámara OpenCV (+X der, +Y abajo, +Z profundidad) de forma
    100% estable incluso sujetando un Joy-Con:
      1. Intenta `SOLVEPNP_SQPNP` PERO exigiendo que la rotación R sea cercana a la identidad
         (cos(theta_R) > 0.85, ya que `world_lms` ya viene orientado en cámara) y error bajo (< 9 px).
         Esto conserva exactitud sub-milimétrica en manos limpias inclinadas, pero rechaza al instante
         las rotaciones espurias cuando el Joy-Con tapa los dedos.
      2. Si el Joy-Con deforma los dedos, usa el ajuste proyectivo sobre los 6 puntos RÍGIDOS
         de la palma [0, 1, 5, 9, 13, 17] (que ya incluyen el escorzo 3D en `world_lms`) acotado
         por la cuerda anatómica máxima de la palma, con limitador de velocidad en Z.
    """
    fx = float(cam_k[0, 0])
    fy = float(cam_k[1, 1])
    cx = float(cam_k[0, 2])
    cy = float(cam_k[1, 2])

    # Cuerda máxima de la palma (cota estable invariante a inclinación)
    px_per_m = 55.0
    for idx_a, idx_b, real_len_m in PALM_CHORDS_METERS:
        chord_px = float(np.linalg.norm(img_2d[idx_a] - img_2d[idx_b]))
        px_per_m = max(px_per_m, chord_px / real_len_m)
    z_chord = float(np.clip(fx / px_per_m, 0.20, 1.10))

    # Ajuste proyectivo directo R=I sobre el núcleo rígido de la palma [0,1,5,9,13,17]
    palm_obj = obj_3d[RIGID_PALM_INDICES] - obj_3d[0]
    palm_img = img_2d[RIGID_PALM_INDICES]
    u0 = (float(img_2d[0, 0]) - cx) / fx
    v0 = (float(img_2d[0, 1]) - cy) / fy
    num = 0.0
    den = 0.0
    for k in range(1, len(RIGID_PALM_INDICES)):
        uk = (float(palm_img[k, 0]) - cx) / fx
        vk = (float(palm_img[k, 1]) - cy) / fy
        du = uk - u0
        dv = vk - v0
        num += du * (float(palm_obj[k, 0]) - uk * float(palm_obj[k, 2]))
        num += dv * (float(palm_obj[k, 1]) - vk * float(palm_obj[k, 2]))
        den += du * du + dv * dv

    z_palm = z_chord
    quality = 0.65
    if den > 2e-4:
        z_cand = num / den
        if 0.18 <= z_cand <= 1.15 and abs(z_cand - z_chord) < 0.22:
            z_palm = 0.65 * z_cand + 0.35 * z_chord
            quality = 0.80

    # SQPnP completo solo si R no se volteó ni giró falsamente (trace(R) >= 2.65 => ángulo < ~24°)
    pts_cv_result: Optional[np.ndarray] = None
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
            trace_r = float(r_mat[0, 0] + r_mat[1, 1] + r_mat[2, 2])
            pts_cv = (r_mat @ obj_3d.T).T + tvec.ravel()
            wrist_z = float(pts_cv[0, 2])
            if (
                0.18 <= wrist_z <= 1.15
                and float(np.linalg.det(r_mat)) > 0.8
                and trace_r >= 2.60
                and abs(wrist_z - z_palm) <= 0.18
            ):
                proj, _ = cv2.projectPoints(obj_3d, rvec, tvec, cam_k, None)
                err_px = float(
                    np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_2d) ** 2, axis=1)))
                )
                if err_px < 12.0:
                    pts_cv_result = pts_cv.astype(np.float32)
                    quality = 0.85
    except cv2.error:
        pass

    if pts_cv_result is None:
        wrist_cv = np.array([u0 * z_palm, v0 * z_palm, z_palm], dtype=np.float32)
        pts_cv_result = (obj_3d - obj_3d[0]).astype(np.float32) + wrist_cv

    # Limitador de saltos bruscos de profundidad (máximo 7 cm por fotograma de 16 ms = 4.3 m/s)
    if prev_z is not None:
        cur_z = float(pts_cv_result[0, 2])
        clamped_z = float(np.clip(cur_z, prev_z - 0.07, prev_z + 0.07))
        if abs(clamped_z - cur_z) > 1e-5:
            scale_xy = clamped_z / max(cur_z, 0.10)
            new_wrist = np.array(
                [pts_cv_result[0, 0] * scale_xy, pts_cv_result[0, 1] * scale_xy, clamped_z],
                dtype=np.float32,
            )
            pts_cv_result = pts_cv_result - pts_cv_result[0] + new_wrist

    return pts_cv_result, quality


def assign_hands_without_swapping(
    candidates: list[dict],
    slots: list[HandTrackSlot],
    now: float,
    swap_hands: bool,
) -> dict[int, dict]:
    """
    Asigna detecciones a Mano Izquierda (0) y Mano Derecha (1) sin intercambios aleatorios:
      - Si hay 2 manos visibles: usa continuidad 3D respecto al cuadro anterior (< 250 ms),
        y como desempate/inicio usa la posición horizontal física real (en cámara mirando al
        usuario: la mano derecha física del jugador tiene u < u_izquierda, es decir X_cam menor).
      - Si hay 1 sola mano visible: si está muy cerca (< 16 cm) de donde estaba una mano hace
        < 250 ms y lejos de la otra, conserva esa identidad; si no, combina lado físico en X
        con la etiqueta de MediaPipe.
    """
    if not candidates:
        return {}

    # Ordenar por confianza y quedarse máximo con las 2 manos más confiables
    cands = sorted(candidates, key=lambda c: c["score"], reverse=True)[:2]

    # Eliminar duplicados si MediaPipe detectó 2 cajas sobre la misma mano (< 7 cm entre muñecas)
    if len(cands) == 2:
        dist_both = float(np.linalg.norm(cands[0]["wrist_cam"] - cands[1]["wrist_cam"]))
        if dist_both < 0.07:
            cands = [cands[0]]

    left_recent = (now - slots[0].last_seen_time) < 0.25 and slots[0].last_pos_cam is not None
    right_recent = (now - slots[1].last_seen_time) < 0.25 and slots[1].last_pos_cam is not None

    assigned: dict[int, dict] = {}

    if len(cands) == 2:
        p0 = cands[0]["wrist_cam"]
        p1 = cands[1]["wrist_cam"]

        if left_recent and right_recent:
            # Costo de asignación directa (0->Izq, 1->Der) vs cruzada (1->Izq, 0->Der)
            prev_l = slots[0].last_pos_cam
            prev_r = slots[1].last_pos_cam
            cost_direct = float(np.linalg.norm(p0 - prev_l) + np.linalg.norm(p1 - prev_r))
            cost_swapped = float(np.linalg.norm(p1 - prev_l) + np.linalg.norm(p0 - prev_r))
            if cost_direct <= cost_swapped:
                assigned[0], assigned[1] = cands[0], cands[1]
            else:
                assigned[0], assigned[1] = cands[1], cands[0]
        else:
            # En cámara mirando de frente al jugador (sin espejar):
            # X_cam más negativo (izquierda de la imagen) = Mano DERECHA física del jugador!
            if not swap_hands:
                if p0[0] <= p1[0]:
                    assigned[1], assigned[0] = cands[0], cands[1]
                else:
                    assigned[1], assigned[0] = cands[1], cands[0]
            else:
                if p0[0] <= p1[0]:
                    assigned[0], assigned[1] = cands[0], cands[1]
                else:
                    assigned[0], assigned[1] = cands[1], cands[0]
        return assigned

    # Caso: 1 sola mano visible
    c = cands[0]
    p = c["wrist_cam"]
    d_l = float(np.linalg.norm(p - slots[0].last_pos_cam)) if left_recent else 999.0
    d_r = float(np.linalg.norm(p - slots[1].last_pos_cam)) if right_recent else 999.0

    if d_l < 0.16 and d_l + 0.08 < d_r:
        assigned[0] = c
        return assigned
    if d_r < 0.16 and d_r + 0.08 < d_l:
        assigned[1] = c
        return assigned

    # Si está claramente de un lado físico del torso (|X_cam| > 6 cm), el lado físico manda
    # (mucho más fiable que el clasificador de dedos cuando sujetas un Joy-Con)
    x_cam = float(p[0])
    if abs(x_cam) > 0.06:
        is_right = (x_cam < 0.0)
        if swap_hands:
            is_right = not is_right
    else:
        is_right = (c["mp_cat"] == "Left")
        if swap_hands:
            is_right = not is_right

    assigned[1 if is_right else 0] = c
    return assigned


def encode_assigned_hand(
    cand: dict,
    is_right: bool,
    slot: HandTrackSlot,
    center_offset: np.ndarray,
    now: float,
) -> tuple[bytes, str]:
    pts_cam: np.ndarray = cand["pts_cam"]
    depth_quality: float = cand["depth_quality"]
    score: float = cand["score"]

    slot.last_pos_cam = pts_cam[0].copy()
    slot.last_seen_time = now

    wrist_cam = pts_cam[0] - center_offset

    # Orientación 3D de muñeca en espacio cámara
    fwd = normalize(pts_cam[9] - pts_cam[0], np.array([0.0, 0.0, -1.0], dtype=np.float32))
    z_ctrl = -fwd
    up_raw = pts_cam[5] - pts_cam[17]
    up_proj = up_raw - float(np.dot(up_raw, z_ctrl)) * z_ctrl
    y_ctrl = normalize(up_proj, np.array([0.0, 1.0, 0.0], dtype=np.float32))
    x_ctrl = normalize(np.cross(y_ctrl, z_ctrl), np.array([1.0, 0.0, 0.0], dtype=np.float32))
    y_ctrl = normalize(np.cross(z_ctrl, x_ctrl), y_ctrl)

    rot_mat = np.column_stack((x_ctrl, y_ctrl, z_ctrl))
    quat = rotmat_to_quat_wxyz(rot_mat)

    # IMPORTANTE: Enviamos la posición pura de la muñeca `wrist_cam` (y su rayo `ray_uv`),
    # dejando que Rust aplique el offset de 15 cm usando el giroscopio real a 200 Hz si hay Joy-Con.
    w_depth = max(float(-wrist_cam[2]), 0.12)
    ray_uv = (float(wrist_cam[0]) / w_depth, float(wrist_cam[1]) / w_depth)

    palm_normal = normalize(
        np.cross(pts_cam[5] - pts_cam[0], pts_cam[17] - pts_cam[0]),
        np.array([0.0, 0.0, 1.0], dtype=np.float32),
    )
    view_dir = normalize(wrist_cam, np.array([0.0, 0.0, -1.0], dtype=np.float32))
    palm_view_cos = float(np.clip(abs(float(np.dot(palm_normal, view_dir))), 0.05, 1.0))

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

    thumb_tip = pts_cam[4]
    index_tip = pts_cam[8]
    middle_tip = pts_cam[12]
    ring_tip = pts_cam[16]
    pinky_tip = pts_cam[20]

    dist_index = float(np.linalg.norm(thumb_tip - index_tip))
    dist_middle = float(np.linalg.norm(thumb_tip - middle_tip))
    dist_ring = float(np.linalg.norm(thumb_tip - ring_tip))
    dist_pinky = float(np.linalg.norm(thumb_tip - pinky_tip))

    trigger = float(np.clip((0.055 - dist_index) / 0.032, 0.0, 1.0))
    grip_raw = (
        curls15[6] + curls15[7] +
        curls15[9] + curls15[10] +
        curls15[12] + curls15[13]
    ) / 6.0
    grip = float(np.clip((grip_raw - 0.18) / 0.68, 0.0, 1.0))

    is_fist = grip > 0.78 and curls15[3] > 0.65
    if not is_fist:
        if slot.primary_held:
            slot.primary_held = dist_ring < 0.034
        else:
            slot.primary_held = dist_ring < 0.023

        if slot.secondary_held:
            slot.secondary_held = dist_pinky < 0.034
        else:
            slot.secondary_held = dist_pinky < 0.023
    else:
        slot.primary_held = False
        slot.secondary_held = False

    if not is_fist:
        if slot.stick_latch:
            slot.stick_latch = dist_middle < 0.036
        else:
            slot.stick_latch = dist_middle < 0.024
    else:
        slot.stick_latch = False

    stick_x, stick_y = 0.0, 0.0
    if slot.stick_latch:
        if slot.stick_anchor is None:
            slot.stick_anchor = wrist_cam.copy()
        else:
            delta = wrist_cam - slot.stick_anchor
            stick_x = float(np.clip(-delta[0] / 0.075, -1.0, 1.0))
            stick_y = float(np.clip(delta[2] / 0.075, -1.0, 1.0))
            if abs(stick_x) < 0.12:
                stick_x = 0.0
            if abs(stick_y) < 0.12:
                stick_y = 0.0
    else:
        slot.stick_anchor = None

    buttons = 0
    if slot.primary_held:
        buttons |= BTN_PRIMARY
    if slot.secondary_held:
        buttons |= BTN_SECONDARY

    z_cm = int(round(-float(wrist_cam[2]) * 100.0))
    tags = [f"{z_cm}cm"]
    if trigger > 0.55:
        tags.append("TRIG")
    if grip > 0.55:
        tags.append("GRIP")

    conf_byte = int(np.clip(round(score * 255.0), 1, 255))
    packed = pack_single_hand_v2(
        (float(wrist_cam[0]), float(wrist_cam[1]), float(wrist_cam[2])),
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
    return packed, " ".join(tags)


def draw_preview(
    raw_frame: np.ndarray,
    assigned: dict[int, dict],
    fps: float,
    cam_label: str,
    hand_labels_text: dict[int, str],
    mode_label: str = "LIVE_STREAM",
) -> np.ndarray:
    h_raw, w_raw = raw_frame.shape[:2]
    if w_raw > 960:
        scale = 960.0 / w_raw
        preview_base = cv2.resize(raw_frame, (960, int(h_raw * scale)), interpolation=cv2.INTER_AREA)
    else:
        preview_base = raw_frame

    vis = cv2.flip(preview_base, 1)
    h, w = vis.shape[:2]

    for h_idx, cand in assigned.items():
        is_right = (h_idx == 1)
        lms = cand["img_lms"]
        color = (80, 220, 100) if is_right else (255, 190, 60)
        pts_px = [(int((1.0 - lm.x) * w), int(lm.y * h)) for lm in lms]

        for a, b in HAND_CONNECTIONS:
            cv2.line(vis, pts_px[a], pts_px[b], color, 2, cv2.LINE_AA)
        for px, py in pts_px:
            cv2.circle(vis, (px, py), 4, (255, 255, 255), -1, cv2.LINE_AA)

        wx, wy = pts_px[0]
        tag = "DER (R)" if is_right else "IZQ (L)"
        extra = hand_labels_text.get(h_idx, "")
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
        f"{cam_label} | {fps:4.1f} FPS | MediaPipe {mode_label} v2.2",
        (12, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.54,
        (120, 245, 150),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        vis,
        "[C] Camara  [R] Recentrar  [H] Invertir Izq/Der  [Q] Salir",
        (12, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (175, 220, 255),
        1,
        cv2.LINE_AA,
    )
    return vis


def main() -> int:
    parser = argparse.ArgumentParser(description="SteamVR PC Webcam Hand Skeleton Tracker v2.2")
    parser.add_argument("--camera", type=int, default=-1, help="Indice de webcam (-1 = auto-detectar C922)")
    parser.add_argument("--host", type=str, default="127.0.0.1", help="IP del driver SteamVR")
    parser.add_argument("--port", type=int, default=9944, help="Puerto UDP del driver (9944)")
    parser.add_argument("--width", type=int, default=1280, help="Ancho de captura")
    parser.add_argument("--height", type=int, default=720, help="Alto de captura")
    parser.add_argument("--hfov-deg", type=float, default=70.4, help="HFOV horizontal en grados")
    parser.add_argument(
        "--mode",
        type=str,
        choices=["live_stream", "video"],
        default="live_stream",
        help="Modo de MediaPipe HandLandmarker: live_stream (asincrono baja latencia) o video",
    )
    parser.add_argument(
        "--det-conf",
        type=float,
        default=0.65,
        help="min_hand_detection_confidence (0.6-0.7 evita manos fantasma y saltos)",
    )
    parser.add_argument(
        "--pres-conf",
        type=float,
        default=0.60,
        help="min_hand_presence_confidence",
    )
    parser.add_argument(
        "--track-conf",
        type=float,
        default=0.55,
        help="min_tracking_confidence (ligeramente menor para no perder movimientos rapidos)",
    )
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

    cap = open_camera_high_fps(cam_idx, args.width, args.height)
    if not cap.isOpened():
        print(f"[ERROR] No se pudo abrir la camara [{cam_idx}] '{cam_name}'.")
        return 1

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or args.width)
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or args.height)
    cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.host, args.port)

    state_lock = threading.Lock()
    slots = [HandTrackSlot(), HandTrackSlot()]
    center_offset = np.zeros(3, dtype=np.float32)
    swap_hands = args.swap_hands
    latest_assigned: dict[int, dict] = {}
    latest_labels: dict[int, str] = {}
    last_tracked_flags = [False, False]

    t_start = time.perf_counter()
    min_handedness_score = min(0.50, float(args.track_conf))
    use_live_stream = args.mode == "live_stream"
    mode_label = "LIVE_STREAM" if use_live_stream else "VIDEO"

    def process_and_dispatch(result: vision.HandLandmarkerResult, ts_ms: int) -> None:
        nonlocal latest_assigned, latest_labels
        now_cb = t_start + (ts_ms * 0.001)
        timestamp_us_cb = time.perf_counter_ns() // 1000

        with state_lock:
            cur_w, cur_h = actual_w, actual_h
            cur_k = cam_k
            cur_swap = swap_hands
            cur_offset = center_offset.copy()

            candidates: list[dict] = []
            if result and result.hand_landmarks and result.hand_world_landmarks:
                for i in range(len(result.hand_landmarks)):
                    score = float(result.handedness[i][0].score)
                    if score < min_handedness_score:
                        continue
                    cat = result.handedness[i][0].category_name
                    img_lms = result.hand_landmarks[i]
                    world_lms = result.hand_world_landmarks[i]

                    obj = np.array([[p.x, p.y, p.z] for p in world_lms], dtype=np.float64)
                    img = np.array([[p.x * cur_w, p.y * cur_h] for p in img_lms], dtype=np.float64)

                    approx_is_right = (
                        (float(img_lms[0].x) < 0.5) if not cur_swap else (float(img_lms[0].x) >= 0.5)
                    )
                    hint_slot = slots[1 if approx_is_right else 0]
                    prev_z = hint_slot.last_depth_z if (now_cb - hint_slot.last_seen_time) < 0.25 else None

                    pts_cv, dq = solve_hand_camera_space_pnp(obj, img, cur_k, prev_z=prev_z)
                    pts_cam = np.column_stack((pts_cv[:, 0], -pts_cv[:, 1], -pts_cv[:, 2])).astype(np.float32)

                    candidates.append(
                        {
                            "score": score,
                            "mp_cat": cat,
                            "img_lms": img_lms,
                            "pts_cam": pts_cam,
                            "wrist_cam": pts_cam[0],
                            "depth_quality": dq,
                            "z_cv": float(pts_cv[0, 2]),
                        }
                    )

            assigned = assign_hands_without_swapping(candidates, slots, now_cb, cur_swap)

            tracked = [False, False]
            hand_bytes = [EMPTY_HAND_BYTES, EMPTY_HAND_BYTES]
            hand_labels_text: dict[int, str] = {}

            for h_idx in (0, 1):
                if h_idx in assigned:
                    cand = assigned[h_idx]
                    slots[h_idx].last_depth_z = cand["z_cv"]
                    packed, status_txt = encode_assigned_hand(
                        cand,
                        is_right=(h_idx == 1),
                        slot=slots[h_idx],
                        center_offset=cur_offset,
                        now=now_cb,
                    )
                    tracked[h_idx] = True
                    hand_bytes[h_idx] = packed
                    hand_labels_text[h_idx] = status_txt
                else:
                    slots[h_idx].stick_anchor = None
                    slots[h_idx].stick_latch = False
                    slots[h_idx].primary_held = False
                    slots[h_idx].secondary_held = False

            latest_assigned = assigned
            latest_labels = hand_labels_text
            last_tracked_flags[0] = tracked[0]
            last_tracked_flags[1] = tracked[1]

        flags = HAND_FLAG_WRIST_PIVOT_V21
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
            timestamp_us_cb,
        )
        pkt = header + hand_bytes[0] + hand_bytes[1]
        try:
            sock.sendto(pkt, target)
        except OSError:
            pass

    def live_stream_callback(
        result: vision.HandLandmarkerResult,
        _output_image: mp.Image,
        timestamp_ms: int,
    ) -> None:
        process_and_dispatch(result, timestamp_ms)

    if use_live_stream:
        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model_path)),
            running_mode=vision.RunningMode.LIVE_STREAM,
            num_hands=2,
            min_hand_detection_confidence=float(args.det_conf),
            min_hand_presence_confidence=float(args.pres_conf),
            min_tracking_confidence=float(args.track_conf),
            result_callback=live_stream_callback,
        )
    else:
        options = vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model_path)),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
            min_hand_detection_confidence=float(args.det_conf),
            min_hand_presence_confidence=float(args.pres_conf),
            min_tracking_confidence=float(args.track_conf),
        )

    print(
        f"[OK] Usando [{cam_idx}] {cam_name} ({actual_w}x{actual_h} MJPG 60FPS, HFOV={args.hfov_deg}°) "
        f"| MediaPipe mode={mode_label} (det={args.det_conf:.2f}, pres={args.pres_conf:.2f}, track={args.track_conf:.2f}) "
        f"-> UDP v2.2 {args.host}:{args.port}"
    )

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
            dt = max(now - prev_t, 1e-4)
            prev_t = now
            fps = fps * 0.88 + (1.0 / dt) * 0.12 if fps > 0.0 else (1.0 / dt)

            ts_ms = int((now - t_start) * 1000.0)
            if ts_ms <= last_ts_ms:
                ts_ms = last_ts_ms + 1
            last_ts_ms = ts_ms

            fh, fw = raw_frame.shape[:2]
            if fw != actual_w or fh != actual_h:
                with state_lock:
                    actual_w, actual_h = fw, fh
                    cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)

            if fw > 640:
                infer_h = max(240, int(round(640.0 * fh / fw)))
                infer_bgr = cv2.resize(raw_frame, (640, infer_h), interpolation=cv2.INTER_LINEAR)
            else:
                infer_bgr = raw_frame

            rgb = cv2.cvtColor(infer_bgr, cv2.COLOR_BGR2RGB)
            mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

            if use_live_stream:
                landmarker.detect_async(mp_img, ts_ms)
            else:
                res = landmarker.detect_for_video(mp_img, ts_ms)
                process_and_dispatch(res, ts_ms)

            if not args.headless:
                with state_lock:
                    vis_assigned = dict(latest_assigned)
                    vis_labels = dict(latest_labels)
                cam_label = f"[{cam_idx}] {cam_name} ({actual_w}x{actual_h})"
                vis = draw_preview(raw_frame, vis_assigned, fps, cam_label, vis_labels, mode_label)
                cv2.imshow("VR-Proyect - Webcam Hand Skeleton Tracker v2.2", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                elif key in (ord("h"), ord("H")):
                    with state_lock:
                        swap_hands = not swap_hands
                        cur_sw = swap_hands
                    print(f"[HandTracker] Invertir manos Izq/Der: {cur_sw}")
                elif key in (ord("c"), ord("C")):
                    cap.release()
                    if cam_idx in physical_indices:
                        pos_in = physical_indices.index(cam_idx)
                        cam_idx = physical_indices[(pos_in + 1) % len(physical_indices)]
                    else:
                        cam_idx = physical_indices[0]
                    cam_name = cam_names[cam_idx] if 0 <= cam_idx < len(cam_names) else f"Camera {cam_idx}"
                    cap = open_camera_high_fps(cam_idx, args.width, args.height)
                    with state_lock:
                        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or args.width)
                        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or args.height)
                        cam_k = build_intrinsics_matrix(actual_w, actual_h, args.hfov_deg)
                    fps = 0.0
                    print(f"[HandTracker] Cambiado a [{cam_idx}] {cam_name} ({actual_w}x{actual_h})")
                elif key in (ord("r"), ord("R")):
                    with state_lock:
                        active_pts = [
                            slots[idx].last_pos_cam
                            for idx in (0, 1)
                            if last_tracked_flags[idx] and slots[idx].last_pos_cam is not None
                        ]
                        if active_pts:
                            avg = sum(active_pts) / len(active_pts)
                            center_offset[0] = float(avg[0])
                            center_offset[1] = float(avg[1] - (-0.05))
                            center_offset[2] = float(avg[2] - (-0.45))
                            print("[HandTracker] Offset local de manos recentrado.")

            frame_count += 1
            if args.frames > 0 and frame_count >= args.frames:
                if use_live_stream:
                    time.sleep(0.03)
                break

    cap.release()
    if not args.headless:
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
