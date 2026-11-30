#!/usr/bin/env python3
"""
mocap_producer.py  -  PROCESO PRODUCTOR (Python externo)   |   Implementa spec.md v1.0

Cámara (OpenCV) -> MediaPipe PoseLandmarker (33 world landmarks, metros) -> Filtro One Euro
-> marcos M->B->R -> vectores de eslabón / ángulos / cuaterniones -> UDP 127.0.0.1:5005 (JSON del §4)
y, en paralelo, mensaje sensor_msgs/JointState (§8) como JSON (y opcionalmente publicado con rclpy).

Ejemplos
  python mocap_producer.py                       # cámara 0, ventana de vista previa
  python mocap_producer.py --synthetic           # SIN cámara: esqueleto animado (para probar Blender)
  python mocap_producer.py --video baile.mp4 --no-preview
  python mocap_producer.py --fc-min 0.5 --beta 15 --port 5005

Teclas en la ventana:  q/ESC salir | c calibrar (de pie, de frente, quieto) | m espejo de la vista previa

Secciones:  1 CONFIG | 2 FILTRO ONE EURO | 3 CUATERNIONES | 4 PIPELINE (matemática) | 5 ROS 2
            6 UDP | 7 FUENTES (MediaPipe / sintético) | 8 MAIN
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import time
import urllib.request
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

# =====================================================================================
# 1. CONFIG  (todo lo "mutable en vivo" está aquí arriba y con nombre explícito)
# =====================================================================================
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005

# Filtro One Euro (spec §5.5). Landmarks en METROS => velocidades ~1 m/s => beta grande.
ONE_EURO_FC_MIN = 1.0      # Hz   fc_min: corte en reposo. Menor = menos temblor, más retardo en reposo.
ONE_EURO_BETA = 8.0        # Hz/(m/s)  beta: cuánto sube el corte con la velocidad. Mayor = menos retardo al moverse.
ONE_EURO_D_CUTOFF = 1.0    # Hz   suavizado de la estimación de velocidad

VIS_MIN = 0.5              # visibilidad mínima para confiar en un landmark
OCCLUSION_RELEASE_MS = 1500  # tras este tiempo ocluida, la extremidad vuelve suavemente al reposo
OCCLUSION_TAU_S = 0.4

# Marcos de referencia (spec §2). Vector columna: p_B = M_TO_BLENDER @ p_M
#   M: +X derecha de imagen (=izq. persona), +Y ABAJO, +Z hacia el FONDO (se aleja de la cámara)
#   B: +X izq. de la persona, +Y atrás (el frente del robot es -Y), +Z ARRIBA
#   R: +X adelante, +Y izquierda, +Z arriba (REP 103)
M_TO_BLENDER = np.array([[1.0, 0.0, 0.0],
                         [0.0, 0.0, 1.0],
                         [0.0, -1.0, 0.0]])       # B = ( x_M,  z_M, -y_M )   <- fila 2: signo de la profundidad
B_TO_ROS = np.array([[0.0, -1.0, 0.0],
                     [1.0, 0.0, 0.0],
                     [0.0, 0.0, 1.0]])            # R = (-y_B,  x_B,  z_B)
M_TO_ROS = B_TO_ROS @ M_TO_BLENDER                # R = (-z_M,  x_M, -y_M)

DOWN = np.array([0.0, 0.0, -1.0])                 # dirección de un miembro colgando (marco B)

# Landmarks que se envían (índices MediaPipe Pose)
SENT_LANDMARKS: Dict[int, str] = {
    0: "NOSE",
    11: "LEFT_SHOULDER", 12: "RIGHT_SHOULDER", 13: "LEFT_ELBOW", 14: "RIGHT_ELBOW",
    15: "LEFT_WRIST", 16: "RIGHT_WRIST",
    23: "LEFT_HIP", 24: "RIGHT_HIP", 25: "LEFT_KNEE", 26: "RIGHT_KNEE",
    27: "LEFT_ANKLE", 28: "RIGHT_ANKLE",
}
# (clave, índices proximal-medio-distal)
LIMBS = {
    "left_arm": ("left", "shoulder", "elbow", (11, 13, 15)),
    "right_arm": ("right", "shoulder", "elbow", (12, 14, 16)),
    "left_leg": ("left", "hip", "knee", (23, 25, 27)),
    "right_leg": ("right", "hip", "knee", (24, 26, 28)),
}
TORSO_IDS = (11, 12, 23, 24)

MODEL_URLS = {  # archivos .task oficiales de MediaPipe (Tasks API)
    v: f"https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_{v}/float16/latest/pose_landmarker_{v}.task"
    for v in ("lite", "full", "heavy")
}


# =====================================================================================
# 2. FILTRO ONE EURO (implementado desde cero; Casiez, Roussel, Vogel - CHI 2012)
# =====================================================================================
class OneEuroFilter:
    """Filtro pasa-bajos de primer orden con frecuencia de corte adaptativa.

    fc = fc_min + beta * |velocidad_suavizada|
    Reposo: velocidad ~0  -> fc = fc_min (bajo)  -> mucho suavizado, sin temblor.
    Rápido: velocidad alta -> fc sube           -> poco suavizado, sin desfase.
    Funciona sobre arrays numpy (cada componente con su propio fc) y con Δt variable.
    """

    def __init__(self, fc_min: float = ONE_EURO_FC_MIN, beta: float = ONE_EURO_BETA,
                 d_cutoff: float = ONE_EURO_D_CUTOFF):
        self.fc_min, self.beta, self.d_cutoff = fc_min, beta, d_cutoff
        self.reset()

    def reset(self):
        self._x: Optional[np.ndarray] = None
        self._dx: Optional[np.ndarray] = None
        self._t: Optional[float] = None

    @staticmethod
    def _alpha(fc, dt: float):
        tau = 1.0 / (2.0 * math.pi * fc)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t: float) -> np.ndarray:
        x = np.asarray(x, dtype=float)
        if self._t is None:
            self._x, self._dx, self._t = x.copy(), np.zeros_like(x), t
            return x.copy()
        dt = max(t - self._t, 1e-6)
        dx = (x - self._x) / dt                                    # velocidad cruda
        a_d = self._alpha(self.d_cutoff, dt)
        self._dx = a_d * dx + (1.0 - a_d) * self._dx               # velocidad suavizada
        fc = self.fc_min + self.beta * np.abs(self._dx)            # corte adaptativo
        a = self._alpha(fc, dt)
        self._x = a * x + (1.0 - a) * self._x                      # salida filtrada
        self._t = t
        return self._x.copy()


# =====================================================================================
# 3. CUATERNIONES  (formato [w, x, y, z], igual que mathutils.Quaternion)
# =====================================================================================
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def unit(v, eps: float = 1e-12) -> np.ndarray:
    n = np.linalg.norm(v)
    return np.asarray(v, float) / n if n > eps else np.asarray(v, float) * 0.0


def q_mul(a, b) -> np.ndarray:
    """Producto de Hamilton a⊗b (aplica b primero, luego a)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def q_conj(q) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_rotate(q, v) -> np.ndarray:
    u = np.asarray(q[1:], float)
    v = np.asarray(v, float)
    return v + 2.0 * q[0] * np.cross(u, v) + 2.0 * np.cross(u, np.cross(u, v))


def q_from_axis_angle(axis, angle: float) -> np.ndarray:
    s = math.sin(angle / 2.0)
    return np.array([math.cos(angle / 2.0), axis[0] * s, axis[1] * s, axis[2] * s])


def q_from_matrix(R) -> np.ndarray:
    """Matriz de rotación 3x3 -> cuaternión (método de Shepperd, estable), con w >= 0."""
    m = np.asarray(R, float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = np.array([(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s])
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = np.array([(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s])
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = np.array([(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s])
    q = q / np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def q_slerp(a, b, t: float) -> np.ndarray:
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = float(a @ b)
    if d < 0:                     # doble cobertura: q y -q son la misma rotación -> camino corto
        b, d = -b, -d
    if d > 0.9995:                # casi iguales: interpolación lineal normalizada
        r = a + t * (b - a)
        return r / np.linalg.norm(r)
    th = math.acos(d)
    return (math.sin((1 - t) * th) * a + math.sin(t * th) * b) / math.sin(th)


def _perpendicular(a) -> np.ndarray:
    helper = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    return unit(np.cross(a, helper))


def swing(a, b) -> np.ndarray:
    """Cuaternión de la rotación MÁS CORTA que lleva el vector a sobre el vector b."""
    a, b = unit(a), unit(b)
    c = float(np.clip(a @ b, -1.0, 1.0))
    axis = np.cross(a, b)
    n = float(np.linalg.norm(axis))
    if n < 1e-9:
        return IDENTITY.copy() if c > 0 else q_from_axis_angle(_perpendicular(a), math.pi)
    return q_from_axis_angle(axis / n, math.acos(c))


def hinge(v1, v2) -> Tuple[float, np.ndarray]:
    """Spec §5.1.  theta = arccos(clamp(v1·v2 / (|v1||v2|)));  u = v1×v2/|v1×v2|;
    q = [cos(theta/2), u sin(theta/2)].  Devuelve (theta, q)."""
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0, IDENTITY.copy()
    theta = math.acos(float(np.clip((v1 @ v2) / (n1 * n2), -1.0, 1.0)))
    cr = np.cross(v1, v2)
    nc = float(np.linalg.norm(cr))
    if nc < 1e-9:
        if theta < 1.0:
            return theta, IDENTITY.copy()                      # brazo recto
        return theta, q_from_axis_angle(_perpendicular(v1), theta)   # doblado 180°: eje arbitrario ⟂ v1
    return theta, q_from_axis_angle(cr / nc, theta)


# =====================================================================================
# 4. PIPELINE: landmarks world (marco M, metros) -> paquete UDP del contrato (spec §4)
# =====================================================================================
def torso_frame(B: Dict[int, np.ndarray]) -> Optional[np.ndarray]:
    """Spec §5.2. Columnas = (izquierda, atrás, arriba) del torso expresadas en el marco B."""
    mid_sh = (B[11] + B[12]) / 2.0
    mid_hip = (B[23] + B[24]) / 2.0
    z = unit(mid_sh - mid_hip)
    a = (B[11] - B[12]) + (B[23] - B[24])
    x = a - (a @ z) * z
    if np.linalg.norm(z) < 1e-6 or np.linalg.norm(x) < 1e-6:
        return None
    x = unit(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


@dataclass
class _LimbState:
    q_prox: np.ndarray            # hombro / cadera (relativo al torso)
    q_mid: np.ndarray             # codo / rodilla
    theta: float
    bad_since: Optional[float] = None
    t_last: float = 0.0


class PoseProcessor:
    def __init__(self, fc_min=ONE_EURO_FC_MIN, beta=ONE_EURO_BETA, d_cutoff=ONE_EURO_D_CUTOFF,
                 vis_min=VIS_MIN):
        self.filters = {i: OneEuroFilter(fc_min, beta, d_cutoff) for i in SENT_LANDMARKS}
        self.vis_min = vis_min
        self.R_calib = np.eye(3)
        self.T_last = np.eye(3)
        self.torso_q = IDENTITY.copy()
        self.limbs = {k: _LimbState(IDENTITY.copy(), IDENTITY.copy(), 0.0) for k in LIMBS}
        self.torso_bad = False

    def calibrate(self):
        """De pie, de frente y quieto: el torso actual pasa a ser la orientación canónica (anula inclinación de cámara)."""
        self.R_calib = self.T_last.T @ self.R_calib

    def _hold_or_update(self, st: _LimbState, ok: bool, t: float, compute):
        if ok:
            st.bad_since = None
            st.q_prox, st.q_mid, st.theta = compute()
        else:
            if st.bad_since is None:
                st.bad_since = t
            if (t - st.bad_since) * 1000.0 > OCCLUSION_RELEASE_MS:     # ocluida demasiado: relajar al reposo
                a = 1.0 - math.exp(-max(t - st.t_last, 0.0) / OCCLUSION_TAU_S)
                st.q_prox = q_slerp(st.q_prox, IDENTITY, a)
                st.q_mid = q_slerp(st.q_mid, IDENTITY, a)
                st.theta *= (1.0 - a)
        st.t_last = t

    def process(self, world: np.ndarray, vis: np.ndarray, t_s: float, timestamp_ms: int, frame_id: int):
        # 1) One Euro en el marco M (metros) -> 2) M -> B (+ calibración)
        M = {i: self.filters[i](world[i], t_s) for i in SENT_LANDMARKS}
        B = {i: self.R_calib @ (M_TO_BLENDER @ p) for i, p in M.items()}

        # 3) torso
        T = torso_frame(B)
        torso_ok = T is not None and all(vis[i] >= self.vis_min for i in TORSO_IDS)
        if torso_ok:
            self.T_last = T
            self.torso_q = q_from_matrix(T)
        T_use = self.T_last
        held = [] if torso_ok else ["torso"]

        # 4) miembros: vectores de eslabón, ángulo, eje, cuaternión (en el marco del torso)
        jr = {"torso_quaternion": [round(float(c), 6) for c in self.torso_q]}
        for key, (side, prox, mid, (ia, ib, ic)) in LIMBS.items():
            ok = all(vis[i] >= self.vis_min for i in (ia, ib, ic))

            def compute(ia=ia, ib=ib, ic=ic):
                v1 = T_use.T @ (B[ib] - B[ia])                    # v1 = P_codo  - P_hombro   (en marco del torso)
                v2 = T_use.T @ (B[ic] - B[ib])                    # v2 = P_muñeca - P_codo
                theta, q_hinge = hinge(v1, v2)                     # θ por producto punto, eje por producto cruz
                return swing(DOWN, v1), q_hinge, theta             # hombro/cadera: giro esférico de DOWN -> v1

            st = self.limbs[key]
            self._hold_or_update(st, ok, t_s, compute)
            if not ok:
                held.append(key)
            jr[f"{side}_{prox}_quaternion"] = [round(float(c), 6) for c in st.q_prox]
            jr[f"{side}_{mid}_quaternion"] = [round(float(c), 6) for c in st.q_mid]
            jr[f"{side}_{mid}_angle_rad"] = round(float(st.theta), 6)

        packet = {
            "timestamp_ms": int(timestamp_ms),
            "frame_id": int(frame_id),
            "landmarks": {str(i): {"name": nm, "x": round(float(M[i][0]), 5), "y": round(float(M[i][1]), 5),
                                   "z": round(float(M[i][2]), 5), "visibility": round(float(vis[i]), 3)}
                          for i, nm in SENT_LANDMARKS.items()},
            "joint_rotations": jr,
        }
        return packet, {"held": held, "B": B}


# =====================================================================================
# 5. ROS 2:  sensor_msgs/msg/JointState  (spec §8)
# =====================================================================================
JOINT_NAMES = [
    "left_shoulder_pitch", "left_shoulder_roll", "left_elbow_flex",
    "right_shoulder_pitch", "right_shoulder_roll", "right_elbow_flex",
    "left_hip_pitch", "left_hip_roll", "left_knee_flex",
    "right_hip_pitch", "right_hip_roll", "right_knee_flex",
]
# Límites de EJEMPLO en rad. REEMPLAZAR por los del URDF real del humanoide.
JOINT_LIMITS = {
    "shoulder_pitch": (-math.pi / 2, math.pi / 2), "shoulder_roll": (-0.35, math.pi),
    "elbow_flex": (0.0, 2.62),
    "hip_pitch": (-0.52, 2.09), "hip_roll": (-0.35, 0.87), "knee_flex": (0.0, 2.44),
}


def ros_pitch_roll(q_prox, side_sign: int) -> Tuple[float, float]:
    """Dirección del miembro en el torso (marco B) -> marco R -> (pitch, roll).  Spec §8.
    pitch = asin(d_fwd);  roll = atan2(s*d_left, -d_up).  Singular en |pitch| = 90° (roll := 0)."""
    d_T = q_rotate(np.asarray(q_prox, float), DOWN)
    d_R = B_TO_ROS @ d_T
    pitch = math.asin(float(np.clip(d_R[0], -1.0, 1.0)))
    if math.cos(pitch) < 1e-3:
        return pitch, 0.0
    return pitch, math.atan2(side_sign * d_R[1], -d_R[2])


class JointStateBuilder:
    def __init__(self, frame_id: str = "base_link"):
        self.frame_id = frame_id
        self.prev_pos: Optional[list] = None
        self.prev_ms: Optional[int] = None
        self.clamped = 0

    def _clip(self, name: str, value: float) -> float:
        lo, hi = JOINT_LIMITS[name.split("_", 1)[1]]
        c = min(max(value, lo), hi)
        if c != value:
            self.clamped += 1
        return c

    def build(self, jr: dict, timestamp_ms: int) -> dict:
        pos = []
        for side, s in (("left", 1), ("right", -1)):
            p, r = ros_pitch_roll(jr[f"{side}_shoulder_quaternion"], s)
            pos += [p, r, jr[f"{side}_elbow_angle_rad"]]
        for side, s in (("left", 1), ("right", -1)):
            p, r = ros_pitch_roll(jr[f"{side}_hip_quaternion"], s)
            pos += [p, r, jr[f"{side}_knee_angle_rad"]]
        pos = [self._clip(n, v) for n, v in zip(JOINT_NAMES, pos)]
        if self.prev_pos is None:
            vel = [0.0] * len(pos)
        else:
            dt = max((timestamp_ms - self.prev_ms) / 1000.0, 1e-3)
            vel = [(a - b) / dt for a, b in zip(pos, self.prev_pos)]
        self.prev_pos, self.prev_ms = pos, timestamp_ms
        return {
            "header": {"stamp": {"sec": timestamp_ms // 1000, "nanosec": (timestamp_ms % 1000) * 1_000_000},
                       "frame_id": self.frame_id},
            "name": list(JOINT_NAMES),
            "position": [round(v, 6) for v in pos],       # rad
            "velocity": [round(v, 6) for v in vel],       # rad/s
            "effort": [],                                  # no se estima par: el mensaje permite campos vacíos
        }


class Ros2Publisher:
    """OPCIONAL (--ros2). Requiere un entorno con rclpy (ROS 2 instalado). No probado en el sandbox de desarrollo."""

    def __init__(self, topic: str = "/joint_states"):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        self._rclpy, self._JointState = rclpy, JointState
        rclpy.init()
        self.node = Node("mocap_producer")
        self.pub = self.node.create_publisher(JointState, topic, 10)

    def publish(self, msg: dict):
        m = self._JointState()
        m.header.stamp.sec = msg["header"]["stamp"]["sec"]
        m.header.stamp.nanosec = msg["header"]["stamp"]["nanosec"]
        m.header.frame_id = msg["header"]["frame_id"]
        m.name, m.position, m.velocity, m.effort = msg["name"], msg["position"], msg["velocity"], msg["effort"]
        self.pub.publish(m)

    def close(self):
        self.node.destroy_node()
        self._rclpy.shutdown()


# =====================================================================================
# 6. UDP (no bloqueante: sendto sobre un datagrama nunca espera ACK)
# =====================================================================================
class UdpSender:
    def __init__(self, host: str = UDP_HOST, port: int = UDP_PORT):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sent = 0

    def send(self, packet: dict) -> int:
        data = json.dumps(packet, separators=(",", ":")).encode("utf-8")
        try:
            self.sock.sendto(data, self.addr)
            self.sent += 1
        except OSError:
            return 0
        return len(data)

    def close(self):
        self.sock.close()


# =====================================================================================
# 7. FUENTES DE DATOS
# =====================================================================================
@dataclass
class Detection:
    world: np.ndarray            # (33,3) metros, marco M
    vis: np.ndarray              # (33,)
    norm: Optional[np.ndarray]   # (33,2) normalizadas [0,1], SOLO para dibujar el overlay


class TasksBackend:
    """MediaPipe Tasks API (PoseLandmarker). Es la API vigente."""

    def __init__(self, model_path: str):
        import mediapipe as mp
        from mediapipe.tasks.python import vision
        self.mp = mp
        opts = vision.PoseLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO, num_poses=1,
            min_pose_detection_confidence=0.5, min_pose_presence_confidence=0.5, min_tracking_confidence=0.5)
        self.det = vision.PoseLandmarker.create_from_options(opts)
        self._last_ts = -1

    def process(self, frame_bgr, ts_ms: int) -> Optional[Detection]:
        import cv2
        ts_ms = max(int(ts_ms), self._last_ts + 1)                 # VIDEO exige timestamps estrictamente crecientes
        self._last_ts = ts_ms
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        res = self.det.detect_for_video(self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb), ts_ms)
        if not res.pose_world_landmarks:
            return None
        w, n = res.pose_world_landmarks[0], res.pose_landmarks[0]
        world = np.array([[l.x, l.y, l.z] for l in w], float)
        vis = np.array([(l.visibility if l.visibility is not None else 1.0) for l in w], float)
        norm = np.array([[l.x, l.y] for l in n], float)
        return Detection(world, vis, norm)


class LegacyBackend:
    """mp.solutions.pose: solo si tu versión de mediapipe todavía la incluye."""

    def __init__(self):
        import mediapipe as mp
        # smooth_landmarks=False: el suavizado lo hace NUESTRO One Euro (evita doble filtrado y permite medirlo).
        self.pose = mp.solutions.pose.Pose(static_image_mode=False, model_complexity=1, smooth_landmarks=False,
                                           enable_segmentation=False, min_detection_confidence=0.5,
                                           min_tracking_confidence=0.5)

    def process(self, frame_bgr, ts_ms: int) -> Optional[Detection]:
        import cv2
        res = self.pose.process(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
        if res.pose_world_landmarks is None:
            return None
        world = np.array([[l.x, l.y, l.z] for l in res.pose_world_landmarks.landmark], float)
        vis = np.array([l.visibility for l in res.pose_world_landmarks.landmark], float)
        norm = np.array([[l.x, l.y] for l in res.pose_landmarks.landmark], float)
        return Detection(world, vis, norm)


def ensure_model(path: str, variant: str) -> str:
    if os.path.exists(path):
        return path
    url = MODEL_URLS[variant]
    print(f"[producer] Descargando modelo {variant} ({url}) ...")
    try:
        urllib.request.urlretrieve(url, path)
    except Exception as e:  # noqa: BLE001
        sys.exit(f"[producer] No pude descargar el modelo ({e}).\n"
                 f"  Descárgalo a mano desde https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker#models\n"
                 f"  y pásalo con --model RUTA.task")
    return path


def make_backend(args):
    try:
        import mediapipe as mp
    except ImportError:
        sys.exit("[producer] Falta mediapipe:  pip install mediapipe opencv-python numpy")
    if hasattr(mp, "solutions") and hasattr(getattr(mp, "solutions"), "pose") and not args.model:
        print("[producer] Backend: mp.solutions.pose (API antigua)")
        return LegacyBackend()
    path = ensure_model(args.model or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                    f"pose_landmarker_{args.model_variant}.task"),
                        args.model_variant)
    print(f"[producer] Backend: PoseLandmarker (Tasks API) con {os.path.basename(path)}")
    return TasksBackend(path)


# ---- Fuente sintética: esqueleto con movimiento conocido (sin cámara) ---------------------------
BODY = dict(sh_half=0.19, hip_half=0.10, torso=0.50, upper_arm=0.30, forearm=0.26, thigh=0.42, shin=0.40)


def dir_from_pitch_roll(pitch: float, roll: float, side_sign: int) -> np.ndarray:
    """Inversa de ros_pitch_roll: (pitch, roll) -> dirección unitaria en el marco B (torso)."""
    d_R = np.array([math.sin(pitch), side_sign * math.cos(pitch) * math.sin(roll), -math.cos(pitch) * math.cos(roll)])
    return B_TO_ROS.T @ d_R


def bend_toward(d1: np.ndarray, theta: float, toward: np.ndarray) -> np.ndarray:
    """Gira d1 un ángulo theta hacia el vector 'toward' (da el eslabón distal para un codo/rodilla)."""
    g = toward - (toward @ d1) * d1
    if np.linalg.norm(g) < 1e-6:
        g = np.array([1.0, 0.0, 0.0])
    return math.cos(theta) * d1 + math.sin(theta) * unit(g)


def synthetic_pose_B(params: dict, torso_R: Optional[np.ndarray] = None) -> Dict[int, np.ndarray]:
    """Construye los 13 landmarks en el marco B a partir de (pitch, roll, theta) por miembro. Origen = centro de caderas."""
    fwd, back = np.array([0.0, -1.0, 0.0]), np.array([0.0, 1.0, 0.0])
    b = BODY
    P: Dict[int, np.ndarray] = {}
    P[23], P[24] = np.array([b["hip_half"], 0, 0]), np.array([-b["hip_half"], 0, 0])
    P[11], P[12] = np.array([b["sh_half"], 0, b["torso"]]), np.array([-b["sh_half"], 0, b["torso"]])
    P[0] = np.array([0.0, -0.05, b["torso"] + 0.2])
    for key, (side, _, _, (ia, ib, ic)) in LIMBS.items():
        s = 1 if side == "left" else -1
        pitch, roll, theta = params[key]
        d1 = dir_from_pitch_roll(pitch, roll, s)
        is_arm = key.endswith("arm")
        L1, L2 = (b["upper_arm"], b["forearm"]) if is_arm else (b["thigh"], b["shin"])
        d2 = bend_toward(d1, theta, fwd if is_arm else back)
        P[ib] = P[ia] + L1 * d1
        P[ic] = P[ib] + L2 * d2
    if torso_R is not None:
        P = {i: torso_R @ p for i, p in P.items()}
    return P


def rot_z(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
def rot_x(a): c, s = math.cos(a), math.sin(a); return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


class SyntheticSource:
    """Genera world landmarks (marco M, metros) de un cuerpo animado + ruido gaussiano (σ = noise_m)."""

    def __init__(self, noise_m: float = 0.004, seed: int = 1):
        self.noise, self.rng = noise_m, np.random.default_rng(seed)

    @staticmethod
    def params_at(t: float) -> Tuple[dict, np.ndarray]:
        w = 2 * math.pi
        params = {
            "left_arm": (0.25 * math.sin(w * 0.3 * t), 0.35 + 0.9 * (0.5 + 0.5 * math.sin(w * 0.4 * t)),
                         0.3 + 0.9 * (0.5 + 0.5 * math.sin(w * 0.8 * t))),
            "right_arm": (0.6 * math.sin(w * 0.3 * t + 1.0), 0.25, 0.5 + 0.4 * math.sin(w * 0.5 * t)),
            "left_leg": (0.30 * math.sin(w * 0.5 * t), 0.08, 0.4 + 0.4 * math.sin(w * 0.5 * t)),
            "right_leg": (-0.30 * math.sin(w * 0.5 * t), -0.05, 0.4 - 0.4 * math.sin(w * 0.5 * t)),
        }
        torso_R = rot_z(math.radians(12) * math.sin(w * 0.2 * t)) @ rot_x(math.radians(5) * math.sin(w * 0.15 * t))
        return params, torso_R

    def sample(self, t: float, noise: bool = True) -> Detection:
        params, torso_R = self.params_at(t)
        PB = synthetic_pose_B(params, torso_R)
        world = np.zeros((33, 3))
        for i, p in PB.items():
            world[i] = M_TO_BLENDER.T @ p                       # B -> M (inversa de una rotación = transpuesta)
        if noise:
            world += self.rng.normal(0.0, self.noise, world.shape)
        return Detection(world, np.ones(33), None)


# =====================================================================================
# 8. MAIN
# =====================================================================================
OVERLAY_LINES = [(11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23), (12, 24), (23, 24),
                 (23, 25), (25, 27), (24, 26), (26, 28)]


def draw_overlay(frame, det: Detection, info: dict, pkt: dict, fps: float, mirror: bool):
    import cv2
    h, w = frame.shape[:2]
    if det.norm is not None:
        pts = {i: (int(det.norm[i][0] * w), int(det.norm[i][1] * h)) for i in SENT_LANDMARKS}
        for a, b in OVERLAY_LINES:
            cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)
        for p in pts.values():
            cv2.circle(frame, p, 4, (0, 200, 255), -1)
    jr = pkt["joint_rotations"]
    txt = [f"frame {pkt['frame_id']}  {fps:4.1f} fps  UDP->{UDP_HOST}:{UDP_PORT}",
           f"codo izq {math.degrees(jr['left_elbow_angle_rad']):5.1f} deg  der {math.degrees(jr['right_elbow_angle_rad']):5.1f} deg",
           f"ocluido/mantenido: {', '.join(info['held']) or '-'}"]
    for k, s in enumerate(txt):
        cv2.putText(frame, s, (10, 22 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    return cv2.flip(frame, 1) if mirror else frame


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Productor de MoCap: MediaPipe -> One Euro -> cuaterniones -> UDP/ROS2")
    ap.add_argument("--host", default=UDP_HOST)
    ap.add_argument("--port", type=int, default=UDP_PORT)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--video", help="archivo de video en vez de cámara")
    ap.add_argument("--synthetic", action="store_true", help="esqueleto animado sin cámara")
    ap.add_argument("--duration", type=float, default=0.0, help="segundos antes de terminar (0 = infinito)")
    ap.add_argument("--fps", type=float, default=30.0, help="solo --synthetic")
    ap.add_argument("--fc-min", type=float, default=ONE_EURO_FC_MIN)
    ap.add_argument("--beta", type=float, default=ONE_EURO_BETA)
    ap.add_argument("--d-cutoff", type=float, default=ONE_EURO_D_CUTOFF)
    ap.add_argument("--model", help="ruta a pose_landmarker_*.task")
    ap.add_argument("--model-variant", choices=["lite", "full", "heavy"], default="full")
    ap.add_argument("--no-preview", action="store_true")
    ap.add_argument("--debug-axes", action="store_true", help="imprime la muñeca izq. respecto al hombro (marco B) para validar signos")
    ap.add_argument("--ros2", action="store_true", help="publicar JointState con rclpy (si está disponible)")
    ap.add_argument("--sample-frame", type=int, default=60, help="frame en que se escribe ros2_joint_states_sample.json")
    ap.add_argument("--sample-out", default="ros2_joint_states_sample.json")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    sender = UdpSender(args.host, args.port)
    proc = PoseProcessor(args.fc_min, args.beta, args.d_cutoff)
    jsb = JointStateBuilder()
    ros = None
    if args.ros2:
        try:
            ros = Ros2Publisher()
        except Exception as e:  # noqa: BLE001
            print(f"[producer] ROS 2 no disponible ({e}); continúo sin publicar.")

    cap = backend = synth = None
    if args.synthetic:
        synth = SyntheticSource()
        print(f"[producer] Fuente SINTÉTICA a {args.fps:.0f} fps -> udp://{args.host}:{args.port}")
    else:
        import cv2
        backend = make_backend(args)
        src = args.video if args.video else args.camera
        cap = cv2.VideoCapture(src, cv2.CAP_DSHOW) if (os.name == "nt" and not args.video) else cv2.VideoCapture(src)
        if not cap.isOpened():
            sys.exit("[producer] No pude abrir la cámara/video.")
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    preview = not args.no_preview and not args.synthetic
    mirror = True
    frame_id, wrote_sample, t0, fps, t_prev = 0, False, time.perf_counter(), 0.0, time.perf_counter()
    print("[producer] Corriendo. q/ESC para salir, c para calibrar.")
    try:
        while True:
            now = time.perf_counter()
            if args.duration and now - t0 > args.duration:
                break
            frame = None
            if synth:
                det = synth.sample(now - t0)
            else:
                ok, frame = cap.read()
                if not ok:
                    break
                ts = cap.get(cv2.CAP_PROP_POS_MSEC) if args.video else (now - t0) * 1000.0
                det = backend.process(frame, int(ts))
            if det is None:                                   # sin persona: no se envía nada (spec §7)
                if preview and frame is not None:
                    cv2.imshow("mocap_producer", cv2.flip(frame, 1) if mirror else frame)
                    if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                        break
                continue

            frame_id += 1
            ts_ms = int(time.time() * 1000)
            pkt, info = proc.process(det.world, det.vis, now, ts_ms, frame_id)
            sender.send(pkt)
            msg = jsb.build(pkt["joint_rotations"], ts_ms)
            if ros:
                ros.publish(msg)
            if frame_id >= args.sample_frame and not wrote_sample:
                with open(args.sample_out, "w", encoding="utf-8") as f:
                    json.dump(msg, f, indent=2)
                wrote_sample = True
                print(f"[producer] Escrito {args.sample_out} (frame {frame_id})")
            if args.debug_axes and frame_id % 15 == 0:
                d = info["B"][15] - info["B"][11]
                print(f"[axes] muñeca izq. - hombro izq. (B) = x {d[0]:+.2f}  y {d[1]:+.2f}  z {d[2]:+.2f}  "
                      "(mano al frente => y<0; mano arriba => z>0; hacia tu izquierda => x>0)")

            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-6)
            t_prev = now
            if synth:
                time.sleep(max(0.0, 1.0 / args.fps - (time.perf_counter() - now)))
            elif preview:
                cv2.imshow("mocap_producer", draw_overlay(frame, det, info, pkt, fps, mirror))
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("c"):
                    proc.calibrate()
                    print("[producer] Calibrado: el torso actual es la orientación de referencia.")
                if key == ord("m"):
                    mirror = not mirror
    except KeyboardInterrupt:
        pass
    finally:
        if cap is not None:
            cap.release()
        if preview:
            import cv2
            cv2.destroyAllWindows()
        if ros:
            ros.close()
        sender.close()
        print(f"[producer] Fin. Paquetes enviados: {sender.sent} | recortes a límites URDF: {jsb.clamped}")


if __name__ == "__main__":
    main()
