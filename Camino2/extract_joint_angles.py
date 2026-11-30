# -*- coding: utf-8 -*-
"""
extract_joint_angles.py
=======================
Práctica: Captura de movimiento + Retargeting a Blender + Preparación para ROS 2
Camino B (Flujo Industrial con Soluciones Freemium)

QUÉ HACE
--------
Recorre el rango de frames de la animación YA retargeteada sobre la Armature del
robot (robot_humanoide_retargeting.blend), calcula los ángulos articulares de
hombros y codos (izquierdo y derecho) y los guarda en `joint_telemetry_ros.csv`
con las columnas `frame`, `timestamp_s` y un ángulo por columna.
Radianes por defecto; grados opcional (UNITS = "deg" o --units deg).

Lee SOLO la Armature del robot, así que funciona igual sin importar qué
herramienta de captura se usó (FreeMoCap, Rokoko, QuickMagic...).
El BONE_MAP NO se modifica: se usa para validar los huesos, detectar el hueso de
torso ("full" + cadena ["torso_quaternion"]) e imprimir las cadenas.

CÓMO EJECUTARLO
---------------
A) Dentro de Blender: workspace "Scripting" -> abrir este archivo -> Run Script.
   (La salida de print() sale en la consola del sistema: Window > Toggle System Console.)
B) Sin interfaz:
   blender -b robot_humanoide_retargeting.blend -P extract_joint_angles.py -- --units rad
   Opciones tras "--": --out RUTA.csv  --units rad|deg  --start N  --end N  --step N
                       --no-limits  --armature NOMBRE_OBJETO

MATEMÁTICA (resumen para la defensa)
------------------------------------
Hombro/cadera (3 GDL), por frame:
  D_hueso = q_pose * q_rest^-1                (giro respecto al reposo, ejes de la armature)
  D_rel   = D_torso^-1 * D_brazo              (se elimina el movimiento del torso)
  D_ros   = C * D_rel * C^-1                  (C: Blender -> REP 103, ver ROBOT_FORWARD_AXIS)
  q_joint = D_ros * q_zero                    (q_zero: giro que lleva "brazo colgando" a tu A-pose)
  (pitch, roll, yaw) = Euler(q_joint, orden 'ZXY')  ->  R = Ry(pitch) * Rx(roll) * Rz(yaw)
  Con ZERO_REFERENCE="arms_down", 0 rad = brazo colgando recto (convención URDF habitual),
  NO tu A-pose. Con "rest", 0 rad = tu pose de reposo.
Codo/rodilla (1 GDL): flex = angulo(v_eslabon_prox, v_eslabon_dist) - angulo_en_reposo
  (v1 = P_codo - P_hombro, v2 = P_muñeca - P_codo; producto escalar, como en la guía).

SINGULARIDAD (Gimbal Lock): con el orden Y-X-Z el 'roll' (eje medio) solo vive en
[-90°, +90°] y en roll = ±90° pitch y yaw se vuelven ambiguos. Por eso el CSV puede
incluir además el cuaternión (INCLUDE_QUATERNIONS = True), que no tiene esa singularidad.

CONVENCIÓN DE SIGNOS (REP 103: X adelante, Y izquierda, Z arriba; rotación positiva = regla de la mano derecha)
  pitch (eje Y):  + = brazo hacia ATRÁS, - = hacia adelante.
  roll  (eje X):  + = abducir el brazo IZQUIERDO; en el derecho abducir da roll negativo.
  Si tu URDF define otro signo, cámbialo en JOINT_SIGN (no toques la matemática).

VÍNCULO CON ROS 2
-----------------
* sensor_msgs/msg/JointState: name[] + position[] (rad) + header.stamp. Cada fila del CSV
  es un mensaje; las columnas (menos frame/timestamp_s) son name[] / position[].
  Es el estado que publica joint_state_broadcaster en /joint_states; en la demo lo
  publicaría un nodo "replay" que lee este CSV (o `ros2 topic pub`).
* trajectory_msgs/msg/JointTrajectory: es lo que consume joint_trajectory_controller
  (topic <controlador>/joint_trajectory o acción FollowJointTrajectory):
  joint_names[] + points[{positions, velocities, time_from_start}].
  Cada fila = 1 punto y timestamp_s = time_from_start. El archivo
  joint_trajectory_ros.json que genera este script ya tiene esa forma (siempre en radianes).
* joint_names deben coincidir con los joints del URDF y con los configurados en el
  controlador (ros2_control YAML). Los límites de abajo son PLACEHOLDERS: cámbialos por los del URDF.
"""

import argparse
import csv
import json
import math
import os
import sys

import bpy
from mathutils import Euler, Matrix, Quaternion, Vector

# ============================================================================
# 1) CONFIGURACIÓN  (edita aquí; el resto del script se deriva de esto)
# ============================================================================

# --- Tu BONE_MAP, SIN MODIFICAR ---------------------------------------------
BONE_MAP = {
    "Chest":      {"mode": "full", "chain": ["torso_quaternion"]},

    "UpperArm.L": {"mode": "aim", "chain": ["torso_quaternion", "left_shoulder_quaternion"]},
    "Forearm.L":  {"mode": "aim", "chain": ["torso_quaternion", "left_elbow_quaternion", "left_shoulder_quaternion"]},
    "UpperArm.R": {"mode": "aim", "chain": ["torso_quaternion", "right_shoulder_quaternion"]},
    "Forearm.R":  {"mode": "aim", "chain": ["torso_quaternion", "right_elbow_quaternion", "right_shoulder_quaternion"]},

    "Thigh.L":    {"mode": "aim", "chain": ["torso_quaternion", "left_hip_quaternion"]},
    "Shin.L":     {"mode": "aim", "chain": ["torso_quaternion", "left_knee_quaternion", "left_hip_quaternion"]},
    "Thigh.R":    {"mode": "aim", "chain": ["torso_quaternion", "right_hip_quaternion"]},
    "Shin.R":     {"mode": "aim", "chain": ["torso_quaternion", "right_knee_quaternion", "right_hip_quaternion"]},
}

ARMATURE_NAME = None   # None = autodetectar la Armature que contiene los huesos del BONE_MAP
TORSO_BONE = None      # None = autodetectar ("full" + cadena ["torso_quaternion"] -> "Chest")

# --- Articulaciones a exportar (cada una referencia huesos de BONE_MAP) -------
#  kind="ball"  -> <prefix>_pitch, _roll, (_yaw)      kind="hinge" -> <prefix>_flex
JOINT_SPECS = [
    dict(prefix="left_shoulder",  kind="ball",  proximal="UpperArm.L"),
    dict(prefix="left_elbow",     kind="hinge", proximal="UpperArm.L", distal="Forearm.L"),
    dict(prefix="right_shoulder", kind="ball",  proximal="UpperArm.R"),
    dict(prefix="right_elbow",    kind="hinge", proximal="UpperArm.R", distal="Forearm.R"),
    # --- MUTACIÓN RÁPIDA: descomenta para añadir caderas/rodillas (ya están en tu BONE_MAP) ---
    # dict(prefix="left_hip",    kind="ball",  proximal="Thigh.L"),
    # dict(prefix="left_knee",   kind="hinge", proximal="Thigh.L", distal="Shin.L"),
    # dict(prefix="right_hip",   kind="ball",  proximal="Thigh.R"),
    # dict(prefix="right_knee",  kind="hinge", proximal="Thigh.R", distal="Shin.R"),
]

# --- Salida --------------------------------------------------------------------
UNITS = "rad"                      # "rad" | "deg"   (el JSON de trayectoria SIEMPRE sale en rad)
FRAME_START = None                 # None = scene.frame_start
FRAME_END = None                   # None = scene.frame_end
FRAME_STEP = 1                     # 2 = un frame de cada dos
OUTPUT_DIR = None                  # None = carpeta del .blend (o tu HOME si no está guardado)
CSV_NAME = "joint_telemetry_ros.csv"
EXPORT_TRAJECTORY_JSON = True      # genera joint_trajectory_ros.json (forma de JointTrajectory)
TRAJECTORY_NAME = "joint_trajectory_ros.json"
FRAME_ID = "base_link"
INCLUDE_YAW = True                 # columna _yaw en hombros/caderas
INCLUDE_QUATERNIONS = False        # añade <prefix>_qw,_qx,_qy,_qz (marco ROS) para articulaciones "ball"

# --- Cinemática ----------------------------------------------------------------
ROBOT_FORWARD_AXIS = "-Y"          # hacia dónde mira tu robot en Blender (vista frontal Num1 => "-Y")
ZERO_REFERENCE = "arms_down"       # "arms_down": 0 = colgando recto | "rest": 0 = tu pose de reposo
EULER_ORDER = "ZXY"                # pitch(Y) -> roll(X) -> yaw(Z);  R = Ry * Rx * Rz

# --- Signos y límites mecánicos (PLACEHOLDERS: reemplaza por los del URDF) ------
APPLY_LIMITS = True                # recorta (clamp) a JOINT_LIMITS_RAD y cuenta los frames recortados
JOINT_SIGN = {
    # "right_shoulder_roll": -1.0,   # ejemplo: invertir el signo para que coincida con tu URDF
}
JOINT_LIMITS_RAD = {               # (mínimo, máximo) en radianes, DESPUÉS de aplicar JOINT_SIGN
    "left_shoulder_pitch":  (-2.0944, 2.0944),
    "left_shoulder_roll":   (-0.3491, 1.5708),
    "left_shoulder_yaw":    (-1.5708, 1.5708),
    "left_elbow_flex":      (0.0, 2.5307),
    "right_shoulder_pitch": (-2.0944, 2.0944),
    "right_shoulder_roll":  (-1.5708, 0.3491),
    "right_shoulder_yaw":   (-1.5708, 1.5708),
    "right_elbow_flex":     (0.0, 2.5307),
    "left_hip_pitch":       (-2.0944, 0.5236),
    "left_hip_roll":        (-0.5236, 0.7854),
    "left_hip_yaw":         (-0.7854, 0.7854),
    "left_knee_flex":       (0.0, 2.4435),
    "right_hip_pitch":      (-2.0944, 0.5236),
    "right_hip_roll":       (-0.7854, 0.5236),
    "right_hip_yaw":        (-0.7854, 0.7854),
    "right_knee_flex":      (0.0, 2.4435),
}

FORWARD_VECTORS = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0)}


# ============================================================================
# 2) UTILIDADES
# ============================================================================

def parse_args():
    """Lee argumentos tras '--' (modo headless). En la GUI no hay '--' y se usan los valores de arriba."""
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser(description="Extrae telemetría articular para ROS 2")
    p.add_argument("--out", default=None, help="ruta del CSV de salida")
    p.add_argument("--units", choices=["rad", "deg"], default=None)
    p.add_argument("--start", type=int, default=None)
    p.add_argument("--end", type=int, default=None)
    p.add_argument("--step", type=int, default=None)
    p.add_argument("--no-limits", action="store_true", help="no recortar a JOINT_LIMITS_RAD")
    p.add_argument("--armature", default=None, help="nombre del objeto Armature del robot")
    return p.parse_args(argv)


def blender_to_ros_matrix(forward_axis):
    """Matriz 3x3 C tal que v_ros = C @ v_blender (REP 103: X adelante, Y izquierda, Z arriba)."""
    f = Vector(FORWARD_VECTORS[forward_axis])
    up = Vector((0.0, 0.0, 1.0))
    left = up.cross(f)
    return Matrix((tuple(f), tuple(left), tuple(up)))


def self_test_euler_convention():
    """Comprueba en tiempo de ejecución que Euler 'ZXY' equivale a R = Ry @ Rx @ Rz."""
    a = Euler((0.3, 0.2, -0.1), EULER_ORDER).to_matrix()
    b = (Matrix.Rotation(0.2, 3, 'Y') @ Matrix.Rotation(0.3, 3, 'X')
         @ Matrix.Rotation(-0.1, 3, 'Z'))
    err = max(abs(a[i][j] - b[i][j]) for i in range(3) for j in range(3))
    if EULER_ORDER != "ZXY" or err > 1e-6:
        raise RuntimeError(
            "EULER_ORDER debe ser 'ZXY' (R = Ry*Rx*Rz). Si lo cambias, ajusta la asignación "
            "pitch/roll/yaw en BallJoint.solve().")


def find_armature(name):
    """Devuelve el objeto Armature del robot (por nombre, activo, o el que más huesos del BONE_MAP tenga)."""
    if name:
        obj = bpy.data.objects.get(name)
        if obj is None or obj.type != 'ARMATURE':
            raise RuntimeError(f"No existe una Armature llamada '{name}'.")
        return obj
    needed = set(BONE_MAP)
    candidates = [o for o in bpy.data.objects if o.type == 'ARMATURE']
    active = bpy.context.active_object
    if active is not None and active.type == 'ARMATURE' and needed <= set(active.data.bones.keys()):
        return active
    best, best_score = None, -1
    for o in candidates:
        score = len(needed & set(o.data.bones.keys()))
        if score > best_score:
            best, best_score = o, score
    if best is None or best_score == 0:
        raise RuntimeError("No hay ninguna Armature con huesos del BONE_MAP en esta escena.")
    if best_score < len(needed):
        print(f"[AVISO] '{best.name}' solo tiene {best_score}/{len(needed)} huesos del BONE_MAP.")
    return best


def detect_torso_bone():
    if TORSO_BONE:
        return TORSO_BONE
    for name, cfg in BONE_MAP.items():
        if cfg["mode"] == "full" and cfg["chain"] == ["torso_quaternion"]:
            return name
    raise RuntimeError("No se encontró hueso de torso en BONE_MAP; define TORSO_BONE.")


def validate(arm_obj, torso):
    bones = arm_obj.data.bones
    missing = [b for b in BONE_MAP if b not in bones]
    if missing:
        raise RuntimeError(f"Huesos del BONE_MAP que NO existen en '{arm_obj.name}': {missing}")
    for spec in JOINT_SPECS:
        for key in ("proximal", "distal"):
            b = spec.get(key)
            if b and b not in BONE_MAP:
                raise RuntimeError(f"{spec['prefix']}: el hueso '{b}' no está en BONE_MAP.")
    print("BONE_MAP (modo y cadena de cada hueso):")
    for name, cfg in BONE_MAP.items():
        print(f"  {name:<11} mode={cfg['mode']:<4}  chain: " + " -> ".join(cfg["chain"]))
    print(f"Hueso de torso de referencia: {torso}")


def check_lateral(arm_obj, torso, C, spec):
    """Avisa si un hueso '.L' no está del lado izquierdo del robot (según ROBOT_FORWARD_AXIS)."""
    bones = arm_obj.data.bones
    dy = (C @ (bones[spec["proximal"]].head_local - bones[torso].head_local)).y
    is_left = spec["prefix"].startswith("left")
    if (dy > 0) != is_left:
        print(f"[AVISO] {spec['proximal']} parece estar en el lado {'derecho' if is_left else 'izquierdo'} "
              f"del robot: revisa ROBOT_FORWARD_AXIS ('{ROBOT_FORWARD_AXIS}') o los nombres .L/.R.")


# ============================================================================
# 3) ARTICULACIONES
# ============================================================================

class BallJoint:
    """Hombro/cadera: 3 GDL (pitch, roll, yaw) + cuaternión, relativos al torso."""
    kind = "ball"

    def __init__(self, spec, bones, torso, C, zero_reference):
        self.prefix = spec["prefix"]
        self.prox = spec["proximal"]
        self.torso = torso
        self.C_q = C.to_quaternion()
        b, t = bones[self.prox], bones[torso]
        self.rest_prox = b.matrix_local.to_quaternion()
        self.rest_torso = t.matrix_local.to_quaternion()
        rest_dir_ros = C @ (b.tail_local - b.head_local).normalized()
        if zero_reference == "arms_down":
            self.q_zero = Vector((0.0, 0.0, -1.0)).rotation_difference(rest_dir_ros)
        else:
            self.q_zero = Quaternion((1.0, 0.0, 0.0, 0.0))
        self.rest_offset_deg = math.degrees(self.q_zero.angle)
        self.names = [self.prefix + "_pitch", self.prefix + "_roll"]
        if INCLUDE_YAW:
            self.names.append(self.prefix + "_yaw")
        self._prev = None

    def solve(self, pbs):
        d_torso = pbs[self.torso].matrix.to_quaternion() @ self.rest_torso.inverted()
        d_prox = pbs[self.prox].matrix.to_quaternion() @ self.rest_prox.inverted()
        d_rel = d_torso.inverted() @ d_prox
        q = (self.C_q @ d_rel @ self.C_q.inverted()) @ self.q_zero
        # euler_compat evita saltos de ±2π entre frames consecutivos
        e = q.to_euler(EULER_ORDER, self._prev) if self._prev is not None else q.to_euler(EULER_ORDER)
        self._prev = e
        out = {self.prefix + "_pitch": e.y, self.prefix + "_roll": e.x}
        if INCLUDE_YAW:
            out[self.prefix + "_yaw"] = e.z
        return out, q


class HingeJoint:
    """Codo/rodilla: 1 GDL, ángulo entre eslabones (producto escalar)."""
    kind = "hinge"

    def __init__(self, spec, bones):
        self.prefix = spec["prefix"]
        self.prox, self.dist = spec["proximal"], spec["distal"]
        bp, bd = bones[self.prox], bones[self.dist]
        self.rest_flex = (bp.tail_local - bp.head_local).angle(bd.tail_local - bd.head_local, 0.0)
        self.rest_offset_deg = math.degrees(self.rest_flex)
        self.names = [self.prefix + "_flex"]

    def solve(self, pbs):
        v1 = pbs[self.prox].tail - pbs[self.prox].head
        v2 = pbs[self.dist].tail - pbs[self.dist].head
        return {self.names[0]: v1.angle(v2, 0.0) - self.rest_flex}, None


def build_joints(arm_obj, torso, C):
    bones = arm_obj.data.bones
    joints = []
    for spec in JOINT_SPECS:
        if spec["kind"] == "ball":
            check_lateral(arm_obj, torso, C, spec)
            joints.append(BallJoint(spec, bones, torso, C, ZERO_REFERENCE))
        elif spec["kind"] == "hinge":
            joints.append(HingeJoint(spec, bones))
        else:
            raise RuntimeError(f"kind desconocido: {spec['kind']}")
    return joints


# ============================================================================
# 4) EXPORTACIÓN
# ============================================================================

def _fmt(x):
    """Formatea a 6 decimales sin escribir '-0.000000'."""
    return f"{(x if abs(x) >= 5e-7 else 0.0):.6f}"


def write_csv(path, names, quat_names, rows_out):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "timestamp_s"] + names + quat_names)
        for r in rows_out:
            w.writerow([r["frame"], _fmt(r["timestamp_s"])]
                       + [_fmt(r[n]) for n in names]
                       + [_fmt(r[n]) for n in quat_names])


def write_trajectory(path, names, rows_rad):
    """JSON con la forma de trajectory_msgs/JointTrajectory (posiciones en rad, velocidades por diferencias centrales)."""
    n = len(rows_rad)
    points = []
    for i, r in enumerate(rows_rad):
        if 0 < i < n - 1:
            dt = rows_rad[i + 1]["timestamp_s"] - rows_rad[i - 1]["timestamp_s"]
            vel = [(rows_rad[i + 1][k] - rows_rad[i - 1][k]) / dt if dt > 0 else 0.0 for k in names]
        else:
            vel = [0.0] * len(names)          # arranca y termina en reposo
        sec, nsec = divmod(int(round(r["timestamp_s"] * 1e9)), 1_000_000_000)
        points.append({"positions": [round(r[k], 6) + 0.0 for k in names],
                       "velocities": [round(v, 6) + 0.0 for v in vel],
                       "time_from_start": {"sec": sec, "nanosec": nsec}})
    msg = {"header": {"frame_id": FRAME_ID}, "joint_names": names, "points": points}
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(msg, fh, indent=1, ensure_ascii=False)


# ============================================================================
# 5) PROGRAMA PRINCIPAL
# ============================================================================

def main():
    args = parse_args()
    units = args.units or UNITS
    use_limits = APPLY_LIMITS and not args.no_limits
    step = max(1, args.step or FRAME_STEP)

    self_test_euler_convention()
    arm_obj = find_armature(args.armature or ARMATURE_NAME)
    torso = detect_torso_bone()
    validate(arm_obj, torso)
    C = blender_to_ros_matrix(ROBOT_FORWARD_AXIS)
    joints = build_joints(arm_obj, torso, C)

    names = [n for j in joints for n in j.names]
    quat_names = []
    if INCLUDE_QUATERNIONS:
        quat_names = [j.prefix + s for j in joints if j.kind == "ball"
                      for s in ("_qw", "_qx", "_qy", "_qz")]

    print("\nPose base (reposo) medida en tu Armature:")
    for j in joints:
        label = "separación respecto a 'colgando recto'" if j.kind == "ball" else "ángulo entre eslabones en reposo"
        print(f"  {j.prefix:<16} {j.rest_offset_deg:6.2f}°  ({label})")

    scene = bpy.context.scene
    fps = scene.render.fps / scene.render.fps_base
    f0 = args.start if args.start is not None else (FRAME_START if FRAME_START is not None else scene.frame_start)
    f1 = args.end if args.end is not None else (FRAME_END if FRAME_END is not None else scene.frame_end)
    original_frame = scene.frame_current

    # --- recorrido de frames ---------------------------------------------------
    rows_rad = []
    clamped = {n: 0 for n in names}
    frames = list(range(f0, f1 + 1, step))
    print(f"\nProcesando {len(frames)} frames ({f0}..{f1}, paso {step}) a {fps:.3f} fps ...")
    try:
        for k, f in enumerate(frames):
            scene.frame_set(f)
            depsgraph = bpy.context.evaluated_depsgraph_get()
            pbs = arm_obj.evaluated_get(depsgraph).pose.bones   # pose YA evaluada (incluye constraints)
            row = {"frame": f, "timestamp_s": (f - f0) / fps}
            for j in joints:
                angles, q = j.solve(pbs)
                for n, v in angles.items():
                    v *= JOINT_SIGN.get(n, 1.0)
                    if use_limits and n in JOINT_LIMITS_RAD:
                        lo, hi = JOINT_LIMITS_RAD[n]
                        if v < lo or v > hi:
                            clamped[n] += 1
                            v = min(max(v, lo), hi)
                    row[n] = v
                if INCLUDE_QUATERNIONS and q is not None:
                    for s, val in zip(("_qw", "_qx", "_qy", "_qz"), (q.w, q.x, q.y, q.z)):
                        row[j.prefix + s] = val
            rows_rad.append(row)
            if k % 50 == 0:
                print(f"  frame {f}  ({k + 1}/{len(frames)})")
    finally:
        scene.frame_set(original_frame)

    # --- unidades de salida -------------------------------------------------------
    conv = math.degrees if units == "deg" else (lambda x: x)
    rows_out = [{**r, **{n: conv(r[n]) for n in names}} for r in rows_rad]

    # --- rutas ------------------------------------------------------------------------
    out_dir = OUTPUT_DIR or (os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.path.expanduser("~"))
    csv_name = CSV_NAME if units == "rad" else CSV_NAME.replace(".csv", "_deg.csv")
    csv_path = args.out or os.path.join(out_dir, csv_name)
    out_dir = os.path.dirname(os.path.abspath(csv_path))
    os.makedirs(out_dir, exist_ok=True)

    write_csv(csv_path, names, quat_names, rows_out)
    if EXPORT_TRAJECTORY_JSON:
        write_trajectory(os.path.join(out_dir, TRAJECTORY_NAME), names, rows_rad)

    stats = {}
    for n in names:
        vals = [r[n] for r in rows_out]
        stats[n] = {"min": min(vals), "max": max(vals), "mean": sum(vals) / len(vals),
                    "clamped_frames": clamped[n]}
    meta = {
        "armature": arm_obj.name, "torso_bone": torso, "units": units, "fps": fps,
        "frame_range": [f0, f1], "frame_step": step, "zero_reference": ZERO_REFERENCE,
        "robot_forward_axis": ROBOT_FORWARD_AXIS, "euler_order": EULER_ORDER,
        "rotation_convention": "R = Ry(pitch) * Rx(roll) * Rz(yaw), REP 103 (X fwd, Y left, Z up)",
        "limits_applied": use_limits,
        "joint_limits_rad": {n: JOINT_LIMITS_RAD.get(n) for n in names},
        "joint_sign": {n: JOINT_SIGN.get(n, 1.0) for n in names},
        "bone_map": BONE_MAP, "stats": stats, "blender_version": bpy.app.version_string,
    }
    with open(os.path.splitext(csv_path)[0] + ".meta.json", "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=2, ensure_ascii=False)

    # --- resumen (útil para el video: verificación de límites) --------------------
    print(f"\nCSV: {csv_path}   unidades: {units}")
    print(f"{'articulación':<22}{'mín':>10}{'máx':>10}{'media':>10}   frames recortados")
    for n in names:
        s = stats[n]
        print(f"{n:<22}{s['min']:>10.3f}{s['max']:>10.3f}{s['mean']:>10.3f}   {s['clamped_frames']}/{len(frames)}")


if __name__ == "__main__":
    main()
