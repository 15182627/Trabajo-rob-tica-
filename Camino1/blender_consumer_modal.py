"""
blender_consumer_modal.py  -  PROCESO CONSUMIDOR (dentro de Blender)   |   Implementa spec.md v1.1

USO:  Scripting > Text Editor > Open este archivo > Alt+P   (con tu armature en la escena)
      Detener: ESC  (o clic derecho) con el cursor sobre cualquier área de Blender.
      Si algo no calza: EDITA SOLO la sección 1 (CONFIG y BONE_MAP). Los nombres de hueso son los de TU armature.

Qué hace (spec §6, §7, §9):
  recibe datagramas UDP con un socket NO bloqueante, dentro de un Operator modal movido por un TIMER;
  valida el paquete; compone los cuaterniones de `joint_rotations`; resuelve la rotación LOCAL de cada hueso
  (independiente de pose T/A y del roll del hueso) y la escribe en pose.bones[n].rotation_quaternion.

Secciones:  1 CONFIG + BONE_MAP | 2 SOLVER de huesos | 3 RECEPTOR UDP | 4 OPERATOR MODAL | 5 REGISTRO
"""
import json
import math
import socket
import time
import traceback

import bpy
from mathutils import Quaternion, Vector

# =====================================================================================
# 1. CONFIG  (todo lo que se edita para tu robot está en esta sección)
# =====================================================================================
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005                  # debe coincidir con --port del productor

ARMATURE_NAME = None             # None = objeto activo si es armature; si no, la primera armature de la escena

TIMER_S = 1.0 / 60.0             # periodo del TIMER del modal (el productor envía ~30 Hz)
MAX_DRAIN = 256                  # tope de datagramas leídos por tick (bucle ACOTADO, nunca while True)
SLERP_ALPHA = 0.35               # fracción del camino hacia el objetivo que se recorre en cada tick (0..1)
STALE_TIMEOUT_S = 0.5            # sin paquetes durante este tiempo => "SIN SEÑAL"
ON_SIGNAL_LOSS = "hold"          # "hold": congela la pose | "rest": vuelve suavemente a la pose de reposo
RESET_POSE_ON_EXIT = True        # al detener (ESC) deja los huesos controlados en reposo

# Dirección de un brazo/pierna colgando recto en el marco B. DEBE ser igual a DOWN del productor.
DOWN = Vector((0.0, 0.0, -1.0))

# BONE_MAP:  nombre del hueso en TU armature -> cómo se calcula su orientación.
#   "mode": "full"  el hueso adopta la orientación completa  q_world = chain[0] ⊗ chain[1] ⊗ ...
#           "aim"   el hueso apunta (su eje Y) hacia  d = q_world ▷ DOWN  con torsión mínima respecto a su padre
#   "chain": claves de `joint_rotations` que se componen de izquierda a derecha (spec §5.3)
BONE_MAP = {
    "Torso":      {"mode": "full", "chain": ["torso_quaternion"]},

    "UpperArm.L": {"mode": "aim", "chain": ["torso_quaternion", "left_shoulder_quaternion"]},
    "ForeArm.L":  {"mode": "aim", "chain": ["torso_quaternion", "left_elbow_quaternion", "left_shoulder_quaternion"]},
    "UpperArm.R": {"mode": "aim", "chain": ["torso_quaternion", "right_shoulder_quaternion"]},
    "ForeArm.R":  {"mode": "aim", "chain": ["torso_quaternion", "right_elbow_quaternion", "right_shoulder_quaternion"]},

    "Thigh.L":    {"mode": "aim", "chain": ["torso_quaternion", "left_hip_quaternion"]},
    "Shin.L":     {"mode": "aim", "chain": ["torso_quaternion", "left_knee_quaternion", "left_hip_quaternion"]},
    "Thigh.R":    {"mode": "aim", "chain": ["torso_quaternion", "right_hip_quaternion"]},
    "Shin.R":     {"mode": "aim", "chain": ["torso_quaternion", "right_knee_quaternion", "right_hip_quaternion"]},
}

# Mutación rápida: signo por eje del cuaternión LOCAL resultante (x, y, z). (-1, 1, 1) invierte el giro alrededor
# del eje X local de ese hueso. Déjalo vacío si el solver ya calza con tu rig.
AXIS_SIGN = {
    # "ForeArm.L": (-1, 1, 1),
}


# =====================================================================================
# 2. SOLVER DE HUESOS  (spec §6)
# =====================================================================================
def shortest_arc(a: Vector, b: Vector) -> Quaternion:
    """Giro más corto que lleva a sobre b:  eje = a×b/|a×b|,  ángulo = arccos(clamp(a·b))."""
    a, b = a.normalized(), b.normalized()
    c = max(-1.0, min(1.0, a.dot(b)))
    axis = a.cross(b)
    if axis.length < 1e-9:
        if c > 0:
            return Quaternion((1.0, 0.0, 0.0, 0.0))
        helper = Vector((1.0, 0.0, 0.0)) if abs(a.x) < 0.9 else Vector((0.0, 1.0, 0.0))
        return Quaternion(a.cross(helper).normalized(), math.pi)       # opuestos: cualquier eje ⟂ a
    return Quaternion(axis.normalized(), math.acos(c))


class BoneSolver:
    """Convierte objetivos (orientación completa o dirección) en rotation_quaternion LOCAL de cada hueso.

    Para un hueso b con padre p (todo en espacio de la armature):
        D(b) = R_pose(b) · R_rest(b)⁻¹            ("delta" respecto a su reposo)
        modo aim :  S = shortest_arc(y_rest(b), D(p)⁻¹ · d)      basis = R_rest(b)⁻¹ · S · R_rest(b)
        modo full:  S = D(p)⁻¹ · q_world                          basis = R_rest(b)⁻¹ · S · R_rest(b)
        D(b) = D(p) · S
    'aim' se resuelve RELATIVO al padre: la rotación relativa es un giro puro (eje ⟂ al hueso), sin torsión
    espuria en codos y rodillas.  Huesos del camino que no están en BONE_MAP conservan su basis actual.
    """

    def __init__(self, arm_obj):
        self.arm = arm_obj
        bones = arm_obj.data.bones
        self.rest = {b.name: b.matrix_local.to_3x3().normalized().to_quaternion() for b in bones}
        self.y_rest = {b.name: (self.rest[b.name] @ Vector((0.0, 1.0, 0.0))) for b in bones}
        self.parent = {b.name: (b.parent.name if b.parent else None) for b in bones}
        driven = set(BONE_MAP)
        needed = set()
        for n in driven:                      # hueso controlado + todos sus ancestros
            while n is not None and n not in needed:
                needed.add(n)
                n = self.parent[n]
        depth = {}

        def d(n):
            if n not in depth:
                depth[n] = 0 if self.parent[n] is None else 1 + d(self.parent[n])
            return depth[n]
        self.order = sorted(needed, key=d)    # padres antes que hijos

    def solve(self, targets: dict) -> dict:
        """targets: {bone: ("full", Quaternion) | ("aim", Vector)} en marco B -> {bone: basis Quaternion}."""
        rw = self.arm.matrix_world.to_quaternion()      # marco B (mundo) -> espacio de la armature
        rw_inv = rw.inverted()
        delta, basis_out = {}, {}
        for name in self.order:
            p = self.parent[name]
            d_p = delta[p] if p is not None else Quaternion((1.0, 0.0, 0.0, 0.0))
            r = self.rest[name]
            if name in targets:
                mode, val = targets[name]
                if mode == "full":
                    s = d_p.inverted() @ (rw_inv @ val @ rw)
                else:
                    s = shortest_arc(self.y_rest[name], d_p.inverted() @ (rw_inv @ val))
                basis = r.inverted() @ s @ r
                sign = AXIS_SIGN.get(name)
                if sign:
                    basis = Quaternion((basis.w, basis.x * sign[0], basis.y * sign[1], basis.z * sign[2]))
                    basis.normalize()
                    s = r @ basis @ r.inverted()
                basis_out[name] = basis
            else:
                basis = self.arm.pose.bones[name].rotation_quaternion.copy()
                s = r @ basis @ r.inverted()
            delta[name] = d_p @ s
        return basis_out


def compose(packet_rot: dict, chain: list):
    q = Quaternion((1.0, 0.0, 0.0, 0.0))
    for key in chain:
        q = q @ packet_rot[key]
    return q


def packet_to_targets(rot: dict) -> dict:
    """rot: joint_rotations ya convertido a Quaternion. Devuelve targets para BoneSolver.solve."""
    targets = {}
    for bone, cfg in BONE_MAP.items():
        q_world = compose(rot, cfg["chain"])
        targets[bone] = ("full", q_world) if cfg["mode"] == "full" else ("aim", q_world @ DOWN)
    return targets


def find_armature(context):
    if ARMATURE_NAME:
        obj = bpy.data.objects.get(ARMATURE_NAME)
        if obj is None or obj.type != 'ARMATURE':
            raise RuntimeError(f"No existe una armature llamada '{ARMATURE_NAME}'.")
        return obj
    act = context.view_layer.objects.active
    if act is not None and act.type == 'ARMATURE':
        return act
    for o in context.scene.objects:
        if o.type == 'ARMATURE':
            return o
    raise RuntimeError("No hay ninguna armature en la escena.")


def check_bone_map(arm_obj):
    missing = [b for b in BONE_MAP if b not in arm_obj.pose.bones]
    if missing:
        names = ", ".join(sorted(b.name for b in arm_obj.data.bones))
        raise RuntimeError(f"Huesos de BONE_MAP que no existen en '{arm_obj.name}': {missing}.\n"
                           f"Huesos disponibles: {names}\nEdita BONE_MAP (sección 1).")


# =====================================================================================
# 3. RECEPTOR UDP  (no bloqueante)
# =====================================================================================
class UdpReceiver:
    def __init__(self, host=UDP_HOST, port=UDP_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)          # <<< LÍNEA CLAVE NO BLOQUEANTE: recvfrom() nunca espera
        self.last_id = -1
        self.received = self.lost = self.stale = self.bad = 0
        self.latency_ms = 0.0
        self.t_last_packet = None

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    @staticmethod
    def _validate(pkt):
        """Devuelve {clave: Quaternion} de joint_rotations (+ 'angle' como float) o None si el paquete no sirve."""
        for k in ("timestamp_ms", "frame_id", "landmarks", "joint_rotations"):
            if k not in pkt:
                return None
        rot = {}
        for k, v in pkt["joint_rotations"].items():
            if k.endswith("quaternion"):
                if len(v) != 4 or not all(math.isfinite(c) for c in v):
                    return None
                q = Quaternion(v)
                if q.magnitude < 1e-6:
                    return None
                q.normalize()                  # tolera redondeo del JSON; la doble cobertura se maneja en el slerp
                rot[k] = q
        return rot

    def poll_latest(self):
        """Drena el buffer del SO (máx. MAX_DRAIN datagramas) y devuelve (rot, packet) del más reciente, o None.
        Los paquetes viejos que quedaron detrás de uno más nuevo se descartan: latencia mínima > completitud."""
        latest = None
        for _ in range(MAX_DRAIN):
            try:
                data, _addr = self.sock.recvfrom(65535)
            except BlockingIOError:            # buffer vacío: volver YA a la GUI
                break
            except (ConnectionResetError, InterruptedError):
                continue
            try:
                pkt = json.loads(data.decode("utf-8"))
                fid = int(pkt["frame_id"])
                rot = self._validate(pkt)
            except (ValueError, KeyError, TypeError, AttributeError, UnicodeDecodeError):
                self.bad += 1
                continue
            if rot is None:
                self.bad += 1
                continue
            if fid <= self.last_id:            # duplicado o reordenado
                self.stale += 1
                continue
            if self.last_id >= 0 and fid > self.last_id + 1:
                self.lost += fid - self.last_id - 1
            self.last_id = fid
            self.received += 1
            self.t_last_packet = time.monotonic()
            self.latency_ms = time.time() * 1000.0 - float(pkt["timestamp_ms"])
            latest = (rot, pkt)
        return latest

    def seconds_since_packet(self):
        return float("inf") if self.t_last_packet is None else time.monotonic() - self.t_last_packet


# =====================================================================================
# 4. OPERATOR MODAL
# =====================================================================================
_NS_KEY = "mocap_consumer_state"           # sobrevive a re-ejecuciones del script (Alt+P otra vez)


def _redraw_3d(context):
    for win in context.window_manager.windows:
        for area in win.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()


class MOCAP_OT_udp_consumer(bpy.types.Operator):
    bl_idname = "wm.mocap_udp_consumer"
    bl_label = "Mocap UDP Consumer (modal, no bloqueante)"

    def invoke(self, context, event):
        ns = bpy.app.driver_namespace
        old = ns.get(_NS_KEY)
        if old:                                         # instancia previa de este script: soltar su puerto
            old["rx"].close()
        try:
            self.arm = find_armature(context)
            check_bone_map(self.arm)
            self.rx = UdpReceiver()
        except (RuntimeError, OSError) as e:
            self.report({'ERROR'}, str(e))
            print("[mocap]", e)
            return {'CANCELLED'}
        self.gen = (old["gen"] + 1) if old else 1
        ns[_NS_KEY] = {"gen": self.gen, "rx": self.rx}
        self.solver = BoneSolver(self.arm)
        self.saved_mode = {}
        self.current = {}
        self.target = {}
        for n in BONE_MAP:
            pb = self.arm.pose.bones[n]
            self.saved_mode[n] = pb.rotation_mode
            pb.rotation_mode = 'QUATERNION'
            self.current[n] = pb.rotation_quaternion.copy()
            self.target[n] = self.current[n].copy()
        wm = context.window_manager
        self._timer = wm.event_timer_add(TIMER_S, window=context.window)
        wm.modal_handler_add(self)
        print(f"[mocap] Escuchando udp://{UDP_HOST}:{UDP_PORT} -> armature '{self.arm.name}'. ESC para detener.")
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if self.gen != bpy.app.driver_namespace.get(_NS_KEY, {}).get("gen"):
            self._shutdown(context)                     # otra instancia tomó el relevo
            return {'CANCELLED'}
        if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
            self._shutdown(context)
            return {'CANCELLED'}
        if event.type != 'TIMER':
            return {'PASS_THROUGH'}                     # la GUI (orbitar, menús, teclas) sigue funcionando
        try:
            self._tick(context)
        except Exception:                               # nunca dejar el modal colgado ni la GUI sin respuesta
            traceback.print_exc()
            self._shutdown(context)
            return {'CANCELLED'}
        return {'RUNNING_MODAL'}

    # ---- un tick del timer ------------------------------------------------------------------
    def _tick(self, context):
        got = self.rx.poll_latest()                     # no bloqueante
        if got is not None:
            rot, _pkt = got
            for bone, basis in self.solver.solve(packet_to_targets(rot)).items():
                self.target[bone] = basis
        no_signal = self.rx.seconds_since_packet() > STALE_TIMEOUT_S
        if no_signal and ON_SIGNAL_LOSS == "rest":
            for bone in self.target:
                self.target[bone] = Quaternion((1.0, 0.0, 0.0, 0.0))
        for bone, tgt in self.target.items():
            cur = self.current[bone]
            if cur.dot(tgt) < 0.0:                      # q y -q son la misma rotación: tomar el camino corto
                tgt = Quaternion((-tgt.w, -tgt.x, -tgt.y, -tgt.z))
            cur = cur.slerp(tgt, SLERP_ALPHA)
            self.current[bone] = cur
            self.arm.pose.bones[bone].rotation_quaternion = cur
        rx = self.rx
        state = "SIN SEÑAL" if no_signal else f"lat {rx.latency_ms:4.0f} ms"
        context.workspace.status_text_set(
            f"Mocap UDP :{UDP_PORT} | {state} | recibidos {rx.received} | perdidos {rx.lost} | "
            f"descartados {rx.stale + rx.bad} | ESC = detener")
        _redraw_3d(context)

    def cancel(self, context):
        self._shutdown(context)

    def _shutdown(self, context):
        wm = context.window_manager
        if getattr(self, "_timer", None) is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None
        if getattr(self, "rx", None) is not None:
            self.rx.close()
        if getattr(self, "arm", None) is not None and RESET_POSE_ON_EXIT:
            for n, mode in self.saved_mode.items():
                pb = self.arm.pose.bones[n]
                pb.rotation_quaternion = Quaternion((1.0, 0.0, 0.0, 0.0))
                pb.rotation_mode = mode
        try:
            context.workspace.status_text_set(None)
        except Exception:                               # noqa: BLE001
            pass
        ns = bpy.app.driver_namespace
        if ns.get(_NS_KEY, {}).get("gen") == getattr(self, "gen", None):
            ns.pop(_NS_KEY, None)
        print("[mocap] Detenido.")


# =====================================================================================
# 5. REGISTRO / ARRANQUE (Alt+P)
# =====================================================================================
def register():
    try:
        bpy.utils.unregister_class(MOCAP_OT_udp_consumer)
    except (RuntimeError, ValueError):
        pass
    bpy.utils.register_class(MOCAP_OT_udp_consumer)


def unregister():
    bpy.utils.unregister_class(MOCAP_OT_udp_consumer)


if __name__ == "__main__":
    register()
    bpy.ops.wm.mocap_udp_consumer('INVOKE_DEFAULT')
