# Gemelo digital humanoide: captura de movimiento → Blender → ROS 2

**Camino A · Ingeniería pura + Spec-Driven Development** · Escuela Militar de Ingeniería (EMI) · Robótica

Integrantes: **[Integrante A]** · **[Integrante B]** — Materia: [completar] — Docente: [completar] — Fecha: [completar]

Una cámara web captura a una persona; el sistema estima 33 landmarks 3D (MediaPipe Pose), los filtra (One Euro), calcula ángulos y cuaterniones y los envía por UDP a Blender, donde un Operator modal mueve la armature de nuestro robot humanoide **sin congelar la interfaz**. También serializa la pose como `sensor_msgs/msg/JointState` para ROS 2. **No se usó ningún add-on de retargeting**: toda la cinemática es código propio, guiada por `spec.md`.

```
Cámara → OpenCV → MediaPipe PoseLandmarker → One Euro → marcos M→B→R → cuaterniones
                                                              │ UDP 127.0.0.1:5005 (JSON, sin reintentos)
                                                              ▼
              Blender: Operator modal + socket no bloqueante → solver de huesos → pose.bones[n].rotation_quaternion
                        └─ en paralelo: JointState (radianes, REP 103) → teleop_joint_state_payload.json
```

## Contenido del repositorio

| Archivo | Qué es |
|---|---|
| `avatar_humanoide.blend` | Robot humanoide: malla volumétrica, rostro basado en la foto personal y Armature con pesos |
| `foto_personal_referencia.png` | Fotografía de cuerpo entero (frente y perfil) usada como referencia |
| `spec.md` | Especificación formal (v1.1): contrato JSON, matemática, ejes, arquitectura, tolerancia a fallos |
| `prompt_history_ai.md` | Bitácora de uso de IA (rol de Ingeniero de Contexto) |
| `mocap_producer.py` | Productor: OpenCV + MediaPipe + One Euro + UDP JSON + JointState |
| `blender_consumer_modal.py` | Consumidor para Blender: Operator modal no bloqueante + solver de huesos |
| `teleop_joint_state_payload.json` | Muestra del payload `JointState` (radianes, nombres tipo URDF) |
| `test_pipeline.py`, `test_blender_solver.py` | Pruebas automáticas |
| `blender_model_audit.py` | Auditor del modelo (armature, pesos, escala, identidad); no modifica la escena |
| `pose_landmark_full.task` | Modelo de MediaPipe (ver «Modelo de MediaPipe») |
| `presentacion_defensa.pdf` / `.pptx` | Diapositivas de la defensa (7 minutos) |
| `video_demostrativo_mocap.mp4` | Video de 1 a 2 minutos |
| `requirements.txt`, `requirements-dev.txt` | Dependencias de ejecución / de pruebas |

## Requisitos

- Python 3.10 o superior (el del sistema, para el productor).
- Cámara web.
- Blender 5.2 LTS (la versión con la que se desarrolló). El consumidor solo usa `bpy` y `mathutils`, que ya vienen con Blender.

## Instalación

```bash
python -m venv .venv
# Windows:        .venv\Scripts\activate
# Linux / macOS:  source .venv/bin/activate
pip install -r requirements.txt
```

### Modelo de MediaPipe

Las versiones recientes de `mediapipe` ya no incluyen la API antigua `mp.solutions`: el productor usa `PoseLandmarker` (Tasks API), que necesita un archivo `.task`.

- Si el archivo está en la carpeta del script con el nombre `pose_landmarker_full.task`, se usa tal cual; si no existe, el productor lo **descarga** la primera vez (requiere internet).
- Este repositorio incluye el modelo como `pose_landmark_full.task` (sin la «er»): úsalo con `--model`:

```bash
python mocap_producer.py --model pose_landmark_full.task
```

## Ejecución

**1. Blender (consumidor).**
1. Abre `avatar_humanoide.blend`.
2. Workspace **Scripting** → Text Editor → **Open** → `blender_consumer_modal.py`.
3. Revisa `BONE_MAP` (sección 1 del script): los nombres deben ser los de los huesos de la armature. Si no coinciden, el script no arranca y **te imprime los nombres reales**.
4. **Alt+P**. La barra de estado muestra `Mocap UDP :5005 | lat … ms | recibidos … | perdidos …`.
5. **ESC** (o clic derecho) detiene el consumidor y deja los huesos en reposo.

**2. Terminal (productor).**

```bash
python mocap_producer.py --model pose_landmark_full.task
```

Teclas en la ventana: `q` / `ESC` salir · `c` calibrar (de pie, de frente, quieto) · `m` espejo de la vista previa.

| Opción | Efecto |
|---|---|
| `--synthetic` | Esqueleto animado **sin cámara** (para probar Blender) |
| `--video archivo.mp4` | Usa un video en lugar de la cámara |
| `--port 5005` / `--host 127.0.0.1` | Destino UDP (debe coincidir con `UDP_PORT` en el consumidor) |
| `--fc-min 1.0 --beta 8.0 --d-cutoff 1.0` | Parámetros del filtro One Euro |
| `--debug-axes` | Imprime la muñeca respecto al hombro en el marco de Blender para validar signos |
| `--sample-frame 60 --sample-out teleop_joint_state_payload.json` | Frame en que se escribe la muestra de `JointState` y su nombre de archivo |
| `--no-preview` | Sin ventana de vista previa |
| `--ros2` | Publica además en `/joint_states` si `rclpy` está instalado (opcional) |

### Verificación de signos (30 s, antes de cada demo)

Con `--debug-axes`, estira la mano izquierda hacia la cámara: debe salir `y < 0` y el robot debe extender el brazo hacia su frente. Si sale al revés, se invierte el signo de la **fila 2** de `M_TO_BLENDER` en el productor (`[0.0, 0.0, 1.0]` → `[0.0, 0.0, -1.0]`; única línea que cambia; ver `spec.md` §2).

## Pruebas

```bash
python test_pipeline.py            # productor: matemática, filtro, oclusión, JointState, contrato UDP (sin cámara ni Blender)
pip install -r requirements-dev.txt
python test_blender_solver.py      # solver contra la matemática de pose de Blender (bpy real), receptor UDP y prueba de extremo a extremo
```

Qué verifica cada prueba (T1–T12): `spec.md` §10. Lo que no se puede automatizar (el ciclo `modal()` con eventos reales de ventana y la detección de una persona real) se verifica en la demo.

## Contrato de datos UDP (resumen)

Un datagrama = un JSON UTF-8 de unos 2 KB. Cuatro claves de primer nivel fijas:

```json
{
  "timestamp_ms": 1718020945120,
  "frame_id": 482,
  "landmarks": {"11": {"name": "LEFT_SHOULDER", "x": 0.18, "y": -0.42, "z": -0.02, "visibility": 0.98}},
  "joint_rotations": {"left_elbow_angle_rad": 1.42, "left_shoulder_quaternion": [0.7071, 0.0, 0.7071, 0.0]}
}
```

`landmarks` van en **metros** (World Landmarks, marco MediaPipe) y `joint_rotations` en cuaterniones `[w, x, y, z]` (marco Blender). Esquema completo, tipos y reglas de validación: `spec.md` §4.

## Salida ROS 2

`teleop_joint_state_payload.json` contiene un mensaje `sensor_msgs/msg/JointState`: 12 articulaciones (`left_shoulder_pitch`, `left_shoulder_roll`, `left_elbow_flex`, …), `position` en radianes, `velocity` en rad/s y `effort` vacío, en el marco REP 103 (+X adelante, +Y izquierda, +Z arriba). Los límites articulares del código son **de ejemplo**: se reemplazan por los del URDF real (`JOINT_LIMITS` en `mocap_producer.py`).

## Solución de problemas

| Síntoma | Causa y arreglo |
|---|---|
| Blender: «Huesos de BONE_MAP que no existen» | Edita `BONE_MAP` con los nombres que el mensaje lista |
| Blender no recibe nada | Puerto distinto en productor y consumidor, o el cortafuegos de Windows bloqueando Python/Blender |
| Los brazos se mueven al revés (adelante/atrás) | Verificación de signos (arriba) |
| Un hueso se dobla hacia el lado contrario | `AXIS_SIGN` en el consumidor, p. ej. `{"ForeArm.L": (-1, 1, 1)}` |
| `No pude descargar el modelo` | Pasa `--model pose_landmark_full.task` |
| «Address already in use» al repetir Alt+P | Presiona ESC en Blender antes de volver a ejecutar |
| Movimiento con temblor o con retardo | Ajusta `--fc-min` (temblor en reposo) y `--beta` (retardo al moverse) |

## Metodología y control de versiones

**Spec-Driven Development:** `spec.md` se escribió y se versionó antes del código; todo cambio de contrato se editó primero ahí (v1.0 → v1.1: solver jerárquico, ver changelog). El historial real:

```bash
git log --oneline --format="%h %an %s"
```

> [Pegar aquí la salida real de `git log`; la autoría debe reflejar lo que hizo cada integrante.]

## Uso de inteligencia artificial

La IA se usó exclusivamente como **Ingeniero de Contexto**: se diseñó primero la especificación y se restringió al asistente (sin add-ons, sin `while True` bloqueante, ejes y unidades definidos). Registro en `prompt_history_ai.md`.

## Limitaciones conocidas

Sin manos ni dedos, sin cabeza ni pies, sin traslación global (la raíz queda fija), una sola persona, y sin torsión axial del brazo (no es observable con hombro–codo–muñeca). Los World Landmarks no son metros medidos por un sensor: la red los infiere con proporciones corporales promedio.

## Créditos

MediaPipe Pose (Google, Apache 2.0) · Filtro One Euro: Casiez, Roussel y Vogel, *CHI 2012* · Blender (GPL).
