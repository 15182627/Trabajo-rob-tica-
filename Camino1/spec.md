# spec.md — Captura de movimiento → Gemelo Digital en Blender → ROS 2 (Camino A, SDD)

| | |
|---|---|
| Versión | 1.1 (2026-11-23) — ver changelog al final |
| Equipo | _[Integrante A]_ · _[Integrante B]_ |
| Entregables que implementan esta especificación | `mocap_producer.py`, `blender_consumer_modal.py`, `ros2_joint_states_sample.json`, `robot_humanoide_mocap.blend` |
| Regla del proyecto | Este documento se escribe y se commitea **antes** del código. Si el código obliga a cambiar algo, se cambia primero aquí y se commitea el cambio (ver §12). |

## 0. Alcance

**Dentro:** una persona frente a una cámara web; 33 landmarks de MediaPipe Pose; rotaciones de torso, hombros, codos, caderas y rodillas; envío por UDP a localhost; recepción no bloqueante en Blender; serialización `sensor_msgs/msg/JointState`.
**Fuera (límites asumidos):** manos y dedos, pies, cabeza, traslación global del cuerpo (la raíz queda fija), más de una persona, torsión axial del brazo (ver D3), cinemática inversa con contacto con el suelo.
**Prohibido:** add-ons o plugins de retargeting (Rokoko, Auto-Rig Pro, etc.). Todo el retargeting es código propio.

## 1. Variables cinemáticas y unidades

| Magnitud | Símbolo | Unidad | Notas |
|---|---|---|---|
| Posición de landmark (world) | `P_i = (x, y, z)` | **metros** | Origen en el centro de las caderas (MediaPipe World Landmarks). |
| Coordenada normalizada | `(u, v)` | adimensional ∈ [0,1] | **No se usa para cinemática**; solo para dibujar el overlay (ver D1). |
| Ángulo articular | `θ` | **radianes** | `0` = extremidad estirada. |
| Cuaternión | `q = [w, x, y, z]` | adimensional, `‖q‖ = 1` | Orden **w primero**, igual que `mathutils.Quaternion`. |
| Tiempo | `t`, `Δt` | **milisegundos** en el paquete; segundos en el filtro | `timestamp_ms` = reloj de pared (epoch); `Δt` del filtro sale de un reloj monótono. |
| Velocidad articular | `ω` | rad/s | Diferencias finitas de las posiciones `JointState`. |
| Frecuencia de corte | `fc` | Hz | Filtro One Euro. |
| Visibilidad | `vis` | ∈ [0,1] | Confianza de MediaPipe por landmark. |

### Landmarks usados (índices MediaPipe Pose)

`0 NOSE` · `11 LEFT_SHOULDER` · `12 RIGHT_SHOULDER` · `13 LEFT_ELBOW` · `14 RIGHT_ELBOW` · `15 LEFT_WRIST` · `16 RIGHT_WRIST` · `23 LEFT_HIP` · `24 RIGHT_HIP` · `25 LEFT_KNEE` · `26 RIGHT_KNEE` · `27 LEFT_ANKLE` · `28 RIGHT_ANKLE`.
`LEFT/RIGHT` son izquierda/derecha **anatómicas de la persona** (la izquierda de la persona aparece a la derecha de la imagen sin espejo).

## 2. Sistemas de referencia

Tres marcos, todos **diestros** (det = +1). La persona mira hacia la cámara; el robot en Blender mira hacia −Y (vista frontal, numpad 1).

| Marco | +X | +Y | +Z | Origen |
|---|---|---|---|---|
| **M** MediaPipe (world) | derecha de la imagen (= izquierda de la persona) | **abajo** | hacia el **fondo** (se aleja de la cámara) | centro de caderas |
| **B** Blender | **izquierda de la persona** | **profundidad / atrás** del cuerpo (el frente del robot es −Y) | **arriba** | origen de escena |
| **R** ROS REP 103 | **adelante** | **izquierda** | **arriba** | `base_link` |

Matrices (vector columna, `p_B = M_MB · p_M`):

```
        [ 1  0  0 ]              [ 0  0 -1 ]              [ 0 -1  0 ]
M_MB =  [ 0  0  1 ]     M_MR =   [ 1  0  0 ]     M_BR =   [ 1  0  0 ]      M_MR = M_BR · M_MB
        [ 0 -1  0 ]              [ 0 -1  0 ]              [ 0  0  1 ]
```

Es decir `B = (x_M, z_M, −y_M)` y `R = (−z_M, x_M, −y_M)`. Las tres tienen determinante +1 (rotaciones propias: no espejan el cuerpo).
**Verificación empírica obligatoria (30 s, antes de cualquier demo):** MediaPipe documenta que en la coordenada normalizada `z` menor = más cerca de la cámara; la dirección de los ejes de los *world landmarks* no está definida en la documentación pública, así que se comprueba: estira tu mano izquierda hacia la cámara → debe salir `y_B < 0` y el robot debe extender el brazo hacia su frente (−Y). Si sale al revés, se invierte el signo de la fila 2 de `M_MB` (única línea que cambia, constante `M_TO_BLENDER` en el productor).

## 3. Arquitectura y flujo de datos

```
 Cámara ──► OpenCV ──► MediaPipe PoseLandmarker ──► world[33,3] (m, marco M) + vis[33]
                                                         │
                                                         ▼
 ┌───────────────────────── PROCESO PRODUCTOR (mocap_producer.py) ─────────────────────────┐
 │ 1 filtro One Euro por landmark (marco M)                                                │
 │ 2 conversión M → B                (opcional: rotación de calibración, tecla 'c')         │
 │ 3 marco del torso T, vectores v1, v2 por miembro, θ, ejes, cuaterniones                  │
 │ 4 manejo de oclusión (vis < VIS_MIN → mantener último valor)                             │
 │ 5 empaquetar JSON ──► sendto(127.0.0.1:PORT)      6 B→R ─► JointState (CSV/JSON/rclpy)   │
 └──────────────────────────────────────────────┬──────────────────────────────────────────┘
                                                │ UDP datagramas (sin conexión, sin reintentos)
                                                ▼
 ┌────────────────────── PROCESO CONSUMIDOR (blender_consumer_modal.py) ───────────────────┐
 │ Operator modal + event_timer_add(1/60 s). En cada TIMER:                                 │
 │   recvfrom() NO bloqueante → drena el buffer, se queda con el paquete más reciente        │
 │   valida → compone cuaterniones → solver de huesos → pose.bones[n].rotation_quaternion    │
 │   {'PASS_THROUGH'} para cualquier otro evento (la GUI nunca se congela)                   │
 └──────────────────────────────────────────────────────────────────────────────────────────┘
```

Los procesos solo comparten el contrato del §4. El productor no importa `bpy`; el consumidor no importa MediaPipe ni OpenCV.

**Por qué UDP y no TCP:** el dato es un *estado absoluto* a ~30 Hz; un paquete caducado no sirve. TCP retransmite y ordena, así que una pérdida bloquea los paquetes nuevos detrás de uno viejo (head-of-line blocking) y sube la latencia. UDP prioriza la latencia mínima y la pérdida se absorbe porque el siguiente paquete trae el estado completo.

## 4. Contrato de datos UDP

Un datagrama = un JSON UTF-8 (≈2 KB, muy por debajo del máximo de 65 507 bytes). Estructura **exacta** de la guía; las cuatro claves de primer nivel son fijas:

```json
{
  "timestamp_ms": 1718020945120,
  "frame_id": 482,
  "landmarks": {
    "11": {"name": "LEFT_SHOULDER", "x": 0.18123, "y": -0.42011, "z": -0.02344, "visibility": 0.98},
    "13": {"name": "LEFT_ELBOW",    "x": 0.20510, "y": -0.15033, "z": -0.05172, "visibility": 0.95}
  },
  "joint_rotations": {
    "torso_quaternion": [1.0, 0.0, 0.0, 0.0],
    "left_shoulder_quaternion": [0.7071, 0.0, 0.7071, 0.0],
    "left_elbow_quaternion": [0.9239, 0.3827, 0.0, 0.0],
    "left_elbow_angle_rad": 0.7854
  }
}
```

(El ejemplo muestra 2 de 13 landmarks y 4 de 13 rotaciones, por brevedad.)

| Campo | Tipo | Significado |
|---|---|---|
| `timestamp_ms` | int | epoch en ms al **enviar** (`time.time()`). El consumidor mide latencia = ahora − timestamp (mismo equipo). |
| `frame_id` | int | contador monótono por frame procesado; detecta pérdidas (huecos) y reordenamientos (ids ≤ último). |
| `landmarks[idx]` | obj | `idx` = índice MediaPipe como texto. `x,y,z` en **metros, marco M (world), ya filtrados** con One Euro. `visibility` ∈ [0,1]. **Difiere del ejemplo de la guía**, que muestra valores normalizados: aquí se envían world landmarks por la razón de D1 y se conservan las mismas claves. |
| `joint_rotations` | obj | rotaciones calculadas por el productor (§5), marco B, cuaterniones `[w,x,y,z]`. |

Claves de `joint_rotations` (todas obligatorias en cada paquete):

| Clave | Contenido |
|---|---|
| `torso_quaternion` | orientación completa del torso respecto al marco canónico B (izq = +X, atrás = +Y, arriba = +Z). |
| `{left,right}_shoulder_quaternion` | giro esférico del brazo **relativo al torso**: lleva `DOWN` a la dirección del brazo (en el marco del torso). |
| `{left,right}_elbow_quaternion` | giro de la bisagra del codo (eje `v1×v2`, ángulo `θ`) en el marco del torso. |
| `{left,right}_elbow_angle_rad` | `θ` del codo ∈ [0, π]. |
| `{left,right}_hip_quaternion` | análogo al hombro, para el muslo. |
| `{left,right}_knee_quaternion`, `{left,right}_knee_angle_rad` | análogo al codo, para la rodilla. |

`DOWN = (0, 0, −1)` en B: la dirección de un brazo o pierna colgando recto.

**Reglas de validación del consumidor:** JSON válido; las 4 claves de primer nivel existen; todo cuaternión tiene 4 floats finitos con `‖q‖ ∈ [0.99, 1.01]` (si no, se renormaliza; si es NaN se descarta el paquete); `frame_id` mayor que el último aceptado. Un paquete inválido se cuenta y se ignora.

## 5. Especificación matemática

### 5.1 Vectores de eslabón, ángulo y eje (brazo; la pierna es idéntica con cadera–rodilla–tobillo)

Sean `P_s`, `P_e`, `P_w` hombro, codo y muñeca **en el marco B** y filtrados:

```
v1 = P_e − P_s            v2 = P_w − P_e
cosθ = (v1 · v2) / (‖v1‖ ‖v2‖)            θ = arccos( clamp(cosθ, −1, +1) )
u = (v1 × v2) / ‖v1 × v2‖                 q = [ cos(θ/2),  u·sin(θ/2) ]
```

`q` es el giro más corto que lleva `v1/‖v1‖` sobre `v2/‖v2‖`. Casos degenerados: si `‖v1×v2‖ < 1e-6` y `θ ≈ 0` (brazo recto) → `q = [1,0,0,0]`; si `θ ≈ π` (antebrazo doblado sobre el brazo) → `u` = cualquier vector unitario perpendicular a `v1`.

### 5.2 Marco del torso `T`

```
z_T = normalize( mid(P_11,P_12) − mid(P_23,P_24) )                       # arriba del tronco
a   = (P_11 − P_12) + (P_23 − P_24)                                      # hacia la izquierda
x_T = normalize( a − (a·z_T) z_T )                                       # Gram–Schmidt
y_T = z_T × x_T
T = [x_T y_T z_T]  (columnas)      q_torso = quat(T)
```

En la postura canónica `T = I`. Los vectores de los miembros se expresan en el torso: `d_T = Tᵀ · d_B`.

### 5.3 Hombro/cadera (articulación esférica) y cadena cinemática

```
d1_T = Tᵀ · v1/‖v1‖              q_shoulder = swing(DOWN, d1_T)
swing(a,b): eje = a×b/‖a×b‖, ángulo = arccos(a·b)       (a·b ≈ −1 → eje = cualquier ⟂ a)
```

Composición (se aplica de derecha a izquierda):

```
dirección mundial del brazo     = q_torso ⊗ q_shoulder                ▷ DOWN
dirección mundial del antebrazo = q_torso ⊗ q_elbow ⊗ q_shoulder      ▷ DOWN
```

Comprobación: `q_elbow ▷ d1_T = d2_T` (el giro del codo lleva el brazo sobre el antebrazo), luego `q_torso ▷ d2_T = d2_B`. El consumidor **solo** usa `joint_rotations`; `landmarks` sirve para telemetría, overlay y auditoría.

### 5.4 Por qué cuaterniones (Gimbal Lock)

Con ángulos de Euler `R = R_z(γ) R_y(β) R_x(α)`, cuando `β = ±90°` los ejes de `α` y `γ` quedan alineados: dos grados de libertad colapsan en uno (solo importa `α ± γ`) y la parametrización pierde un grado de libertad; el Jacobiano se vuelve singular. Un hombro levantado a 90° (en la convención de Euler adecuada) lo dispara. Un cuaternión unitario `q ∈ S³` parametriza `SO(3)` sin esa singularidad, compone por multiplicación (sin trigonometría), y se interpola con SLERP a velocidad angular constante. El único precio es la doble cobertura (`q` y `−q` son la misma rotación), que se maneja manteniendo continuidad de signo.
La descomposición en `pitch/roll` del §8 **sí** es un ángulo de Euler y tiene su singularidad (documentada ahí): se usa solo para ROS 2, porque `JointState` representa articulaciones de 1 grado de libertad. La animación en Blender nunca pasa por Euler.

### 5.5 Filtro One Euro (Casiez, Roussel, Vogel 2012)

Se aplica a **cada coordenada de cada landmark** en el marco M, antes de cualquier cálculo geométrico:

```
Δt  = t_k − t_{k−1}
α(fc) = 1 / (1 + τ/Δt),    τ = 1/(2π·fc)
dx̂_k = LP( (x_k − x̂_{k−1}) / Δt ; α(d_cutoff) )        # velocidad suavizada
fc_k = fc_min + β · |dx̂_k|                                # cutoff adaptativo
x̂_k  = LP( x_k ; α(fc_k) )
```

| Parámetro | Valor inicial | Efecto |
|---|---|---|
| `fc_min` | 1.0 Hz | ↓ = menos temblor en reposo, más retardo en reposo. |
| `beta` | 8.0 Hz/(m/s) | ↑ = menos retardo en movimiento rápido, más ruido al moverse. (En metros las velocidades son ~1 m/s, por eso `beta` es mucho mayor que los 0.007 típicos en píxeles.) |
| `d_cutoff` | 1.0 Hz | suavizado de la estimación de velocidad. |

Sintonía: (1) `beta = 0`, sube/baja `fc_min` hasta que el reposo no tiemble; (2) sube `beta` hasta que un movimiento rápido no se retrase.

Medición (simulación, σ = 4 mm, 30 fps, `fc_min = 1`; reposo = reducción del RMS de ruido, rápido = error RMS en un barrido de 1.5 Hz y ±0.2 m, media de 5 semillas):

| `beta` | reposo | rápido |
|---|---|---|
| 0 (pasa-bajos fijo) | −70 % | ≈ 110 mm (retardo ≈ 3 cuadros) |
| 8 (valor inicial) | −64 % | 31 mm |
| 15 | −60 % | 21 mm |
| 20 | −58 % | 18 mm |

Subir `beta` cambia un poco de ruido en reposo por mucho menos retardo en movimiento: ese es el compromiso del filtro.

## 6. Retargeting en el consumidor (solver de huesos)

Entradas por hueso en `BONE_MAP` (nombre del hueso **de tu armature** → `{"mode", "chain"}`): `chain` es la lista de claves de `joint_rotations` a componer de izquierda a derecha, `q_world = q₁ ⊗ q₂ ⊗ …`, y `mode` es:

- **`full`** (torso): el hueso adopta la orientación completa `q_world`.
- **`aim`** (extremidades): el hueso apunta con su eje Y hacia `d = q_world ▷ DOWN`.

**Álgebra** (todo en el espacio de la armature; `R_rest(b) = bone.matrix_local`, `y_rest(b) = R_rest(b)·ŷ`). Para un hueso `b` con padre `p`, la matemática de pose de Blender es `R_pose(b) = R_pose(p)·R_rest(p)⁻¹·R_rest(b)·basis(b)`. Definiendo el *delta* `D(b) = R_pose(b)·R_rest(b)⁻¹`:

```
aim :  S = shortest_arc( y_rest(b),  D(p)⁻¹ · d )        # giro puro del hueso respecto a la pose YA aplicada del padre
full:  S = D(p)⁻¹ · q_world
       basis(b) = R_rest(b)⁻¹ · S · R_rest(b)   →  pose.bones[b].rotation_quaternion
       D(b) = D(p) · S                                    # se propaga a los hijos
```

Los padres se resuelven antes que los hijos; los huesos del camino que no están en `BONE_MAP` conservan su `basis` actual. El objetivo es una dirección **absoluta**, por lo que el solver no depende de si el reposo es pose T o A ni del `roll` de cada hueso (verificado en T8).

**Por qué relativo al padre (cambio v1.1).** Resolver cada hueso por separado como "giro mínimo absoluto desde su reposo" da la dirección correcta, pero la rotación *relativa* antebrazo/brazo acumula una torsión espuria alrededor del hueso (en el ejemplo de T8f, brazo a +X y antebrazo a −Y: **90°** de torsión en el codo), que se vería como un codo retorcido. Con `S = shortest_arc(y_rest, D(p)⁻¹·d)` el eje de giro es siempre ⟂ al hueso: el codo/rodilla es una bisagra pura (T8e: torsión < 0.05°).

**Ajuste rápido de signos:** `AXIS_SIGN = {"ForeArm.L": (-1, 1, 1)}` multiplica las componentes (x, y, z) del cuaternión local resultante: invierte el giro alrededor de ese eje local. Normalmente **no** hace falta (el `roll` ya está compensado); existe para corregir un rig con ejes atípicos.

Si `armature.matrix_world` tiene rotación, el solver pasa los objetivos del marco B (mundo) al espacio de la armature con `q_world⁻¹` (T8c).

## 7. Tolerancia a fallos

| Falla | Comportamiento especificado |
|---|---|
| **Pérdida de paquetes UDP** (hasta N seguidos) | Cada paquete es un estado absoluto, no un delta ⇒ no se acumula error. El Armature **mantiene la última pose**; con el siguiente paquete válido se alcanza el objetivo con SLERP (`SLERP_ALPHA`) en vez de un salto. Las pérdidas se cuentan con los huecos de `frame_id` y se muestran en la barra de estado. A 30 FPS, 5 paquetes = ~167 ms de congelamiento. |
| **Silencio prolongado** (> `STALE_TIMEOUT_S` = 0.5 s) | Se muestra "SIN SEÑAL" en la barra de estado; la pose se mantiene (`ON_SIGNAL_LOSS = "hold"`) o regresa suavemente al reposo (`"rest"`). |
| **Reordenamiento / duplicados** | Se descartan los paquetes con `frame_id ≤` último aceptado. |
| **Paquete corrupto** (JSON roto, NaN, `‖q‖` fuera de rango) | Se ignora y se cuenta; nunca excepciona dentro del modal (`try/except`). |
| **Oclusión de una extremidad** (`min(vis) < VIS_MIN = 0.5` en sus 3 landmarks) | El productor **no actualiza** esa extremidad: repite su último valor válido. Tras `OCCLUSION_RELEASE_MS = 1500` la va llevando al reposo con constante de tiempo 0.4 s. |
| **Torso no visible** | Se mantiene el último `torso_quaternion`; las extremidades se siguen calculando en ese marco. |
| **No se detecta persona** | No se envía paquete (el consumidor aplica "silencio prolongado"). |
| **Puerto ocupado / instancia previa de este script** | Al arrancar, el consumidor cierra el socket de una instancia previa (guardada en `bpy.app.driver_namespace`) y esta se cancela sola en su siguiente tick (contador de generación). Si otro programa ocupa el puerto, informa con `self.report` y no arranca. |
| **Hueso de `BONE_MAP` inexistente** | No arranca; el error lista los nombres reales de la armature. |

## 8. Serialización ROS 2 (`sensor_msgs/msg/JointState`)

Mensaje generado por el productor con el marco **R** (REP 103) y escrito en `ros2_joint_states_sample.json`; con `--ros2` y `rclpy` instalado se publica además en `/joint_states`.

| Campo | Valor |
|---|---|
| `header.stamp` | `sec = ms // 1000`, `nanosec = (ms % 1000)·10⁶`; `frame_id = "base_link"` |
| `name` | `left_shoulder_pitch, left_shoulder_roll, left_elbow_flex, right_shoulder_pitch, right_shoulder_roll, right_elbow_flex, left_hip_pitch, left_hip_roll, left_knee_flex, right_hip_pitch, right_hip_roll, right_knee_flex` |
| `position` | rad, recortados a los límites de la tabla |
| `velocity` | rad/s por diferencias finitas (0 en la primera muestra) |
| `effort` | `[]` (no se estima par; el mensaje permite campos vacíos) |

Ángulos (dirección del miembro `d_T` en el torso, pasada a R con `M_BR`: `d_R = (fwd, left, up)`):

```
pitch = asin( clamp(d_R.fwd) )                              # + = el miembro sube hacia adelante
roll  = atan2( s·d_R.left, −d_R.up ),  s = +1 (izq), −1 (der)   # + = abducción (se aleja del cuerpo)
flex  = θ  (codo / rodilla)
```

Reconstrucción: `d_R = (sin p, s·cos p·sin r, −cos p·cos r)`. **Singularidad:** cuando `|pitch| → 90°` (miembro apuntando exactamente al frente o atrás) `cos p → 0` y `roll` queda indefinido; se fija `roll = 0`. Es el mismo fenómeno de Gimbal Lock del §5.4 y es la razón por la que Blender recibe cuaterniones y no estos ángulos.

Límites de ejemplo (**reemplazar por los del URDF real**): `shoulder_pitch` [−π/2, π/2]; `shoulder_roll` [−0.35, π]; `elbow_flex` [0, 2.62]; `hip_pitch` [−0.52, 2.09]; `hip_roll` [−0.35, 0.87]; `knee_flex` [0, 2.44].

## 9. Concurrencia en Blender

- `bpy.types.Operator` con `modal()`; `context.window_manager.event_timer_add(1/60, window=context.window)`.
- `sock.setblocking(False)`: `recvfrom` lanza `BlockingIOError` al instante si no hay datos, en lugar de esperar.
- Prohibido `while True` bloqueante. El drenado del buffer es un `for` acotado a `MAX_DRAIN` datagramas por tick.
- Retornos: evento `TIMER` → se procesa y `{'RUNNING_MODAL'}`; `ESC`/clic derecho → `cancel()` y `{'CANCELLED'}`; cualquier otro evento → `{'PASS_THROUGH'}` para no robar la navegación del viewport.
- `cancel()` siempre quita el timer (`event_timer_remove`) y cierra el socket.

## 10. Criterios de aceptación y pruebas

| ID | Criterio | Cómo se verifica |
|---|---|---|
| T1 | Las matrices `M_MB`, `M_MR`, `M_BR` son rotaciones propias y `M_MR = M_BR·M_MB`. | `test_pipeline.py` |
| T2 | `swing(a,b) ▷ a = b` para direcciones aleatorias, incluido `b = −a`. | `test_pipeline.py` |
| T3 | Cadena: `q_T ⊗ q_elbow ⊗ q_shoulder ▷ DOWN` = dirección del antebrazo. | `test_pipeline.py` |
| T4 | One Euro (ruido gaussiano σ = 4 mm, 30 fps, `fc_min=1`, `beta=8`): reduce ≥ 55 % el RMS del ruido en reposo, y en un barrido rápido (1.5 Hz, ±0.2 m) su error es ≤ 1/2 del de un pasa-bajos fijo con el mismo `fc_min`. Medido: −64 % en reposo; error 31 mm vs 110 mm. | `test_pipeline.py` |
| T5 | Oclusión: con `vis < 0.5` la salida de esa extremidad no cambia. | `test_pipeline.py` |
| T6 | `JointState`: `len(name) == len(position) == len(velocity)`, posiciones dentro de límites, reconstrucción de la dirección a partir de (pitch, roll). | `test_pipeline.py` |
| T7 | El paquete UDP real contiene exactamente las claves del §4 y viaja por loopback. | `test_pipeline.py` |
| T8 | Solver: tras aplicar el pose, la dirección mundial de **cada** hueso (medida con `pose_bone.matrix` de Blender, no con cinemática propia) coincide con la objetivo (error < 0.1°) en armature con pose A + roll arbitrario, pose T sin roll, y armature rotada en la escena; el hueso `Torso` adopta `q_torso`. | `test_blender_solver.py` (bpy real) |
| T8e/f | La rotación relativa hijo/padre no tiene torsión (< 0.05°); y se documenta que con objetivos absolutos independientes sí aparecería (90° en el ejemplo). | `test_blender_solver.py` |
| T8g | `AXIS_SIGN` produce un cuaternión unitario con la componente x invertida. | `test_blender_solver.py` |
| T9 | Prueba en vivo: latencia (`ahora − timestamp_ms`) < 100 ms; la GUI de Blender sigue respondiendo (se puede orbitar el viewport mientras corre). | demo + barra de estado (**manual**: el modal necesita ventana) |
| T10 | Prueba de signos con la mano hacia la cámara (§2). | demo (**manual**) |
| T11 | Receptor: sondeo con socket vacío no bloquea (1000 sondeos < 0.5 s, `getblocking() == False`); 5 paquetes perdidos seguidos ⇒ `lost == 5` y sin cambio de objetivo; el drenado conserva solo el más reciente y rechaza JSON roto, cuaternión nulo y `frame_id` repetido; latencia medida. | `test_blender_solver.py` |
| T12 | Extremo a extremo: `mocap_producer.py --synthetic` (proceso aparte) → UDP → `UdpReceiver` + `_tick()` del Operator → huesos: 0 pérdidas, latencia < 100 ms, ningún tick > 50 ms, "SIN SEÑAL" al terminar el productor, error de dirección < 0.5°. | `test_blender_solver.py` |

**Limitación declarada de las pruebas:** el ciclo `modal()` con eventos reales de ventana (TIMER, ESC, PASS_THROUGH) y la detección de una persona real por MediaPipe no se pueden ejecutar sin interfaz/cámara; se verifican en la demo (T9, T10).

## 11. Decisiones de diseño (para la defensa oral)

- **D1 — World landmarks, no normalizados.** Los normalizados `(u,v)` están escalados por el tamaño de la imagen y su `z` es relativo: si te acercas a la cámara, los eslabones "crecen" y los ángulos y longitudes cambian sin que te muevas. Los world están en metros reales con origen en las caderas: las longitudes de hueso son (casi) constantes e invariantes a la distancia.
- **D2 — Objetivos absolutos en el consumidor** (§6): inmune a T-pose vs A-pose y al `roll` de los huesos del robot.
- **D3 — Hombro "swing-only".** Con solo hombro-codo-muñeca no se observa la torsión axial del brazo recto; se asume la mínima respecto al reposo. Limitación conocida; se puede ampliar usando el plano del codo (`v1×v2`) cuando `θ > 20°`.
- **D4 — Filtro sobre coordenadas** (no sobre ángulos): un único filtro por landmark propaga suavidad a todos los ángulos derivados y evita filtrar cuaterniones (que exigiría renormalizar).
- **D5 — Estado absoluto por paquete** (no deltas): hace que UDP sin reintentos sea seguro.
- **D6 — API de MediaPipe.** Se usa `PoseLandmarker` (Tasks API, requiere el archivo `pose_landmarker_*.task`). La API antigua `mp.solutions.pose` ya no existe en versiones recientes de `mediapipe`; el productor la usa solo como respaldo si está instalada.

## 12. Plan de trabajo y control de versiones

Los commits deben reflejar el trabajo real de cada integrante, hecho desde su propio equipo y cuenta. Propuesta de hitos (un commit por hito terminado, no por hora):

| # | Hito | Autor sugerido |
|---|---|---|
| 1 | `docs: spec.md v1.0` (este documento) | A + B (revisión conjunta) |
| 2 | `feat(producer): filtro One Euro + transformaciones M→B→R + tests T1,T2,T4` | A |
| 3 | `feat(producer): cuaterniones, marco del torso, oclusión + JSON UDP + tests T3,T5,T7` | A |
| 4 | `feat(consumer): operator modal no bloqueante + BONE_MAP + solver` | B |
| 5 | `feat(ros2): JointState + ros2_joint_states_sample.json + test T6` | B |
| 6 | `docs: video demo, defensa y spec v1.1 (cambios descubiertos al integrar)` | A + B |

Cualquier cambio de contrato descubierto durante la implementación se edita primero en este archivo y se commitea con el mensaje `spec: <qué cambió y por qué>`.

## Changelog

- **v1.1 (2026-11-23)** — *spec: solver jerárquico.* Al implementar el consumidor se descubrió que resolver cada hueso con un giro mínimo **absoluto** introduce torsión espuria entre brazo y antebrazo. §6 pasa a resolver `aim` relativo a la pose del padre; se añaden `AXIS_SIGN`, T8e–T8g, T11 y T12, y se precisa el manejo de instancias previas y huesos inexistentes (§7).
- **v1.0 (2026-11-22)** — especificación inicial.
