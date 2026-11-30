# prompt_history_ai.md — Bitácora de uso de IA (rol de Ingeniero de Contexto)

| | |
|---|---|
| Proyecto | Captura de movimiento → Gemelo digital en Blender → ROS 2 (Camino A, Spec-Driven Development) |
| Asistente | Claude (Anthropic) |
| Rol del estudiante | **Ingeniero de Contexto**: define requisitos, restricciones y criterios de aceptación; la IA propone, el estudiante decide, verifica y entiende |
| Equipo | [Integrante A] · [Integrante B] |

> **Cómo leer este archivo.** Las secciones 1 y 4 son el texto **literal** de los prompts del estudiante. La sección 2 extrae de ese texto las restricciones impuestas a la IA. La sección 3 lista hallazgos y correcciones ocurridos durante el desarrollo, cada uno con la prueba que lo respalda. La sección 5 es **para completar por el equipo** con sus correcciones propias.
> **Adjuntar también el historial completo exportado de la conversación** (exportar el chat desde la plataforma) como `anexo_conversacion_completa.pdf` o `.md`: la rúbrica pide el registro exportado, y este archivo es su índice comentado, no su sustituto.

---

## 1. Prompt de contexto inicial (2026-11-23) — texto literal del estudiante

Adjuntos: rúbrica de evaluación (PDF), guía de laboratorio (PDF) y captura del modelo 3D en Blender.

```text
Actúa como un Ingeniero de Robótica, Visión por Computadora y Desarrollo en Blender/ROS 2. Ayúdame bajo el rol de Ingeniero de Contexto (Spec-Driven Development) a implementar, documentar y preparar la defensa oral del **Camino A (Ingeniería Pura + SDD)** de mi práctica de laboratorio.

### ARCHIVOS QUE TE ADJUNTO
1. La rúbrica de evaluación (`rubrica-evaluacion-mocap-retargeting.pdf`).
2. La guía de laboratorio (`5 practica-captura-movimiento-retargeting-ros2.pdf`) y material de apoyo técnico.
3. Una imagen de mi modelo 3D humanoide robótico actual en Blender.

### REQUISITOS Y RESTRICCIONES ESTRICTAS DEL CAMINO A
- **Prohibición absoluta:** No usar add-ons ni plugins comerciales que automaticen el retargeting. Todo el flujo debe ser código propio.
- **Estándar del Humanoide 3D (Criterio 1):** Malla volumétrica completa (cero stick figures), `Armature` limpia con `Weight Painting` funcional sin piezas flotantes/desarticuladas al mover huesos, y revisar cómo cumplir o defender el requisito de rostro/identidad del gemelo digital a partir de mi modelo robótico actual.
- **Protocolo Antifraude y Autoría (Criterio 2):**
  - Redactar un documento formal `spec.md` ANTES del código (variables cinemáticas, unidades en metros/radianes/ms, diagrama de flujo Productor-Consumidor, contrato JSON, tolerancia a pérdida de paquetes UDP y oclusiones).
  - Plan de 4 a 6 commits progresivos en Git para un equipo de 2 integrantes.
  - Preparación para el **Live Code Mutation Test** (60 segundos en vivo para explicar y modificar el código: invertir un eje de rotación, ajustar `fc_min` o `beta` del filtro One Euro, o agregar un campo al JSON).
- **Arquitectura Técnica Obligatoria:**
  1. **Productor (`mocap_producer.py`):** OpenCV + MediaPipe Pose (33 landmarks, diferenciando coordenadas normalizadas [0, 1] vs. *World Landmarks* en metros reales) + **Filtro One Euro** (`fc_min`, `beta`) + envío UDP hacia `127.0.0.1` (puerto configurable, ej. `5005`) con el esquema JSON exacto de la guía (`timestamp_ms`, `frame_id`, `landmarks`, `joint_rotations`).
  2. **Matemática 3D y Ejes:** Vectores de eslabones ($v_1 = P_{codo} - P_{hombro}$, $v_2 = P_{muñeca} - P_{codo}$), producto punto para ángulo $\theta$, producto cruz para eje de rotación, **cuaterniones** (justificando por qué evitan el *Gimbal Lock* frente a ángulos de Euler) y conversión explícita de sistemas de coordenadas: MediaPipe (+Y abajo, Z profundidad) $\rightarrow$ Blender (+Z arriba, Y profundidad) $\rightarrow$ ROS REP 103 (+X adelante, +Y izquierda, +Z arriba).
  3. **Consumidor (`blender_consumer_modal.py`):** Un `bpy.types.Operator` modal no bloqueante usando `event_timer_add`, `sock.setblocking(False)` y retornos `{'PASS_THROUGH'}` / `{'RUNNING_MODAL'}` (prohibido usar bucles `while True` que congelen la GUI), actualizando `pose.bones[nombre].rotation_quaternion`.
  4. **Preparación ROS 2:** Serialización compatible con `sensor_msgs/msg/JointState` (`name`, `position` en radianes, `velocity`, `effort`) y generación de `ros2_joint_states_sample.json`.

### ENTREGABLES QUE NECESITO QUE GENERES EN ORDEN
1. **Revisión de mi modelo Blender:** Qué verificar en la malla, emparentado, huesos y rostro/textura para sacar nota máxima en el Criterio 1.
2. **Archivo `spec.md` completo:** Listo para guardar en el repositorio.
3. **Código modular de `mocap_producer.py`:** Con Filtro One Euro implementado desde cero, cálculo vectorial/cuaterniones, envío UDP JSON y exportación de muestra ROS 2 (`ros2_joint_states_sample.json`).
4. **Código modular de `blender_consumer_modal.py`:** Modal Operator no bloqueante listo para correr en Blender (`Alt+P`), con un diccionario de mapeo de huesos fácil de editar.
5. **Guía de defensa oral y mutaciones en vivo (Camino A):** Respuestas técnicas directas a las preguntas de la rúbrica (landmarks normalizados vs. world, *Gimbal Lock*, UDP vs. TCP, pérdida de 5 paquetes UDP, línea exacta no bloqueante, parámetros del filtro One Euro) + 3 ejemplos de mutación en 60 segundos.

Si necesitas los nombres exactos de los huesos de mi `Armature` en Blender para mapearlos en el código, pídemelos al inicio o usa nombres estándar (`UpperArm.L`, `ForeArm.L`, etc.) claramente aislados en un diccionario de configuración.
```

## 2. Restricciones que el estudiante impuso a la IA (extraídas del prompt)

| Restricción impuesta | Dónde quedó aplicada |
|---|---|
| Prohibido add-ons de retargeting; todo código propio | Solver propio en `blender_consumer_modal.py` (`BoneSolver`); `spec.md` §0 y §6 |
| `spec.md` **antes** del código, con unidades, diagrama, contrato JSON y tolerancia a fallos | `spec.md` §1, §3, §4, §7; v1.0 versionada antes de los scripts |
| Prohibido `while True` que congele la GUI; `event_timer_add` + `setblocking(False)` + `PASS_THROUGH`/`RUNNING_MODAL` | `UdpReceiver` (`setblocking(False)`, drenado con `for … in range(MAX_DRAIN)`), `MOCAP_OT_udp_consumer.modal()`; `spec.md` §9; prueba T11 |
| Filtro One Euro **desde cero** con `fc_min` y `beta` | `OneEuroFilter` en `mocap_producer.py` (sin librerías de filtrado); prueba T4 |
| Distinguir landmarks normalizados vs. World Landmarks | World para la cinemática; normalizados solo para el overlay; `spec.md` D1 |
| Esquema JSON exacto de la guía | Cuatro claves fijas; prueba T7 |
| Cuaterniones y justificación del Gimbal Lock; conversión de ejes M → B → R | `spec.md` §2, §5; pruebas T1–T3 |
| Mapeo de huesos fácil de editar, con nombres estándar aislados | `BONE_MAP` y `AXIS_SIGN` (sección 1 del consumidor) |
| Plan de 4 a 6 commits y preparación del Live Code Mutation Test | `02_guia_defensa_oral.md` §2 y §5 (3 mutaciones, probadas sobre copias) |

## 3. Hallazgos y correcciones durante el desarrollo (cada uno con su verificación)

1. **La API de MediaPipe cambió.** Al probar con `mediapipe 0.10.32`, `mp.solutions` ya no existe. Se pasó a `PoseLandmarker` (Tasks API, archivo `.task`) y se dejó la API antigua solo como respaldo. Registrado como decisión D6 en `spec.md`.
2. **El solver de huesos acumulaba torsión.** La primera formulación resolvía cada hueso con un giro mínimo absoluto desde su reposo; la dirección salía bien, pero la rotación relativa antebrazo/brazo tenía torsión espuria (**90°** en el caso `test_T8f`). Se cambió a resolver cada hueso **relativo a la pose de su padre** y se documentó **primero en `spec.md`** (v1.1, changelog). Verificado: torsión < 0.05° (`test_T8e`), y dirección con error < 0.1° contra la matemática de pose del propio Blender en pose A con *roll* arbitrario, pose T y armature girada (`test_T8`, `T8b`, `T8c`).
3. **Dos fallos en las propias pruebas, corregidos.** `test_T8f` usaba una armature en pose T cuyo reposo no era vertical (el ejemplo no representaba un brazo colgando); `test_T12` no daba margen de tiempo para detectar el silencio del productor y su comprobación final era débil (se reemplazó por una comparación real contra el último paquete recibido). Resultado final: 12/12 pruebas del productor y 13/13 del consumidor.
4. **`requirements.txt` rompía la instalación.** Incluía `bpy`, que es pesado y exige una versión concreta de Python. Se separó en `requirements.txt` (ejecución) y `requirements-dev.txt` (pruebas).
5. **Error de ubicación en la guía de defensa.** La guía decía que el signo de profundidad se corrige en la fila 3 de `M_TO_BLENDER`; es la **fila 2** (`[0, 0, 1]`, línea 55). La fila 3 es arriba/abajo. Corregido en `02_guia_defensa_oral.md` y `README.md`.
6. **Aclaración de alcance.** MediaPipe extrae los 33 landmarks; el paquete UDP envía los 13 que usa la cinemática (ampliable en `SENT_LANDMARKS`). Documentado en `spec.md`.
7. **Nombre del modelo de MediaPipe.** El archivo de la carpeta del equipo se llama `pose_landmark_full.task` y el productor busca `pose_landmarker_full.task`; se documentó el uso de `--model` en el `README.md`.

## 4. Segundo prompt (2026-11-29) — texto literal del estudiante

Adjuntos: documento Word «Captura de movimiento → Gemelo Digital en Blender → ROS 2» y PDF de entregables; captura de la carpeta del proyecto.

```text
En base a este documento quisiera que me entregues los entregables del camino 1, los que me falta, tengo el modelo, tengo todos estos documentos, los que se ven en la captura, y tambien quiero que saques informacion del documento de word
```

Resultado: presentación de defensa (7 diapositivas, una por minuto), `README.md`, `requirements.txt` corregido, esta bitácora y la lista de entrega con el guion del video.

## 5. Correcciones y decisiones propias del equipo — **COMPLETAR**

> La rúbrica evalúa «cómo el estudiante guió, corrigió y restringió a la IA». Esta sección solo vale si es **real**: escribe lo que de verdad pasó en tu historial. No la inventes ni la «limpies».

| # | Qué propuso la IA | Qué detectó / corrigió el equipo (quién) | Cómo se verificó |
|---|---|---|---|
| 1 | [ej.: «el eje del codo giraba al revés»] | [ej.: «lo probamos con la mano hacia la cámara»] | [ej.: `--debug-axes`, T10] |
| 2 | [ ] | [ ] | [ ] |
| 3 | [ ] | [ ] | [ ] |

Puntos que conviene revisar con tus propios datos antes de la defensa: nombres reales de los huesos en `BONE_MAP`, ejes de flexión de tu antebrazo (`AXIS_SIGN`), parámetros `fc_min`/`beta` elegidos con tu cámara, y la latencia medida en la demo (T9).
