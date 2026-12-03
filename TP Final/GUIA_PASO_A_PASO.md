# Guía Paso a Paso — TP Final de Automación Industrial (ITBA 22.90)

**Sistema:** Robot colaborativo **Dobot Magician E6** + gripper de vacío (`ES01`) + cámara cenital (OpenCV)  
**Objetivo:** Detectar y apilar **3 cubos de 2×2×2 cm** (`20×20×20 mm`) dentro de un **cuadrado objetivo de 4×4 cm** (`40×40 mm`) ubicado en una esquina de la plancha de corte, combinando modelado cinemático/simulación en **MATLAB** y visión + control en vivo en **Python**.

---

## 1. Resumen de la Consigna y Aclaración Clave (6 ejes vs. 5 ejes)

### Objetivos del TP Final
El trabajo se divide en tres bloques técnicos más la defensa oral:

1. **Parte 1 — Caracterización y Modelado Cinemático (MATLAB):**
   - Definir la tabla de parámetros Denavit-Hartenberg (DH) del Dobot Magician E6, construir el modelo `SerialLink` (Robotics Toolbox) y verificar la consistencia entre cinemática directa (FK) e inversa (IK).
   - Analizar el espacio de trabajo alcanzable y la cobertura vertical sobre la plancha de corte y la zona de apilado de `4×4 cm`.
   - Obtener el **modelo cinemático simbólico** (`Symbolic Math Toolbox`) y cuantificar la **sensibilidad del TCP** ante errores de medición geométrica (`±0.5`, `±1.0`, `±2.0 mm`).
2. **Parte 2 — Planificación de Trayectorias y Simulación Pick & Place (MATLAB):**
   - Planificar trayectorias seguras con puntos intermedios (`via-points`), evasión de obstáculos, verificación de límites articulares/cartesianos, perfiles de velocidad/aceleración y manipulabilidad de Yoshikawa.
   - Simular el ciclo completo de **pick & place** de los 3 cubos apilados secuencialmente (`z = 20, 40, 60 mm`) dentro del cuadrado objetivo de `4×4 cm`, con accionamiento de vacío y retorno a `Home`.
3. **Parte 3 — Visión por Computadora e Integración en Vivo (Python + TCP/IP):**
   - Calibrar la cámara respecto a la plancha de corte y al sistema base del robot mediante **homografía proyectiva** (4 puntos).
   - Detectar automáticamente la posición `(x, y)` y orientación de los 3 cubos `20×20×20 mm` sobre la plancha de corte.
   - Enviar las trayectorias por TCP/IP (`192.168.5.1:29999`) al Dobot Magician E6 y ejecutar el apilado real con el gripper de vacío.
4. **Presentación Oral (PPT) y Entrega:**
   - Exposición técnica del desarrollo completo (modelado, simulación, arquitectura modular y resultados experimentales) y envío del material a la cátedra.

### Aclaración Clave para la Cátedra: 6 ejes + gripper (7 actuadores) vs. "5 ejes y un gripper"
> **Importante:** El enunciado menciona *"DOBOT Magician E6"* junto con *"seis actuadores (cinco ejes y un gripper)"*. Esta redacción presenta una discrepancia técnica que conviene aclarar brevemente con los profesores y dejar documentada en la presentación:
>
> - El **Dobot Magician E6** es un cobot de **6 ejes revolutos (`J1`–`J6`, arquitectura tipo UR, controlador V4, `CRRobotType = 150`)** confirmado por el *DOBOT TCP/IP Remote Control Interface Guide V4.6.6*, el SDK oficial `TCP-IP-CR-Python-V4`, la librería `DobotTCP` y el script de ejemplo `Ejemplo1_MovJ_asg.py`.
> - Sumando el **gripper eléctrico de vacío** (accionado por `ToolDO` o `DO`), el sistema real cuenta con **6 ejes + 1 gripper = 7 actuadores**.
> - **Criterio adoptado:** Todo el modelado DH, la cinemática simbólica, la simulación en MATLAB y el control TCP/IP en Python modelan fielmente los **6 grados de libertad (`J1`–`J6`)** del Magician E6. En la presentación y al consultar con la cátedra, se aclara que la referencia a "5 ejes" corresponde probablemente a una consigna heredada de un brazo de 5 GDL, y que en nuestra tarea de apilado vertical `J6` permanece libre o se usa opcionalmente para alinear el giro (*yaw*) de cada cubo (`ALIGN_BLOCK_YAW` en `config.py`).

**Especificaciones mecánicas de referencia del Dobot Magician E6:**
- **Alcance máximo:** `450 mm` (zona ciega interna `r ≈ 80 mm`) | **Carga útil:** `750 g` | **Repetibilidad:** `±0.1 mm`
- **Velocidad articular máxima:** `120 °/s` (todos los ejes) | **Velocidad TCP máxima:** `0.5 m/s`
- **Límites articulares de hoja de datos:** `J1: ±360°`, `J2: ±135°`, `J3: ±154°`, `J4: ±160°`, `J5: ±173°`, `J6: ±360°`
- **Convención de orientación (firmware V4):** Euler XYZ fijo `R = Rz(rz)·Ry(ry)·Rx(rx)`, unidades en **mm** y **grados**.
- **Ventosa estándar (`DOBOT ES01` / `DT-ES01`):** bomba eléctrica integrada de `24 V`, peso `250 g`, vacío `55 kPa`, offset nominal en Z desde la brida `≈ +65 mm` (verificar en el laboratorio).

---

## 2. Estado del Entorno y Mapa de Archivos

### Software y Toolboxes Verificados
- **MATLAB:** `R2026b Update 1 (26.2.0.3433840)` instalado y en `PATH` (`C:\Program Files\MATLAB\R2026b\bin\matlab.exe`).
  - **Peter Corke Robotics Toolbox (RTB) v10.4:** instalada en `C:\Users\Valentin Neme\Documents\MATLAB\RTB` y ya cargada en el path por defecto (`SerialLink`, `Link`, `ctraj`, `jtraj`, `ikine`, `ikcon` listos para usar).
  - **Toolboxes de MathWorks disponibles:** Symbolic Math Toolbox (`syms`), Robotics System Toolbox, Computer Vision Toolbox, Image Processing Toolbox, Control System Toolbox, Optimization Toolbox, Simulink.
  - **Nota sobre MVTB:** La *Machine Vision Toolbox* de Peter Corke **no está instalada**. En su lugar, toda la **Parte 3 (visión + control)** se implementó en **Python** usando **OpenCV**, lo que evita duplicar pipelines entre MATLAB y Python y permite controlar el robot en tiempo real desde un único flujo modular.
- **Python (entorno virtual del proyecto `.venv`):** `.venv\Scripts\python.exe` (Python `3.12.10`) con:
  - `DobotTCP == 1.2.0` (wrapper limpio específico para Dobot Magician E6 con `Dobot`, `Sucker`, `FlexGripper`, `Feedback`)
  - `opencv-python == 5.1.0.95` (`cv2`)
  - `numpy == 2.5.5`
  - `multipledispatch == 1.0.0`

### Mapa Completo de Archivos del Proyecto

#### A. Código MATLAB — Partes 1 y 2 (`TP Final\matlab\`)
| Archivo | Descripción |
| :--- | :--- |
| `TP Final\matlab\config_dobot_e6.m` | Parámetros centralizados (`cfg`): tabla DH nominal (`d1=167, a2=189, a3=167, d4=101, d5=86, d6=65 mm` — **actualizar con `PositiveKin` en laboratorio**), ventosa (`L_tool=65 mm`), límites articulares oficiales y seguros, caja cartesiana segura, `q_home_deg = [0, -15, -80, 5, 90, 0]`, plancha (`200×260 mm`), cubos (`20×20×20 mm`), cuadrado objetivo (`40×40 mm` centrado en `[340, -160] mm`) y `z_safe = 130 mm`. |
| `TP Final\matlab\crear_modelo_dobot.m` | Construye el objeto `SerialLink` de RTB v10.4 con `.tool = transl(0,0,65)` y límites `.qlim`. |
| `TP Final\matlab\verificar_limites_seguros.m` | Validador compartido de seguridad: límites articulares, holgura sobre mesa (`z >= 10 mm`), zona ciega interna (`r_xy >= 80 mm`), alcance máximo y obstáculos 3D (AABB). |
| `TP Final\matlab\resolver_ik_dobot.m` | Solver IK continuo en rama codo arriba (*elbow-up*) usando `ikine` con `J1` analítico y respaldo automático con `ikcon`. |
| `TP Final\matlab\parte1_caracterizacion.m` | Imprime tabla DH, valida error FK→IK, ejecuta análisis Monte Carlo (6000 muestras) del espacio de trabajo y cobertura vertical sobre la plancha y zona de `4×4 cm`. Genera `figuras\parte1_espacio_trabajo.png`. |
| `TP Final\matlab\parte1_modelo_simbolico.m` | Obtiene la cadena cinemática simbólica (`syms q1..q6 d1 a2 a3 d4 d5 d6 Ltool real`), el Jacobiano de sensibilidad geométrica `J_param = jacobian(p, params)` y cuantifica el error RMS/máximo del TCP para perturbaciones de `±0.5 / ±1.0 / ±2.0 mm`. Genera `figuras\parte1_sensibilidad_simbolica.png`. |
| `TP Final\matlab\planificar_trayectoria_segura.m` | Planificador modular por *via-points* (`ctraj`/`jtraj` + IK continua), cálculo de velocidades/aceleraciones (`qd`, `qdd`), manipulabilidad de Yoshikawa y chequeo de colisiones punto a punto. |
| `TP Final\matlab\parte2_trayectorias.m` | Ciclo completo con evasión de obstáculo de `85 mm` (`Home -> P_ini -> P_fin -> Home` pasando por `z_safe = 130 mm`). Genera `figuras\parte2_trayectoria_3d.png` y `figuras\parte2_perfiles_articulares.png`. |
| `TP Final\matlab\simular_pick_and_place.m` | Simulación integral de apilado de los 3 cubos `20×20×20 mm` hasta `z = 20, 40, 60 mm` dentro del cuadrado `40×40 mm`, con estado de vacío ON/OFF y retorno a `q_home`. Genera `figuras\parte2_pick_and_place_3d.png`. |
| `TP Final\matlab\figuras\*.png` | Carpeta con las 5 figuras de alta resolución listas para la presentación PPT. |

#### B. Código Python — Parte 3 y Calibración (`TP Final\python\`)
| Archivo | Descripción |
| :--- | :--- |
| `TP Final\python\config.py` | Configuración centralizada: red (`192.168.5.1:29999`), velocidades (`SPEED_FACTOR=20`, `APPROACH_SPEED_FACTOR=10`), `Q_HOME`, orientación vertical `(180, 0, 0)`, alturas (`Z_TABLE`, `SUCTION_CUP_OFFSET_Z`, `Z_SAFE=140 mm`), `WORKSPACE_LIMITS`, geometría de plancha y esquina objetivo (`TARGET_CORNER`), modo de gripper (`"tool_do"` o `"controller_do"`) y parámetros de visión. |
| `TP Final\python\identificar_dh_robot.py` | Consulta `PositiveKin(J1..J6)` al firmware del Dobot en 12 poses canónicas **sin habilitar ni mover el robot**, ajusta `(d1, a2, a3, d4, d5, d6)` por Gauss-Newton, imprime el bloque listo para pegar en `config_dobot_e6.m` y guarda `dh_identificacion.json`. |
| `TP Final\python\calibracion_mesa.py` | Calibración interactiva OpenCV de 4 puntos (`run_interactive_calibration`), cálculo de homografía (`compute_homography`), conversión `pixel_to_robot_xy` / `robot_xy_to_pixel` y persistencia en `calibration.json`. |
| `TP Final\python\vision_bloques.py` | Rectificación ortogonal de la plancha (`4 px/mm`) para eliminar distorsión de perspectiva, detección de cubos `20×20 mm` con 3 métodos intercambiables (`adaptive_contour`, `background_diff`, `hsv_color`), filtrado métrico (~`400 mm²`), exclusión de zona objetivo y generador sintético de pruebas (`generate_synthetic_scene`). |
| `TP Final\python\control_dobot.py` | Clase `DobotPickPlaceController` sobre `DobotTCP==1.2.0` (`Dobot`, `Sucker`, `MovJ`, `MovL`, `ToolDO`/`DO`) + simulador `MockDobot`. Implementa validación de workspace, `pick_block`, `place_block` (apilado progresivo) y `run_stacking_sequence`. |
| `TP Final\python\main_pick_and_place.py` | Punto de entrada CLI unificado con modos `--dry-run`, `--image <ruta>`, `--calibrate` y `--live`, más flags `--method`, `--bg-image`, `--calib`, `--camera`, `--speed`, `--gripper`, `--seed`, `--auto`, `--save-debug`. |

#### C. Referencia del Fabricante (`TP Final\TCP-IP-CR-Python-V4\`)
- Contiene el SDK oficial V4 (`dobot_api.py`), el manual `assets\en\DOBOT TCP_IP Remote Control Interface Guide V4.6.6_en.pdf`, y los scripts de prueba previos (`Ejemplo1_MovJ_asg.py` y `TestOpenCV.py`).

---

## 3. Fase A — Verificación Offline (antes de ir al laboratorio)

Todos los comandos siguientes se ejecutan desde **PowerShell** ubicado en la raíz del workspace (`c:\Users\Valentin Neme\Desktop\Robotica`).

### 3.1. Ejecutar MATLAB (Partes 1 y 2)
Para ejecutar los 4 scripts en modo *batch* (sin abrir el entorno gráfico) y regenerar las 5 figuras:

```powershell
matlab -batch "cd('c:\Users\Valentin Neme\Desktop\Robotica\TP Final\matlab'); parte1_caracterizacion; parte1_modelo_simbolico; parte2_trayectorias; simular_pick_and_place;"
```

También se pueden correr individualmente (por ejemplo, si quieren ver las figuras interactivas en MATLAB Desktop, abrir la carpeta `TP Final\matlab\` y ejecutar cada script por nombre):

```powershell
matlab -batch "cd('c:\Users\Valentin Neme\Desktop\Robotica\TP Final\matlab'); parte1_caracterizacion;"
matlab -batch "cd('c:\Users\Valentin Neme\Desktop\Robotica\TP Final\matlab'); parte1_modelo_simbolico;"
matlab -batch "cd('c:\Users\Valentin Neme\Desktop\Robotica\TP Final\matlab'); parte2_trayectorias;"
matlab -batch "cd('c:\Users\Valentin Neme\Desktop\Robotica\TP Final\matlab'); simular_pick_and_place;"
```

**Resultados verificados esperados (valores nominales actuales):**
- `parte1_caracterizacion`: error máximo FK→IK de **`7.59e-07 mm`** en posición y **`5.43e-05 °`** en orientación.
- `parte1_modelo_simbolico`: discrepancia simbólico vs. `SerialLink` de **`6.51e-14 mm`**. Sensibilidad unitaria `||dp/dp_k|| = 1.000 mm/mm` en los 7 parámetros; error combinado en TCP (RMS / peor caso):
  - `±0.5 mm` → **`1.32 / 3.50 mm`**
  - `±1.0 mm` → **`2.65 / 7.00 mm`**
  - `±2.0 mm` → **`5.29 / 14.00 mm`** (crítico frente a `±0.1 mm` de repetibilidad y `10 mm` de margen lateral al apilar un cubo de `20 mm` en un cuadrado de `40 mm`).
- `parte2_trayectorias`: `229` muestras (`11.40 s`), **0 colisiones/violaciones**, velocidad articular máxima **`97.63 °/s`** (`< 120 °/s`), manipulabilidad mínima `2.46e+06`.
- `simular_pick_and_place`: `398` muestras (`19.85 s`), **3/3 cubos apilados** (torre de `60.0 mm`), **0 colisiones/violaciones**.

**Dónde inspeccionar las figuras generadas:**  
`TP Final\matlab\figuras\`
1. `parte1_espacio_trabajo.png`
2. `parte1_sensibilidad_simbolica.png`
3. `parte2_trayectoria_3d.png`
4. `parte2_perfiles_articulares.png`
5. `parte2_pick_and_place_3d.png`

### 3.2. Ejecutar Python en Modo Simulación (`--dry-run`)

1. **Simulación completa de visión + MockDobot (método por defecto `adaptive_contour`):**
```powershell
.\.venv\Scripts\python.exe "TP Final\python\main_pick_and_place.py" --dry-run
```
*Resultado esperado:* `3/3` bloques detectados (error medio **`0.332 mm`**, máximo **`0.356 mm`**, error angular `0.05–0.51 °`, áreas `399.3–400.8 mm²`), `MockDobot` apila en `z_place = 22.0 / 42.0 / 62.0 mm` con `z_safe = 140.0 mm` (`62` comandos, **0 errores**).

2. **Prueba alternativa con resta de fondo (`background_diff`) y salida del controlador (`controller_do`):**
```powershell
.\.venv\Scripts\python.exe "TP Final\python\main_pick_and_place.py" --dry-run --method background_diff --gripper controller_do --seed 7
```
*Resultado esperado:* `3/3` bloques detectados (error medio **`0.192 mm`**, máximo **`0.261 mm`**, **0 errores**).

3. **Simulación del script de identificación DH:**
```powershell
.\.venv\Scripts\python.exe "TP Final\python\identificar_dh_robot.py" --dry-run
```
*Resultado esperado:* Converge desde una semilla perturbada a los parámetros nominales con residuo **`0.00000 mm`** (código de salida `0`).

**Dónde inspeccionar la imagen de diagnóstico de visión:**  
- `TP Final\python\debug_dry_run.png` (muestra los contornos detectados, centroides, coordenadas `(x, y)` en mm del robot y el cuadrado objetivo de `40×40 mm`).

---

## 4. Fase B — Puesta en Marcha en el Laboratorio (Dobot Magician E6 Real)

Seguir estos **5 pasos en orden** la primera vez que se conecten al robot en el laboratorio.

### Paso 1 — Red, Modo TCP/IP y Extracción Exacta de Parámetros DH (¡sin mover el robot!)

> **Por qué este paso es obligatorio:** Dobot no publica la tabla numérica DH exacta (`d1, a2, a3, d4, d5, d6`) en los manuales públicos del Magician E6. Los valores actuales en `config_dobot_e6.m` son nominales. Consultar `PositiveKin` al firmware garantiza **0.001 mm de concordancia** entre MATLAB y el robot real.

1. **Configuración de red:**
   - Conectar el cable Ethernet entre la PC y el Dobot Magician E6.
   - Configurar IP estática en el adaptador Ethernet de Windows en la subred del robot:
     - **IP PC:** `192.168.5.100` (cualquier `192.168.5.x` distinta de `.1`)
     - **Máscara:** `255.255.255.0`
   - Verificar conectividad desde PowerShell:
     ```powershell
     ping 192.168.5.1
     ```
   - En **DobotStudio Pro**, verificar que el controlador esté en **modo TCP/IP** (puerto Dashboard `29999`, Feedback `30004`).
2. **Extraer los parámetros DH reales (sin habilitar ni mover los motores):**
   ```powershell
   .\.venv\Scripts\python.exe "TP Final\python\identificar_dh_robot.py" --ip 192.168.5.1 --port 29999
   ```
   - El script consulta `PositiveKin` en 12 poses canónicas, imprime el residuo de ajuste y genera `TP Final\python\dh_identificacion.json` más un bloque de código MATLAB listo para copiar.
   - *(Respaldo offline si necesitás cruzar datos: URDF oficial en `github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4` o modelo `Dobot Magician E6` en RoboDK).*
3. **Actualizar MATLAB y regenerar figuras:**
   - Copiar los valores exactos `(d1, a2, a3, d4, d5, d6)` en `TP Final\matlab\config_dobot_e6.m` (y actualizar `L_tool` con la longitud medida de la ventosa).
   - Re-ejecutar el comando `matlab -batch` de la Sección 3.1 para que las 5 figuras de `TP Final\matlab\figuras\` reflejen la cinemática real del laboratorio.

---

### Paso 2 — Verificación de IO del Gripper de Vacío y Medición Geométrica en `config.py`

1. **Identificar el cableado del gripper de vacío (`tool_do` vs. `controller_do`):**
   - Si la ventosa eléctrica `ES01` está conectada al puerto de herramienta en la muñeca, usar `GRIPPER_MODE = "tool_do"` (`ToolDO(1)`, manejado por `DobotTCP.Sucker`).
   - Si la bomba de vacío está conectada a las salidas digitales de la base del controlador (como en el comentario de `Ejemplo1_MovJ_asg.py`), usar `GRIPPER_MODE = "controller_do"` (`DO(1, 1)` / `DO(1, 0)`).
   - *Nota:* El comando `SetToolPower` **no está soportado** en el Magician E6 (ver guía V4.6.6, p. 62).
   - Probar encendido/apagado de vacío manualmente desde DobotStudio Pro (o con `DO(1,1)` / `ToolDO(1,1)`) y confirmar que levante y suelte un cubo de `2×2×2 cm` sin demora excesiva.
2. **Medir alturas y coordenadas reales con el robot en modo *jog* lento:**
   - Llevar manualmente la punta de la ventosa (con orientación vertical `rx=180, ry=0, rz=0`) hasta **rozar suavemente la superficie de la plancha de corte**. Anotar el valor de `Z` que reporta `GetPose()` / DobotStudio Pro:
     - Si el controlador **ya tiene configurado el Tool frame** de la ventosa: poner ese valor en `Z_TABLE` y dejar `SUCTION_CUP_OFFSET_Z = 0.0`.
     - Si el controlador está en `tool=0` (brida desnuda): medir la altura de la brida cuando la ventosa roza la mesa y cargar `Z_TABLE` + `SUCTION_CUP_OFFSET_Z` (nominal `~65 mm` para `ES01`) de modo que `Z_TABLE + SUCTION_CUP_OFFSET_Z` corresponda a la posición de la brida al tocar la mesa.
   - Llevar la ventosa sobre las esquinas del rectángulo de referencia marcado en la plancha de corte (`P0`, `P1`, `P2`, `P3`) y anotar `(X, Y)` de `P0` y el ángulo de rotación respecto al eje X del robot.
3. **Actualizar `TP Final\python\config.py`:**
   - `GRIPPER_MODE` (`"tool_do"` o `"controller_do"`), `GRIPPER_DO_INDEX`, `GRIPPER_USE_FEEDBACK` (`True` solo si hay sensor `DI` de vacío conectado).
   - `Z_TABLE`, `SUCTION_CUP_OFFSET_Z`, `Z_PICK_CLEARANCE` (empezar en `0.0`; si la ventosa necesita comprimir levemente para sellar, usar `-0.5` o `-1.0 mm`), `Z_PLACE_CLEARANCE` (`2.0 mm`), `Z_SAFE` (`140.0 mm`).
   - `MAT_WIDTH_MM`, `MAT_HEIGHT_MM`, `MAT_ORIGIN_IN_ROBOT_XY`, `MAT_ROTATION_DEG`.
   - `TARGET_CORNER` (`"bottom_left"`, `"bottom_right"`, `"top_right"`, `"top_left"`) o, para máxima precisión, medir directamente el centro del cuadrado de `4×4 cm` con el TCP del robot y fijarlo en `TARGET_CENTER_OVERRIDE_ROBOT_XY = (x_mm, y_mm)`.
   - Revisar `WORKSPACE_LIMITS` (`x_min`, `x_max`, `y_min`, `y_max`, `z_min`, `z_max`, `r_min`, `r_max`) para que cubran toda la plancha sin permitir acercarse a la base ni a la mesa.

---

### Paso 3 — Calibración de Cámara por Homografía (`--calibrate`)

1. **Verificar índice de la cámara USB:**
   - En `TestOpenCV.py` del laboratorio la cámara aparecía en el índice `2` (`--camera 2`). Si en tu PC es la única cámara externa, probar `--camera 0`, `1` o `2`.
   - Fijar la cámara en un soporte rígido mirando hacia la plancha de corte (no necesita estar perfectamente perpendicular: la homografía corrige la inclinación automáticamente).
2. **Ejecutar calibración interactiva de 4 puntos:**
   ```powershell
   .\.venv\Scripts\python.exe "TP Final\python\main_pick_and_place.py" --calibrate --camera 2
   ```
   - Hacer clic con el mouse exactamente sobre las **4 esquinas del rectángulo de referencia** de la plancha en este orden:
     1. **`P0`** — esquina inferior-izquierda `(0, 0)`
     2. **`P1`** — esquina inferior-derecha `(MAT_WIDTH_MM, 0)`
     3. **`P2`** — esquina superior-derecha `(MAT_WIDTH_MM, MAT_HEIGHT_MM)`
     4. **`P3`** — esquina superior-izquierda `(0, MAT_HEIGHT_MM)`
   - Presionar la tecla de confirmación indicada en ventana. Se guardará `TP Final\python\calibration.json` con las matrices de homografía y el error de reproyección en mm.
3. **Recalibración rápida si la cámara se mueve entre pruebas:**
   - Si alguien toca el trípode o mueve la plancha, basta con volver a ejecutar el mismo comando `--calibrate --camera 2` (toma menos de 20 segundos y sobrescribe `calibration.json` automáticamente). No hace falta tocar ningún otro archivo.

---

### Paso 4 — Ajuste del Detector de Bloques 2×2×2 cm según Color y Material

Antes de habilitar el robot, validar la visión sobre una foto real de la plancha con los 3 cubos colocados:

1. **Elegir el método más adecuado en el laboratorio:**
   - **`adaptive_contour` (por defecto):** trabaja en espacio de color *Lab* comparando cada píxel contra la mediana de la plancha, suprime la grilla de `10 mm` morfológicamente y filtra por área métrica (`~400 mm²`), lado (`~20 mm`) y cuadratura. Ideal cuando los cubos contrastan bien con la plancha y no querés sacar foto de fondo.
   - **`background_diff` (recomendado si hay reflejos o bajo contraste):** sacar una foto de la **plancha vacía** (ej. `fondo.png`) con la cámara fija y ejecutar pasando `--method background_diff --bg-image fondo.png`. Es inmune al color de los cubos y al patrón de la plancha.
   - **`hsv_color`:** ideal si los 3 cubos son de un mismo color vivo (por ejemplo, impresos en PLA rojo/azul/verde). Ajustar los rangos `HSV` en `TP Final\python\config.py` (ya soporta *wrap-around* del rojo).
2. **Probar sin mover el robot (`--image`):**
   ```powershell
   .\.venv\Scripts\python.exe "TP Final\python\main_pick_and_place.py" --image foto_lab.png --method adaptive_contour --save-debug debug_lab.png
   ```
   *(O con fondo vacío: agregar `--method background_diff --bg-image fondo.png`).*
3. Abrir `debug_lab.png` y verificar:
   - Que detecte exactamente **3 bloques** (ni falsos positivos ni bloques omitidos).
   - Que los centroides caigan en el centro geométrico de cada cara superior y que las coordenadas `(x_robot, y_robot)` impresas en consola coincidan con la posición física medida sobre la mesa (error esperado `< 2 mm`).
   - Que ningún bloque dentro del cuadrado objetivo de `4×4 cm` sea confundido como cubo a levantar (la exclusión de zona objetivo ya está activa).

---

### Paso 5 — Ejecución Segura en Vivo (`--live --speed 15`) y Prueba Final

#### Checklist de Seguridad Previo
- [ ] **Botón de parada de emergencia (E-Stop)** al alcance de la mano.
- [ ] Área de trabajo despejada de cables, herramientas y manos.
- [ ] `Z_TABLE`, `SUCTION_CUP_OFFSET_Z` y `WORKSPACE_LIMITS` verificados en `config.py`.
- [ ] Calibración `calibration.json` vigente (cámara y plancha inmóviles desde el Paso 3).
- [ ] Velocidad inicial baja (`--speed 15`, descenso vertical automático a `APPROACH_SPEED_FACTOR = 10`).
- [ ] Confirmación interactiva activa (**NO** usar `--auto` en las primeras corridas).

#### Comando de Primera Corrida en Vivo
```powershell
.\.venv\Scripts\python.exe "TP Final\python\main_pick_and_place.py" --live --camera 2 --speed 15 --gripper tool_do
```
*(Cambiar `--gripper tool_do` por `--gripper controller_do` si la bomba está en `DO(1)`, y agregar `--method background_diff --bg-image fondo.png` si usan resta de fondo).*

#### Protocolo de Verificación Durante la Prueba
1. El programa captura la imagen, detecta los 3 cubos, guarda la imagen de diagnóstico y **muestra en consola las coordenadas `(x, y)` de cada cubo y del punto de apilado**, esperando confirmación manual antes de mover el robot.
2. Revisar los números en consola: comprobar que todos los `(x, y)` estén dentro de la plancha y que las alturas de apilado sean `z_table + 20 / 40 / 60 mm + clearance` con tránsito en `Z_SAFE = 140 mm`.
3. Confirmar para iniciar el ciclo y observar de cerca:
   - Primer descenso vertical sobre el Cubo 1 (verificar que la ventosa apoye sin aplastar ni quedar corta; ajustar `Z_PICK_CLEARANCE` en pasos de `±0.5 mm` si hiciera falta).
   - Activación de vacío y elevación limpia a `Z_SAFE`.
   - Depósito centrado dentro del cuadrado de `4×4 cm` para los cubos 1, 2 y 3, y retorno final a `Q_HOME`.
4. Una vez comprobada la repetibilidad (3/3 cubos apilados sin caídas ni golpes), se puede subir gradualmente la velocidad (`--speed 25` o `30`) y, para la demostración final ante los docentes, usar `--auto` si desean ejecución continua sin pausa intermedia.

---

## 5. Fase C — Presentación Oral (PPT) y Entrega

### Estructura Sugerida de Diapositivas (10–12 slides)
| # | Título sugerido | Contenido y material visual directo del proyecto |
| :-: | :--- | :--- |
| 1 | **Portada y Consigna** | ITBA 22.90 Automación Industrial — Integrantes, objetivo (3 cubos `2×2×2 cm` apilados en cuadrado `4×4 cm` con Dobot Magician E6). |
| 2 | **Caracterización del Robot y Aclaración 6-DOF** | Especificaciones del Magician E6 (`450 mm`, `±0.1 mm`, `120 °/s`, ventosa `ES01`) y aclaración técnica: 6 ejes (`J1`–`J6`) + gripper de vacío (`7` actuadores) vs. texto de 5 ejes. |
| 3 | **Identificación DH y Validación FK/IK (Parte 1)** | Metodología sin movimiento con `identificar_dh_robot.py` (`PositiveKin`), tabla DH real calibrada y validación FK→IK (`7.59e-07 mm` / `5.43e-05 °`). |
| 4 | **Espacio de Trabajo y Cobertura (Parte 1)** | Figura `TP Final\matlab\figuras\parte1_espacio_trabajo.png` — nube Monte Carlo (6000 muestras), zona ciega interna (`80 mm`) y cobertura vertical sobre la plancha y zona `4×4 cm`. |
| 5 | **Modelo Simbólico y Sensibilidad Geométrica (Parte 1)** | Figura `TP Final\matlab\figuras\parte1_sensibilidad_simbolica.png` — Jacobiano paramétrico `J_param`, impacto de errores de medición (`±0.5 / ±1.0 / ±2.0 mm` → hasta `14 mm` peor caso) y justificación de calibrar DH con `PositiveKin`. |
| 6 | **Planificación de Trayectorias y Obstáculos (Parte 2)** | Figuras `parte2_trayectoria_3d.png` y `parte2_perfiles_articulares.png` — *via-points*, evasión de obstáculo de `85 mm` vía `z_safe = 130 mm`, velocidades `< 120 °/s` (`97.63 °/s`), manipulabilidad y 0 colisiones. |
| 7 | **Simulación Integral de Pick & Place (Parte 2)** | Figura `TP Final\matlab\figuras\parte2_pick_and_place_3d.png` — ciclo completo de 3 cubos apilados (`60 mm`), secuencia de vacío ON/OFF y retorno a `Home`. |
| 8 | **Arquitectura Modular en Python (Parte 3)** | Diagrama de módulos (`config.py`, `identificar_dh_robot.py`, `calibracion_mesa.py`, `vision_bloques.py`, `control_dobot.py`, `main_pick_and_place.py`) y justificación de OpenCV + `DobotTCP` frente a la ausencia de MVTB. |
| 9 | **Calibración por Homografía y Visión (Parte 3)** | Rectificación ortogonal (`4 px/mm`), comparación de los 3 detectores (`adaptive_contour`, `background_diff`, `hsv_color`), precisión medida (`0.19–0.33 mm` en `--dry-run`) e imágenes `debug_dry_run.png` + `debug_lab.png`. |
| 10 | **Integración Real y Protocolo de Seguridad** | Comunicación TCP/IP (`192.168.5.1:29999`), validación de `WORKSPACE_LIMITS`, manejo de `ToolDO`/`DO` y medidas de seguridad en laboratorio. |
| 11 | **Resultados Experimentales / Video Demo** | Fotos/video del apilado real de los 3 cubos en el cuadrado de `4×4 cm`, tiempos de ciclo y precisión observada. |
| 12 | **Conclusiones y Mejoras Futuras** | Lecciones aprendidas (importancia de `PositiveKin`, calibración rápida por homografía, robustez de iluminación) y posibles extensiones (alineación de *yaw* `ALIGN_BLOCK_YAW = True`, feedback `DI` de vacío). |

### Entrega por Correo Electrónico
Enviar la presentación (PPT/PDF) y el código modular (MATLAB + Python) a los docentes de la cátedra:
- `roarias@itba.edu.ar`
- `fsofio@itba.edu.ar`
- `aghersin@itba.edu.ar`

#### Checklist Final Antes de Enviar
- [ ] Figuras de `TP Final\matlab\figuras\` regeneradas con los parámetros DH reales del laboratorio (`identificar_dh_robot.py`).
- [ ] Imagen de detección real (`debug_lab.png`) y video corto de respaldo de la demo en vivo incluidos en la presentación.
- [ ] Todos los scripts comentados y limpios (sin credenciales ni rutas rotas).
- [ ] Correo enviado con copia a los tres profesores (`roarias@itba.edu.ar`, `fsofio@itba.edu.ar`, `aghersin@itba.edu.ar`) y a los integrantes del grupo.
