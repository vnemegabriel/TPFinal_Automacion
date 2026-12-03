# Guía Paso a Paso — TP Final Dobot Magician E6 (22.90 Automación Industrial)

## 1. Resumen y aclaración clave
- **Objetivo**: Pick & place de **3 cubos de 2×2×2 cm** (`20×20×20 mm`) en posiciones aleatorias de una mesa de corte, apilándolos secuencialmente en un **cuadrado objetivo de 4×4 cm** (`40×40 mm`) en una esquina de la mesa, usando visión superior (cámara en posición aproximada) y sin colisiones.
- **Aclaración para la cátedra**: La consigna menciona *"DOBOT Magician E6"* y *"cinco ejes y un gripper"*, pero el Magician E6 es un cobot de **6 ejes (`J1`–`J6`) + gripper de vacío**. Todo el modelo está construido en 6 GDL exactos a partir del **URDF oficial de Dobot** (`Dobot-Arm/DOBOT_6Axis_ROS2_V4`).

---

## 2. Estructura mínima de archivos

### URDF oficial (`TP Final/urdf/`)
- `me6_robot.urdf` + `meshes/me6/*.STL`: modelo oficial SolidWorks→URDF del Dobot Magician E6.
- **Parámetros DH estándar exactos derivados del URDF** (error `< 0.003 mm` vs. `importrobot`):

| Eje | `d` (mm) | `a` (mm) | `α` (rad) | `offset` (rad) | Límites URDF (deg) |
|---|---:|---:|---:|---:|---|
| J1 | `166.80` | `0` | `+π/2` | `-π/2` | `±359.2°` |
| J2 | `0` | `189.06` | `0` | `+π/2` | `±135.0°` |
| J3 | `0` | `160.00` | `0` | `0` | `±154.0°` |
| J4 | `86.00` | `0` | `+π/2` | `+π/2` | `±160.0°` |
| J5 | `101.00` | `0` | `-π/2` | `0` | `±173.0°` |
| J6 | `47.00` | `0` | `0` | `0` | `±359.2°` |
| **Tool** | `L_tool = 65.0` | — | — | — | Ventosa eléctrica ES01 (`ToolDO(1)`) |

### MATLAB — Partes 1 y 2 (`TP Final/matlab/`, 3 archivos)
1. `dobot_e6.m`: modelo `SerialLink` (RTB v10.4) con parámetros DH del URDF, carga opcional de `me6_robot.urdf`, `q_home` y límites seguros.
2. `parte1_caracterizacion.m`: verificación FK vs. URDF oficial, FK→IK, espacio de trabajo 3D + zona segura y **modelo simbólico** de sensibilidad a errores de medida (`figuras/parte1_*.png`).
3. `parte2_trayectorias.m`: planificación con `jtraj`/`ctraj`, evasión de obstáculos y simulación de apilado de los 3 cubos en la esquina `4×4 cm` (`figuras/parte2_*.png`).

### Python — Parte 3, Gemelo Digital y Robot Real (`TP Final/python/`, 3 archivos)
1. `vision.py`: calibración interactiva por homografía (4 esquinas) + detección modular de cubos (`adaptive_contour`, `background_diff`, `hsv_color`).
2. `dobot_pick_place.py`: configuración central `CFG`, controlador seguro sobre `DobotTCP 1.2.0`, `--check-dh`, `--sim` (atajo para gemelo) y `--live` (robot real).
3. `gemelo_digital.py`: gemelo digital del Dobot Magician E6 basado en el URDF oficial + servidor TCP Dobot V4 en `127.0.0.1:29999`, trayectorias quínticas (`MovJ`) y cartesianas (`MovL`), física de ventosa/apilado, texturas reales desde `TP Final/fotos_piezas/`, edición interactiva de piezas y batería `--self-test`.

---

## 3. Verificación Offline y Gemelo Digital

```powershell
# MATLAB: correr Partes 1 y 2 completas (genera figuras en TP Final\matlab\figuras\)
matlab -batch "addpath('TP Final/matlab'); parte1_caracterizacion; parte2_trayectorias;"

# Batería automática de robustez (10 semillas aleatorias + tests negativos de seguridad + chequeo IK)
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\gemelo_digital.py" --self-test

# Gemelo Digital interactivo (Terminal 1): servidor TCP 127.0.0.1:29999 + visor 3D + cámara virtual
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\gemelo_digital.py"

# Correr prueba completa contra el gemelo (Terminal 2):
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --sim

# Limpiar, tirar piezas nuevas al azar y volver a correr en 1 comando:
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --sim --reset
```

**Controles rápidos en la ventana del gemelo:**
- **Panel izquierdo (3D):** arrastrar con click izquierdo para rotar la cámara.
- **Panel derecho (Cámara Virtual):** arrastrar una pieza para moverla sobre la plancha; rueda del mouse (o teclas `,` / `.`) para rotarla. Al soltar actualiza `virtual_cam.png` automáticamente.
- **Teclas:** `r` (reset a posición inicial), `n` (3 piezas nuevas al azar), `s` (guardar captura), `q` (salir).

---

## 4. Puesta en Marcha en el Laboratorio (Checklist de 3 minutos)

1. **Red y modo TCP/IP**: Conectar Ethernet (PC en `192.168.5.10/24`, Dobot en `192.168.5.1:29999`) y activar modo TCP/IP en el robot.
2. **Confirmar cinemática sin habilitar motores**:
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --check-dh
   ```
3. **Medir y ajustar 4 parámetros físicos críticos en `CFG`** (`TP Final/python/dobot_pick_place.py`):
   - **`z_table_mm` (crítico para evitar choque):** en modo *drag*/jog, apoyar suavemente la punta de la ventosa negra sobre la plancha verde, leer `Z` en `GetPose()` y cargarlo en `z_table_mm` (salvo que ya tengan configurado el *Tool Frame* de `~65–75 mm` en DobotStudio).
   - **`mat_origin_robot_mm` y `mat_rot_deg`:** verificar con `GetPose()` tocando 2 esquinas de la plancha si quedó alineada con `+X` o rotada `±90°`. Mantener las piezas a radio **`r ≥ 215 mm`** del centro de la base (por debajo de ~205 mm en pick vertical a `z=19 mm`, el E6 alcanza su límite físico `J3 = -154°`).
   - **`block_mm`:** medir las piezas finales con calibre/regla (si no son `20×20×20 mm`, actualizar).
   - **`camera_index` y `gripper_mode`:** confirmar cámara con `TestOpenCV.py` y mantener `"tool_do"` (ventosa conectada al puerto `ToolIO` de la muñeca).
4. **Calibrar cámara (4 esquinas de la plancha)** — repetir si se mueve el brazo de la cámara:
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --calibrate
   ```
5. **Validar visión sin mover el robot** (revisar `debug_live.png`) y luego ejecutar en vivo a baja velocidad:
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --image foto_lab.jpg
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --live --speed 10
   ```
   - Si las piezas tienen bajo contraste, usar `--method background_diff --bg-image mesa_vacia.jpg` o `--method hsv_color`.

---

## 5. Marco Teórico (22.90 — Temario del Segundo Parcial)

- **Generación de trayectorias (Craig cap. 7):**
  - *Espacio articular (`jtraj` / `MovJ`):* polinomios **quínticos** reposo-a-reposo $\theta(s) = \theta_0 + (\theta_f - \theta_0)(10s^3 - 15s^4 + 6s^5)$, que garantizan continuidad de posición, velocidad y aceleración nula en los bordes (evitando picos de *jerk* que excitan resonancias). Se usan en los traslados aéreos a `z_safe`, donde no importa la curva exacta y se evitan singularidades.
  - *Espacio cartesiano (`ctraj` / `MovL`):* interpolación en línea recta con orientación continua para el descenso y ascenso vertical sobre cada pieza y sobre la torre. El gemelo y MATLAB verifican los **3 problemas geométricos de Craig §7.3**: puntos intermedios inalcanzables / colisión con la mesa, cercanía a singularidades ($\dot{\Theta} = J^{-1}\nu$) y cambios bruscos de configuración articular.
- **Control lineal, no lineal y estabilidad (Craig caps. 9–10 + Apéndice A1):**
  - Los manipuladores industriales con alta relación de reducción ($\eta \gg 1$, inercia efectiva $I + \eta^2 I_m$ casi constante, Craig §9.6) operan con lazos cerrados PD/PID por articulación más compensación de gravedad $\tau = K_p E - K_d \dot{\Theta} + \hat{G}(\Theta)$.
  - Por el **método directo de Lyapunov + Krasovski–LaSalle** (Craig ej. 10.6), tomando la energía total $v = \frac{1}{2}\dot{\Theta}^T M(\Theta)\dot{\Theta} + \frac{1}{2} E^T K_p E > 0$, se obtiene $\dot{v} = -\dot{\Theta}^T K_d \dot{\Theta} \le 0$ (usando $\frac{1}{2}\dot{\Theta}^T\dot{M}\dot{\Theta} = \dot{\Theta}^T V$), garantizando **estabilidad asintótica global** en regulación hacia cada punto de pick/place.
- **Contacto y control de fuerza (Craig cap. 11):**
  - Al apoyar la ventosa sobre el cubo existe restricción natural de posición en la normal ($\hat{Z}$) y libertad tangencial en $(\hat{X}, \hat{Y})$. En la práctica industrial (Craig §11 / compliancia pasiva), la copa de silicona elástica de la ventosa `ES01` absorbe pequeñas tolerancias en $\hat{Z}$ (`z_pick_offset_mm = 1 mm`) sin requerir sensor de fuerza activo ni control híbrido.

---

## 6. Entrega y Presentación Oral (PPT)
- Enviar PPT + carpetas `TP Final/matlab/`, `TP Final/python/` y `TP Final/urdf/` antes de exponer a:
  - Rodolfo Arias (`roarias@itba.edu.ar`)
  - Federico Sofio Avogadro (`fsofio@itba.edu.ar`)
  - Alejandro S. Ghersin (`aghersin@itba.edu.ar`)
