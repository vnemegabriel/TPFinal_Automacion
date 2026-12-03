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
| **Tool** | `L_tool = 65.0` | — | — | — | Ventosa eléctrica ES01 (nominal) |

### MATLAB — Partes 1 y 2 (`TP Final/matlab/`, 3 archivos)
1. `dobot_e6.m`: modelo `SerialLink` (RTB v10.4) con parámetros DH del URDF, carga opcional de `me6_robot.urdf`, posición de reposo `q_home` y límites seguros.
2. `parte1_caracterizacion.m`: verificación FK vs. URDF oficial, FK→IK, espacio de trabajo 3D + zona segura y **modelo simbólico** de sensibilidad a errores de medida (`figuras/parte1_*.png`).
3. `parte2_trayectorias.m`: control de trayectorias con evasión de obstáculos y simulación completa de apilado de los 3 cubos `2×2×2 cm` en la esquina `4×4 cm` (`figuras/parte2_*.png`).

### Python — Parte 3, Gemelo Digital y Robot Real (`TP Final/python/`, 3 archivos)
1. `vision.py`: calibración interactiva por homografía (4 esquinas de la mesa) + detección modular de cubos `20×20 mm` (`adaptive_contour`, `background_diff`, `hsv_color`) + generador sintético offline.
2. `dobot_pick_place.py`: configuración central `CFG`, controlador seguro sobre `DobotTCP` (`Connect()`, `--ip`, `--port`, `--calib`), verificador `--check-dh` contra `PositiveKin` y CLI completo.
3. `gemelo_digital.py`: gemelo digital del Dobot Magician E6 basado en el URDF oficial + servidor TCP Dobot V4 en `127.0.0.1:29999`, física de ventosa/apilado y cámara cenital virtual (`virtual_cam.png`, `virtual_calibration.json`), para probar el 100% del flujo `DobotTCP` antes de ir al lab.

---

## 3. Antes de enchufar el Dobot (Verificación Offline y Gemelo Digital)

```powershell
# MATLAB: correr Partes 1 y 2 completas (genera 4 figuras en TP Final\matlab\figuras\)
matlab -batch "addpath('TP Final/matlab'); parte1_caracterizacion; parte2_trayectorias;"

# Python: probar visión (escena sintética) + apilado simulado (MockDobot)
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --dry-run

# Gemelo Digital (Terminal 1): levantar servidor TCP 127.0.0.1:29999 + visor 3D + cámara virtual
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\gemelo_digital.py"

# Gemelo Digital (Terminal 2): ejecutar el MISMO código DobotTCP real contra el gemelo
& "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --live --ip 127.0.0.1 --image "TP Final\python\virtual_cam.png" --calib "TP Final\python\virtual_calibration.json" --auto
```

---

## 4. En el laboratorio (apenas conecten el Dobot Magician E6)

1. **Red y modo TCP/IP**: Conectar Ethernet (PC en `192.168.5.10/24`, Dobot en `192.168.5.1:29999`) y poner el robot en modo TCP/IP.
2. **Confirmar cinemática sin mover el brazo**:
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --check-dh
   ```
3. **Ajustar geometría real en `CFG`** (`TP Final/python/dobot_pick_place.py`):
   - `camera_index`: índice de la webcam (chequear con `TP Final/TCP-IP-CR-Python-V4/TestOpenCV.py`).
   - `mat_size_mm`, `mat_origin_robot_mm`, `target_center_mat_mm` y `z_table_mm`: medidos en la mesa real del lab.
   - `gripper_mode`: `"tool_do"` (ventosa ES01 en muñeca) o `"controller_do"` (bomba en base `DO(1)`).
4. **Calibrar cámara sobre las 4 esquinas de la mesa** (repetir en 10 s si la cámara se mueve entre testeos):
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --calibrate
   ```
5. **Ejecutar en vivo a baja velocidad (con confirmación interactiva)**:
   ```powershell
   & "TP Final\.venv\Scripts\python.exe" "TP Final\python\dobot_pick_place.py" --live --speed 15
   ```
   - Si los cubos tienen bajo contraste, usar `--method background_diff --bg-image mesa_vacia.jpg` o `--method hsv_color` ajustando `hsv_lower`/`hsv_upper` en `CFG`.

---

## 5. Entrega y Presentación Oral (PPT)
- Enviar PPT + carpetas `TP Final/matlab/`, `TP Final/python/` y `TP Final/urdf/` antes de exponer a:
  - Rodolfo Arias (`roarias@itba.edu.ar`)
  - Federico Sofio Avogadro (`fsofio@itba.edu.ar`)
  - Alejandro S. Ghersin (`aghersin@itba.edu.ar`)
