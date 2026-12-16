# Guía paso a paso — TP Final Dobot Magician E6 (22.90 Automación Industrial)

## 1. Qué hace
Una cámara mira la plancha desde arriba. El programa saca **una foto**, encuentra las piezas
(discos blancos de 50 mm de diámetro y 10 mm de alto, `modelos 3D/`) y los objetos extraños, y el Dobot apila las piezas
una por una en la zona objetivo sin chocar nada.

Hipótesis de trabajo (la consigna no las contradice): las piezas no están superpuestas ni apiladas
y nada se mueve mientras el robot trabaja. Detalle de cada archivo y de cada paso en
[`docs/ARQUITECTURA.md`](docs/ARQUITECTURA.md).

El E6 es un robot de **6 ejes** (la consigna dice 5) con ventosa. Los parámetros DH salen del URDF oficial:

| Eje | d (mm) | a (mm) | α (rad) | offset (rad) |
|---|---:|---:|---:|---:|
| J1 | 166.80 | 0 | +π/2 | −π/2 |
| J2 | 0 | 189.06 | 0 | +π/2 |
| J3 | 0 | 160.00 | 0 | 0 |
| J4 | 86.00 | 0 | +π/2 | +π/2 |
| J5 | 101.00 | 0 | −π/2 | 0 |
| J6 | 47.00 | 0 | 0 | 0 |

## 2. MATLAB (Partes 1 y 2) — `TP Final/matlab/`
- `parte1_caracterizacion.m`: cinemática directa/inversa y espacio de trabajo.
- `parte2_trayectorias.m`: trayectorias `jtraj`/`ctraj` y apilado simulado.
- `parte2_control.m`: control de trayectoria por **par calculado** vs **PD + gravedad** (clase 10), con un robot "real" de masas ×1,2.

## 3. En el laboratorio (todo desde `lab_gui.py`)

```powershell
cd "TP Final\python"
..\.venv\Scripts\activate
python lab_gui.py
```

1. **Conexión**: robot prendido, DobotStudio en modo TCP/IP y **cerrada**, cable Ethernet, PC en 192.168.5.10.
2. **Altura de la mesa**: con el brazo en modo arrastre, apoyar la ventosa en la plancha → **Fijar Z mesa**.
3. **Plancha → robot**: apoyar la ventosa en un cruce de la grilla, escribir lo que dicen las reglas
   en cm (abajo, costado; ej. `5,15`) → **Agregar punto**. Repetir en 4 cruces bien repartidos
   → **Calcular ajuste** (cada error < 1,5 mm) → **Guardar**.
4. **Cámara** (solo si se movió): plancha vacía → **Calibrar cámara** (9 clics en los cruces que indica) → **Foto mesa vacía**.
5. Poner piezas y objetos → **Probar visión** (no mueve el robot; abre `debug_live.png`).
6. **EJECUTAR** (empezar a 10 % de velocidad, con la parada de emergencia a mano).

Para mover el robot a mano con comandos: `python control_manual.py` (escribir `ayuda`).

## 4. Pruebas sin robot

```powershell
python test_sistema.py                 # pruebas automáticas (calibración, planificador, corridas simuladas)
python escenas_prueba.py               # visión sobre fotos sintéticas
python dobot_pick_place.py --dry-run --escena mesa_y_escalera  # programa completo con un mundo simulado
python gemelo_digital.py --self-test   # robot 3D simulado, 10 escenas al azar
```

## 5. Marco teórico usado
- **Visión**: homografía, Otsu, morfología, blobs, momentos (centroide), Sobel, template matching, color HSV, resta de fondo.
- **Trayectorias**: puntos vía y movimientos lineales (`MovL`); polinomios quínticos en la simulación de MATLAB.
- **Control**: par calculado τ = M(q)(q̈d + Kv·ė + Kp·e) + C + G y PD + gravedad, con Kp = ωn², Kv = 2ωn (críticamente amortiguado). Estabilidad del PD + gravedad por Lyapunov (Craig ej. 10.6).
- **Contacto**: la copa de silicona de la ventosa absorbe ~1 mm en z (compliancia pasiva), sin sensor de fuerza.

## 6. Entrega
PPT + carpetas `matlab/`, `python/` y `urdf/` a Rodolfo Arias (roarias@itba.edu.ar),
Federico Sofio Avogadro (fsofio@itba.edu.ar) y Alejandro S. Ghersin (aghersin@itba.edu.ar).
