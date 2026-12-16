# TP Final 22.90 Automación Industrial (ITBA) — Pick & place con Dobot Magician E6

Contexto para seguir trabajando con Claude Code. Todo en español. La alumna es Ivna; es nueva usando
la terminal y Python: explicar paso a paso, comandos completos para copiar y pegar, y qué debería ver.
**El código tiene que ser simple** (funciones cortas, nada de arquitectura rebuscada) y usar lo visto
en clase: en el oral preguntan qué hace cada parte. Si Ivna escribe "SIMPLIFICA" en mayúscula, simplificar.

## Consigna (resumen)
3 piezas sobre la plancha, cámara cenital, apilarlas en una zona objetivo sin colisiones.
- Parte 1: DH, modelo, límites seguros, espacio de trabajo (MATLAB).
- Parte 2: trayectorias y control evitando colisiones (MATLAB).
- Parte 3: visión + comunicación con el robot + apilado sin colisiones (Python).

## Hipótesis de trabajo
- Piezas: discos blancos impresos de **Ø50 × 10 mm** (`TP Final/modelos 3D`), sin superponerse ni apilarse. Redondas → la muñeca no gira.
- Escena quieta → **una sola foto** al principio; el robot no vuelve al reposo entre piezas.
- Objetos extraños por color: azul = mesa Ø55 × 10 (se pasa por arriba con 1 cm de margen),
  rojo = escalera Ø45 × 10 u 80 (`rodear: True`, siempre se rodea), color desconocido = se rodea.
  Zona prohibida = radio objeto + radio pieza + 20 mm.

## Hardware (ya funciona)
- Robot `192.168.5.1:29999`, PC `192.168.5.10/24`. DobotStudio en **TCP/IP** y después cerrada.
- Entorno `TP Final\.venv` (numpy, opencv-python, DobotTCP 1.2.0). Cámara USB índice 1.
- Área de trabajo: regla de abajo 0–35 cm, regla del costado 10–30 cm (350 × 200 mm).
  Coordenadas de plancha en mm con origen en (abajo 0, costado 10).
- Medido: z mesa 74,61 mm; cámara a 596 mm, nadir en (285, 78) mm de plancha; calibración de cámara error máx 0,2 mm;
  ajuste plancha→robot con 4 puntos, errores ≤ 1,45 mm (todo en `lab_config.json`).

## Archivos (TP Final/python) — detalle en `TP Final/docs/ARQUITECTURA.md`
| Archivo | Rol |
|---|---|
| `config.py` | `CFG` con todos los números; `cargar_config()` pisa con `lab_config.json`; `cfg_simulacion()` para el gemelo |
| `calibracion.py` | homografías foto→plancha (9 clics) y plancha→robot (`ajuste_plancha_robot`, 4 puntos) |
| `vision.py` | `detect_scene()`: Otsu + morfología, momentos (1 disco, chequea que sea redondo) o template matching de un círculo sobre Sobel (discos tocándose); color por votos HSV, paralaje, objetos por resta de fondo + color HSV |
| `planificador.py` | `plan_pick_place()`: altura de traslado mínima + puntos vía que rodean círculos prohibidos (recursivo, sin grafos) |
| `robot.py` | `DobotController`: MovL/MovJ, ventosa ToolDO(1), sensor ToolDI(1) |
| `dobot_pick_place.py` | `correr()`: park → foto → visión → home → por pieza: planificar, validar, ejecutar → home |
| `lab_gui.py` | ventana del laboratorio: Fijar Z mesa, puntos plancha→robot, calibrar cámara, foto mesa vacía, probar visión, ejecutar |
| `control_manual.py` | mover el robot por comandos (`ayuda`) |
| `control_trayectoria.py` | = `matlab/parte2_control.m`: par calculado vs PD+gravedad (Kp=ωn², Kv=2ωn, ωn=30, planta masas ×1,2 + pieza 10 g) |
| `escenas_prueba.py`, `test_sistema.py`, `gemelo_digital.py` | pruebas sin robot |

## Verificación sin robot (última corrida)
`test_sistema.py` 11/11 · `escenas_prueba.py` 7/7 (error ≤ 2 mm, incluye objeto blanco no redondo) · `gemelo_digital.py --self-test` PASS ·
`dobot_pick_place.py --dry-run --escena mesa_y_escalera` pila 3, 0 choques.

## Pendiente en el robot real
- La ventosa no toma exactamente en el centro: medir para qué lado y cuánto (¿copa excéntrica o ajuste plancha→robot?).
- Volver a probar escalera + mesa con el planificador nuevo.

## Git
Repo `vnemegabriel/tpfinal_automacion`. Cambios copiados a mano a la carpeta local, sin commit.
No hacer commit ni push sin que Ivna lo pida; si lo pide, crear una rama (`mejoras-vision-control`).

## Seguridad
10 % de velocidad al probar, mano en la parada de emergencia. Apagar con el botón de la base.
Si el programa se cuelga: tachito de la terminal en VS Code.
