# Cómo está armado el programa (Parte 3, Python)

## Hipótesis de trabajo

1. Las piezas (discos blancos de **50 mm de diámetro y 10 mm de alto**) están apoyadas sobre la plancha, **sin superponerse ni apilarse**. Al ser redondas no importa cómo estén giradas: la muñeca nunca gira.
2. Nada se mueve mientras el robot trabaja → alcanza con **una sola foto** al principio.
3. Los objetos extraños se reconocen por **color** y su altura se midió con regla:
   azul = mesa (Ø55 × 10 mm, se puede pasar por arriba), rojo = escalera (Ø45, de 10 u 80 mm de alto: **siempre se rodea**).
   Un objeto de color desconocido se trata como alto y se rodea.
4. La cámara mira desde arriba y está quieta (si se mueve, se recalibra).

## Archivos

| Archivo | Qué hace | Temas de la materia |
|---|---|---|
| `config.py` | Todos los números en un diccionario `CFG`. `lab_config.json` pisa lo medido en el laboratorio. | — |
| `calibracion.py` | Dos homografías: **foto → plancha** (9 clics en cruces de la grilla) y **plancha → robot** (4 puntos tocados con la ventosa). | homografía |
| `vision.py` | `detect_scene(foto)`: dónde está cada pieza (x, y) y cada objeto extraño (centro, radio, tipo, alto). | Otsu, morfología, blobs, momentos, Sobel, template matching, HSV |
| `planificador.py` | `plan_pick_place(...)`: lista de puntos de paso para llevar UNA pieza a la pila sin chocar. | trayectorias con puntos vía |
| `robot.py` | `DobotController`: habla con el Dobot por TCP/IP (`MovL`, `MovJ`, ventosa, sensor de vacío). | — |
| `dobot_pick_place.py` | Programa principal `correr()`: foto → visión → por cada pieza planificar y ejecutar. | — |
| `lab_gui.py` | Ventana con botones para calibrar y ejecutar en el laboratorio. | — |
| `control_manual.py` | Mover el robot escribiendo comandos (`pose`, `ir x y z`, `ventosa on`…). | — |
| `control_trayectoria.py` | Simulación del control de trayectoria (par calculado vs PD + gravedad), igual que `matlab/parte2_control.m`. | control no lineal (clase 10) |
| `escenas_prueba.py`, `test_sistema.py`, `gemelo_digital.py` | Pruebas sin robot: fotos sintéticas, pruebas automáticas y robot simulado 3D. | — |

```mermaid
flowchart LR
    CAM[Cámara] --> MAIN
    GUI[lab_gui.py] --> MAIN[dobot_pick_place.py<br/>correr]
    MAIN --> VIS[vision.py]
    MAIN --> PLA[planificador.py]
    MAIN --> ROB[robot.py]
    VIS --> CAL[calibracion.py]
    ROB --> E6[Dobot E6]
```

## Qué pasa cuando se toca EJECUTAR

```mermaid
flowchart TB
    A[Brazo a la postura 'park'<br/>fuera de la foto] --> B[UNA foto]
    B --> C[vision: piezas y objetos]
    C --> D[home]
    D --> E{¿quedan piezas?<br/>de la más cercana a la pila<br/>a la más lejana}
    E -- sí --> F[planificador: puntos de paso]
    F --> G[chequeo: límites y cinemática inversa]
    G --> H[ejecutar: subir, ir, bajar, ventosa, subir, ir, bajar, soltar]
    H --> E
    E -- no --> I[home]
```

## Visión, paso a paso (`detect_scene`)

1. **Vista desde arriba**: con la homografía foto → plancha se "endereza" la foto (4 px por mm).
2. **Máscara de blanco**: Otsu sobre el canal más oscuro de cada píxel (lo blanco tiene los tres canales altos) + apertura y cierre.
3. **Manchas** (contornos). Para cada una se compara su área con la de una pieza:
   - ≈ 1 pieza y redonda → centro por **momentos** (centroide). Si la mancha no es redonda (un vaso, un papel) es un objeto, no una pieza.
   - ≈ 2 o 3 piezas tocándose → **template matching** de un círculo sobre los bordes (Sobel): se encuentra una, se borra y se busca la siguiente. Al final se controla que los círculos encontrados cubran la mancha.
   - otra cosa → objeto extraño.
   - otra cosa → es un objeto, no una pieza.
4. **Paralaje**: la cara de arriba de la pieza está 10 mm más cerca de la cámara; se corrige el centro con semejanza de triángulos (altura de la cámara medida: 596 mm).
5. **Objetos extraños**: diferencia con la foto de la mesa vacía (Otsu). Cada objeto se encierra en un círculo y se clasifica por el tono (H de HSV): cada píxel con color vota por un tipo.
6. Todo se pasa de mm de plancha a mm del robot con la homografía plancha → robot.

## Planificación de una pieza (`plan_pick_place`)

1. **Camino en planta** (puntos 2 y 3) y después **altura de traslado**: lo justo para que la pieza agarrada pase 1 cm por arriba de otra pieza, de la pila y de los objetos bajos que quedan **debajo de ese camino** (máximo `z_safe` = 180 mm). Si el camino no pasa por encima de la mesa, va bajo.
2. **Objetos que se rodean** (la escalera y los de color desconocido): cada uno es un círculo prohibido = radio del objeto + radio de la pieza (25 mm, la pieza cuelga alrededor de la ventosa) + 20 mm de margen. La base del robot también es un círculo prohibido.
3. **Camino en planta**: si la recta de A a B corta un círculo, se agrega un punto vía al costado del círculo (a 1,15 radios del centro) y se repite con cada tramo. Si la pieza está pegada a un objeto, primero se sale en línea recta alejándose del centro.
4. Lista final: subir → vías → sobre la pieza → tomar → vías → sobre la pila → soltar.
5. Todos los movimientos son `MovL` (líneas rectas en el espacio cartesiano); el controlador del Dobot genera el perfil de velocidad de cada tramo.

## Control de trayectoria (Parte 2)

`matlab/parte2_control.m` (y su copia `python/control_trayectoria.py`) simulan el robot con su dinámica
(masas e inercias del URDF) siguiendo una trayectoria quíntica:

- **Par calculado** (clase 10): τ = M(q)(q̈d + Kv·ė + Kp·e) + C(q, q̇)q̇ + G(q).
- **PD + gravedad**: τ = Kp·e + Kv·ė + G(q).
- Ganancias críticamente amortiguadas: Kp = ωn², Kv = 2ωn con ωn = 30 rad/s.
- La "planta" tiene las masas ×1,2 y una pieza de 10 g que el modelo no conoce (error de modelo).

El Dobot real no permite cambiar su controlador interno: el programa Python le manda puntos y él hace el control.
