"""Configuracion: todos los numeros del sistema en un solo lugar.

lab_gui.py guarda lo que se mide en el laboratorio (altura de la mesa, calibracion plancha -> robot)
en lab_config.json, que pisa estos valores al arrancar (ver `cargar_config`).

Hipotesis de trabajo: las piezas estan apoyadas sobre la plancha, sin superponerse ni apilarse,
y nada se mueve mientras el robot trabaja. Por eso alcanza con UNA foto al principio.
"""
from __future__ import annotations

import json
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent

CFG: dict = {
    # --- Conexion con el robot ---
    "robot_ip": "192.168.5.1",
    "robot_port": 29999,
    "speed_factor": 10,              # % de velocidad

    # --- Posturas fijas (grados de J1..J6) ---
    "q_home_deg": [90, -25, -85, 20, 90, 0],                # Reposo
    "q_park_deg": [8.0, -31.6, -145.0, 96.1, 90.0, 13.5],   # Brazo fuera de la foto

    # --- Ventosa ---
    "tool_rpy_deg": [180.0, 0.0, 0.0],   # Ventosa vertical hacia abajo
    "gripper_mode": "tool_do",           # Ventosa conectada a la salida de la muneca (ToolDO)
    "vacuum_do": 1,
    "vacuum_di": 1,                      # Sensor de vacio: ToolDI(1) = 1 cuando la ventosa agarro algo
    "use_vacuum_sensor": True,
    "vacuum_delay_s": 0.45,
    "probe_step_mm": 4.5,                # Paso de la bajada buscando la pieza con el sensor
    "max_pick_retries": 3,
    "retry_offsets_mm": [(0.0, 0.0), (0.0, 0.0), (2.0, 0.0), (-2.0, 0.0)],

    # --- Camara ---
    "camera_index": 1,
    # Posicion de la camara (para corregir que la cara de arriba de la pieza esta mas cerca de la
    # camara que la plancha). Medidos en el lab: altura sobre la plancha y punto justo debajo de la
    # camara, en mm de la plancha. None = no corregir.
    "camara_altura_mm": 596.0,
    "camara_nadir_mat_mm": (285.0, 78.0),

    # --- Plancha: area de trabajo de 50 x 30 cm (regla de abajo 0 a 50, regla del costado 10 a 40) ---
    # x = regla de abajo, y = regla del costado, origen en (regla abajo 0, regla costado 10).
    # Parte del area queda fuera del alcance del robot: esas piezas se descartan (ver validar_plan).
    "mat_size_mm": (500.0, 300.0),
    "regla_offset_mm": (0.0, 100.0),     # lectura de las reglas (mm) en el origen del area
    "border_margin_mm": 6.0,             # borde del area que no se mira
    # cruces para calibrar la camara (9 clics): regla de abajo 0, 25, 50 y regla del costado 10, 25, 40
    "calib_pts_mm": [(x, y) for y in (0.0, 150.0, 300.0) for x in (0.0, 250.0, 500.0)],
    "max_reproj_err_mm": 0.6,
    "H_plancha_robot": None,             # homografia plancha -> robot (la calcula lab_gui con 4 puntos)
    "mat_to_robot_fit": None,            # (formato anterior, se sigue aceptando)
    "max_fit_residual_mm": 1.5,

    # --- Piezas: discos blancos de 50 mm de diametro y 10 mm de alto (modelos 3D/bloque_50x10mm_blanco.stl) ---
    # Al ser redondas, no importa como esten giradas: la muneca nunca gira.
    "pieza_diametro_mm": 50.0,
    "block_mm": 10.0,                # alto

    # --- Vision ---
    "min_white_level": 120,          # umbral minimo para "blanco" (Otsu no puede dar menos)
    "min_obstacle_area_mm2": 150.0,  # manchas mas chicas se ignoran (ruido)
    "mat_color_dist": 45.0,
    "umbral_objetos": 35,            # cuanto tiene que cambiar un pixel respecto de la mesa vacia para ser objeto          # sin foto de la mesa vacia: distancia de color a la plancha para ser "objeto"

    # --- Zona objetivo (donde se apila) ---
    "target_size_mm": (60.0, 60.0),
    "target_center_mat_mm": (30.0, 30.0),    # esquina de arriba a la izquierda (la unica a la que llega el robot)

    # --- Alturas (z del robot, mm) ---
    "z_table_mm": 73.2,              # ventosa apoyada en la plancha (lab_gui: "Fijar Z mesa")
    "z_pick_offset_mm": 1.0,         # la copa se aprieta 1 mm al tomar
    "z_place_clearance_mm": 2.0,     # la pieza se suelta 2 mm arriba de la anterior
    "z_safe_mm": 180.0,              # altura maxima de traslado y de las posturas fijas
    "margen_altura_mm": 10.0,        # espacio libre por debajo de la pieza agarrada durante el traslado

    # --- Limites seguros (Parte 1) ---
    "r_min_mm": 80.0,
    "r_pick_min_mm": 205.0,          # mas cerca de la base no llega con la ventosa vertical
    "r_max_mm": 470.0,
    "z_min_mm": 75.0,

    # --- Objetos extranos ---
    # Zona prohibida alrededor de un objeto que se rodea = radio del objeto + radio de la pieza + este margen
    # (la ventosa va en el centro de la pieza, asi que el borde de la pieza queda a `margen` del objeto).
    "margen_objetos_mm": 20.0,
    # La camara no ve alturas: cada tipo de objeto se reconoce por su COLOR (tono H de HSV, 0-180).
    # Hipotesis: la mesa (azul) se puede sobrevolar; la escalera (roja) siempre se rodea, mida lo que mida.
    # Un objeto de color desconocido tambien se rodea.
    "tipos_objeto": [
        {"nombre": "mesa (azul)", "tono": [[90, 130]], "alto_mm": 50.0, "rodear": False},  # mide 10; se declara 50 para que se note que la sobrevuela
        {"nombre": "escalera (roja)", "tono": [[0, 12], [150, 180]], "alto_mm": 80.0, "rodear": True},
    ],
    "min_saturacion_color": 70,      # por debajo, el pixel no tiene color (blanco, gris, negro)

    # Parametros DH del URDF (mm), para --check-dh
    "urdf_dh_mm": {"d1": 166.8, "a2": 189.06, "a3": 160.0, "d4": 86.0, "d5": 101.0, "d6": 47.0},
}


def cfg_simulacion(base: dict | None = None) -> dict:
    """Celda del gemelo digital (discos de 20 mm de diametro y 20 mm de alto)."""
    cfg = dict(CFG if base is None else base)
    cfg.update({
        "mat_size_mm": (200.0, 260.0),
        "regla_offset_mm": (0.0, 0.0),
        "calib_pts_mm": [(x, y) for y in (0.0, 130.0, 260.0) for x in (0.0, 100.0, 200.0)],
        "H_plancha_robot": [[1.0, 0.0, 150.0], [0.0, 1.0, -130.0], [0.0, 0.0, 1.0]],
        "z_table_mm": 0.0,
        "z_safe_mm": 130.0,
        "r_max_mm": 440.0,
        "z_min_mm": 5.0,
        "block_mm": 20.0,
        "pieza_diametro_mm": 20.0,
        "target_size_mm": (40.0, 40.0),
        "target_center_mat_mm": (175.0, 25.0),
        "use_vacuum_sensor": False,
        "camara_altura_mm": None,       # el gemelo saca la foto perfectamente desde arriba
        "margen_objetos_mm": 10.0,
    })
    return cfg


def cargar_config(path: Path | None = None, base: dict | None = None) -> dict:
    """CFG con lo guardado en lab_config.json encima."""
    cfg = dict(CFG if base is None else base)
    path = Path(path) if path is not None else BASE_DIR / "lab_config.json"
    if path.exists():
        try:
            guardado = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            print(f"[Aviso] No se pudo leer {path}; se usan los valores por defecto.")
            guardado = {}
        for k, v in guardado.items():
            if k in cfg:
                cfg[k] = tuple(v) if isinstance(cfg[k], tuple) and isinstance(v, list) else v
    return cfg
