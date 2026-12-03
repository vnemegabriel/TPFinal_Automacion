"""
config.py — Parametros configurables para el sistema de Pick & Place
con Dobot Magician E6 y vision por computadora (TP Final - Robotica).

Todos los parametros fisicos, de red, de calibracion, de vision y de
seguridad se centralizan aqui para facilitar el ajuste rapido en el laboratorio.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# =============================================================================
# 1. RUTAS DEL PROYECTO
# =============================================================================
BASE_DIR = Path(__file__).resolve().parent
CALIBRATION_FILE = BASE_DIR / "calibration.json"
DEFAULT_DEBUG_IMAGE = BASE_DIR / "debug_detection.png"

# =============================================================================
# 2. RED Y CONEXION DOBOT MAGICIAN E6
# =============================================================================
ROBOT_IP = "192.168.5.1"
ROBOT_PORT = 29999  # Puerto Dashboard TCP/IP (Dobot V4 / Magician E6)

# Velocidades globales (1..100 %) — mantener bajas en las primeras pruebas
SPEED_FACTOR = 20           # Velocidad de traslado seguro
APPROACH_SPEED_FACTOR = 10  # Velocidad reducida para descenso vertical pick/place

# =============================================================================
# 3. CINEMATICA, POSTURAS Y LIMITES DE SEGURIDAD (mm, grados)
# =============================================================================
# Postura articular Home segura (J1..J6 en grados)
Q_HOME: Tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# Orientacion fija del efector final apuntando verticalmente hacia la mesa
# Convencion Dobot Magician E6: Euler XYZ fijo (rx, ry, rz) en grados.
# Coincide con Ejemplo1_MovJ_asg.py: pose={250,0,200,180,0,0}
TOOL_RX_DEG = 180.0
TOOL_RY_DEG = 0.0
TOOL_RZ_DEG = 0.0

# Si es True, rota rz segun la orientacion detectada del cubo para alinearlo al apilar
ALIGN_BLOCK_YAW = False

# Alturas de referencia en el sistema base del robot (mm)
# IMPORTANTE: Medir Z_TABLE en el laboratorio llevando suavemente la punta de la
# ventosa hasta rozar la superficie de la plancha de corte.
Z_TABLE = 0.0                # Altura de la superficie de la plancha de corte (mm)
SUCTION_CUP_OFFSET_Z = 0.0   # Offset adicional en Z si no se configuro Tool frame (mm)
Z_PICK_CLEARANCE = 0.0       # Ajuste fino al tomar el cubo (ej. -1.0 mm para sellar vacio)
Z_PLACE_CLEARANCE = 2.0      # Holgura de liberacion al apoyar sobre la pila (mm)
Z_APPROACH_OFFSET = 40.0     # Altura de aproximacion vertical previa al contacto (mm)
Z_SAFE = 140.0               # Altura segura de transito libre de colisiones (mm)

# Limites seguros del espacio de trabajo del Magician E6 (alcance nominal ~450 mm)
WORKSPACE_LIMITS: Dict[str, float] = {
    "x_min": 100.0,
    "x_max": 380.0,
    "y_min": -220.0,
    "y_max": 220.0,
    "z_min": 5.0,
    "z_max": 300.0,
    "r_min": 100.0,   # Radio minimo en plano XY para evitar colision con la base
    "r_max": 420.0,   # Radio maximo en plano XY dentro del alcance seguro
}

# =============================================================================
# 4. GEOMETRIA DE LA TAREA (BLOQUES, PLANCHA DE CORTE Y ZONA OBJETIVO)
# =============================================================================
BLOCK_SIZE_MM = 20.0          # Cubos de 2x2x2 cm (20x20x20 mm)
NUM_BLOCKS = 3                # Cantidad de bloques a apilar
TARGET_SQUARE_SIZE_MM = 40.0  # Cuadrado objetivo de 4x4 cm (40x40 mm)

# Dimensiones del rectangulo de referencia medido sobre la plancha de corte (mm).
# Orden de los 4 puntos de calibracion en coordenadas locales de la plancha:
#   P0: esquina inferior-izquierda (0, 0)
#   P1: esquina inferior-derecha   (MAT_WIDTH_MM, 0)
#   P2: esquina superior-derecha   (MAT_WIDTH_MM, MAT_HEIGHT_MM)
#   P3: esquina superior-izquierda (0, MAT_HEIGHT_MM)
MAT_WIDTH_MM = 200.0
MAT_HEIGHT_MM = 200.0

MAT_REF_POINTS_MM: List[Tuple[float, float]] = [
    (0.0, 0.0),
    (MAT_WIDTH_MM, 0.0),
    (MAT_WIDTH_MM, MAT_HEIGHT_MM),
    (0.0, MAT_HEIGHT_MM),
]

# Transformacion rigida 2D desde el marco de la plancha (x_mat, y_mat)
# al marco base del robot (x_robot, y_robot):
#   x_robot = origin_x + x_mat * cos(theta) - y_mat * sin(theta)
#   y_robot = origin_y + x_mat * sin(theta) + y_mat * cos(theta)
# Por defecto la plancha se ubica frente al robot en X in [150, 350], Y in [-100, 100].
MAT_ORIGIN_IN_ROBOT_XY: Tuple[float, float] = (150.0, -100.0)
MAT_ROTATION_DEG: float = 0.0

# Esquina de la plancha donde se encuentra el cuadrado objetivo de 40x40 mm:
# Opciones: "bottom_left", "bottom_right", "top_right", "top_left"
TARGET_CORNER = "top_right"
TARGET_MARGIN_MM = 10.0  # Margen desde los bordes del rectangulo de referencia

# Si se desea fijar el centro objetivo directamente en coordenadas del robot (mm),
# asignar una tupla (x_mm, y_mm); si es None, se calcula automaticamente desde
# TARGET_CORNER y la transformacion de la plancha.
TARGET_CENTER_OVERRIDE_ROBOT_XY: Optional[Tuple[float, float]] = None

# =============================================================================
# 5. CONFIGURACION DEL GRIPPER DE VACIO (VENTOSA)
# =============================================================================
# Modo de accionamiento del gripper (confirmar cableado en el laboratorio):
#   "tool_do"       -> Salida digital de herramienta ToolDO (usa DobotTCP.Sucker)
#   "controller_do" -> Salida digital del controlador DO (ej. robot.DO(1, 1))
GRIPPER_MODE = "tool_do"
GRIPPER_DO_INDEX = 1          # Indice de salida digital (1..2 en ToolDO, 1..16 en DO)
GRIPPER_DI_INDEX = 1          # Indice de entrada digital de sensor de vacio (si existe)
GRIPPER_USE_FEEDBACK = False  # True solo si el sensor DI de vacio esta conectado

VACUUM_SETTLE_TIME_S = 0.6    # Tiempo de espera para estabilizar el vacio al tomar
RELEASE_SETTLE_TIME_S = 0.5   # Tiempo de espera tras cortar vacio al soltar

# =============================================================================
# 6. CAMARA Y VISION POR COMPUTADORA (MODULAR / AJUSTABLE EN LABORATORIO)
# =============================================================================
CAMERA_INDEX = 2              # Coincide con TestOpenCV.py; ajustable por CLI
CAMERA_WARMUP_FRAMES = 10     # Frames de descarte para estabilizar autoexposicion

# Resolucion de la vista ortorrectificada (top-down) de la plancha de corte
WARP_PX_PER_MM = 4.0          # 4 px/mm -> cubo 20x20 mm = 80x80 px (6400 px^2)

# Metodo de segmentacion activo (apariencia de los cubos "a definir"):
#   "adaptive_contour" -> Contraste contra la plancha (Lab + umbral adaptativo/Otsu)
#   "background_diff"  -> Diferencia contra foto de referencia de la plancha vacia
#   "hsv_color"        -> Segmentacion por rango de color HSV
VISION_METHOD = "adaptive_contour"

# Filtros geometricos en unidades metricas (mm / mm^2)
BLOCK_AREA_MM2 = BLOCK_SIZE_MM * BLOCK_SIZE_MM  # 400 mm^2
AREA_TOLERANCE_RATIO = 0.45    # Acepta [220, 580] mm^2
SIDE_TOLERANCE_RATIO = 0.40    # Acepta lados entre 12 y 28 mm
MIN_SQUARENESS = 0.65          # min(w, h) / max(w, h) >= 0.65
MIN_EXTENT = 0.60              # area_contorno / area_rectangulo_minimo >= 0.60
MIN_CENTER_SEPARATION_MM = 16.0  # Distancia minima entre centroides de dos bloques

# Parametros para "adaptive_contour"
ADAPTIVE_LAB_DELTA_MIN = 18.0  # Diferencia minima de color Lab respecto al fondo de la plancha
ADAPTIVE_BLOCK_SIZE = 31       # Tamano de ventana impar para umbral adaptativo
ADAPTIVE_C = 8                 # Constante C de cv2.adaptiveThreshold

# Parametros para "background_diff"
BG_DIFF_THRESHOLD = 28         # Umbral de diferencia de intensidad/color (0..255)

# Parametros para "hsv_color" (ajustar en laboratorio segun color final de los cubos)
HSV_LOWER: Tuple[int, int, int] = (0, 70, 60)
HSV_UPPER: Tuple[int, int, int] = (180, 255, 255)

# Tamano del kernel morfologico en mm para eliminar lineas de cuadricula de la plancha
MORPH_OPEN_MM = 3.0
MORPH_CLOSE_MM = 2.5

# Ignorar detecciones cuyo centro ya caiga dentro del cuadrado objetivo 40x40 mm
EXCLUDE_TARGET_ZONE = True


# =============================================================================
# 7. FUNCIONES AUXILIARES DE GEOMETRIA
# =============================================================================
def mat_to_robot_xy(
    x_mat: float,
    y_mat: float,
    origin_xy: Tuple[float, float] = MAT_ORIGIN_IN_ROBOT_XY,
    rotation_deg: float = MAT_ROTATION_DEG,
) -> Tuple[float, float]:
    """Convierte un punto (x_mat, y_mat) en mm de la plancha al marco base del robot."""
    rad = math.radians(rotation_deg)
    c, s = math.cos(rad), math.sin(rad)
    ox, oy = origin_xy
    x_robot = ox + x_mat * c - y_mat * s
    y_robot = oy + x_mat * s + y_mat * c
    return (x_robot, y_robot)


def get_mat_ref_points_robot(
    mat_points_mm: List[Tuple[float, float]] = MAT_REF_POINTS_MM,
    origin_xy: Tuple[float, float] = MAT_ORIGIN_IN_ROBOT_XY,
    rotation_deg: float = MAT_ROTATION_DEG,
) -> List[Tuple[float, float]]:
    """Devuelve los 4 puntos de referencia de la plancha en coordenadas del robot (mm)."""
    return [mat_to_robot_xy(x, y, origin_xy, rotation_deg) for (x, y) in mat_points_mm]


def get_target_center_mat_xy(
    corner: str = TARGET_CORNER,
    margin_mm: float = TARGET_MARGIN_MM,
    square_size_mm: float = TARGET_SQUARE_SIZE_MM,
    mat_width_mm: float = MAT_WIDTH_MM,
    mat_height_mm: float = MAT_HEIGHT_MM,
) -> Tuple[float, float]:
    """Calcula el centro (x_mat, y_mat) del cuadrado objetivo 40x40 mm en la plancha."""
    half = square_size_mm / 2.0
    if corner == "bottom_left":
        return (margin_mm + half, margin_mm + half)
    if corner == "bottom_right":
        return (mat_width_mm - margin_mm - half, margin_mm + half)
    if corner == "top_right":
        return (mat_width_mm - margin_mm - half, mat_height_mm - margin_mm - half)
    if corner == "top_left":
        return (margin_mm + half, mat_height_mm - margin_mm - half)
    raise ValueError(
        f"TARGET_CORNER invalido: '{corner}'. "
        "Opciones validas: 'bottom_left', 'bottom_right', 'top_right', 'top_left'."
    )


def get_target_center_robot_xy(
    origin_xy: Tuple[float, float] = MAT_ORIGIN_IN_ROBOT_XY,
    rotation_deg: float = MAT_ROTATION_DEG,
) -> Tuple[float, float]:
    """Devuelve el centro del cuadrado objetivo 40x40 mm en coordenadas del robot (mm)."""
    if TARGET_CENTER_OVERRIDE_ROBOT_XY is not None:
        return TARGET_CENTER_OVERRIDE_ROBOT_XY
    tx_mat, ty_mat = get_target_center_mat_xy()
    return mat_to_robot_xy(tx_mat, ty_mat, origin_xy, rotation_deg)
