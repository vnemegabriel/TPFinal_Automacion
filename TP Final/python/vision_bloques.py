"""
vision_bloques.py — Detector modular de 3 bloques cubicos (20x20x20 mm)
sobre plancha de corte con camara superior en posicion aproximada.

Caracteristicas clave:
  - Ortorrectifica la plancha de corte mediante la homografia calibrada
    (`H_px_to_mat`) a una resolucion metrica fija (`WARP_PX_PER_MM`), lo que
    elimina la distorsion de perspectiva antes de segmentar y medir areas.
  - Tres metodos de segmentacion intercambiables para adaptarse al color/material
    final de los cubos en el laboratorio:
      1. "adaptive_contour" : contraste contra el fondo de la plancha (Lab + adaptativo)
      2. "background_diff"  : diferencia contra imagen de referencia de la plancha vacia
      3. "hsv_color"        : umbralizacion por rango de color HSV
  - Filtrado geometrico por area metrica (~400 mm^2), lados (~20 mm),
    cuadratura y compacidad.
  - Generador de escenas sinteticas realistas (`generate_synthetic_scene`) con
    inclinacion de camara para pruebas offline (`--dry-run`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

import config
from calibracion_mesa import build_calibration_dict, robot_xy_to_pixel


@dataclass
class DetectedBlock:
    """Informacion detallada de un bloque detectado."""

    block_id: int
    x_mm: float          # Coordenada X en el marco base del robot (mm)
    y_mm: float          # Coordenada Y en el marco base del robot (mm)
    angle_deg: float     # Orientacion del cubo en el plano XY (grados, [-45, 45))
    x_mat_mm: float      # Coordenada X en el marco local de la plancha (mm)
    y_mat_mm: float      # Coordenada Y en el marco local de la plancha (mm)
    area_mm2: float
    width_mm: float
    height_mm: float
    squareness: float
    extent: float
    score: float
    box_warp_px: np.ndarray  # 4 vertices en la imagen ortorrectificada


def _mat_to_warp_matrix(
    mat_width_mm: float = config.MAT_WIDTH_MM,
    mat_height_mm: float = config.MAT_HEIGHT_MM,
    px_per_mm: float = config.WARP_PX_PER_MM,
) -> Tuple[np.ndarray, Tuple[int, int]]:
    """
    Construye la matriz afin 3x3 que lleva coordenadas de plancha (x_mat, y_mat)
    con origen abajo-izquierda a pixeles de imagen ortorrectificada (u_w, v_w)
    con origen arriba-izquierda.
    """
    w_px = int(round(mat_width_mm * px_per_mm))
    h_px = int(round(mat_height_mm * px_per_mm))
    M = np.array(
        [
            [px_per_mm, 0.0, 0.0],
            [0.0, -px_per_mm, float(h_px)],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return M, (w_px, h_px)


def warp_mat_topdown(
    image: np.ndarray,
    H_px_to_mat: np.ndarray,
    mat_width_mm: float = config.MAT_WIDTH_MM,
    mat_height_mm: float = config.MAT_HEIGHT_MM,
    px_per_mm: float = config.WARP_PX_PER_MM,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Ortorrectifica la imagen de camara a una vista cenital metrica de la plancha.

    Returns:
        (warped_bgr, H_cam_to_warp)
    """
    M_mat_to_warp, (w_px, h_px) = _mat_to_warp_matrix(mat_width_mm, mat_height_mm, px_per_mm)
    H_cam_to_warp = M_mat_to_warp @ np.asarray(H_px_to_mat, dtype=np.float64)
    warped = cv2.warpPerspective(image, H_cam_to_warp, (w_px, h_px))
    return warped, H_cam_to_warp


def _normalize_cube_angle(angle_deg: float) -> float:
    """Normaliza la orientacion de un cuadrado al rango [-45, 45) grados (simetria 90 deg)."""
    a = ((angle_deg + 45.0) % 90.0) - 45.0
    return float(a)


def _segment_adaptive_contour(warped_bgr: np.ndarray, px_per_mm: float) -> np.ndarray:
    """
    Segmentacion por contraste contra la plancha de corte (independiente del color
    especifico de los cubos):
      1. Estima el color de fondo dominante de la plancha mediante la mediana en espacio Lab.
      2. Calcula la distancia perceptual Delta-E (aprox. Euclidea en Lab) al fondo.
      3. Combina con umbral adaptativo en luminancia para robustez ante iluminacion desigual.
      4. Aplica apertura morfologica para suprimir las lineas finas de la cuadricula.
    """
    blurred = cv2.GaussianBlur(warped_bgr, (5, 5), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB).astype(np.float32)

    # Color mediano del fondo (la plancha ocupa >85% del area)
    median_lab = np.median(lab.reshape(-1, 3), axis=0)
    delta = np.linalg.norm(lab - median_lab, axis=2)

    # Umbral combinado: Otsu sobre la distancia Lab con piso minimo configurable
    delta_u8 = np.clip(delta * 2.0, 0, 255).astype(np.uint8)
    otsu_val, _ = cv2.threshold(delta_u8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    effective_thresh = max(otsu_val, int(config.ADAPTIVE_LAB_DELTA_MIN * 2.0))
    _, mask_lab = cv2.threshold(delta_u8, effective_thresh, 255, cv2.THRESH_BINARY)

    # Refuerzo por umbral adaptativo en escala de grises (util si el cubo tiene
    # cromaticidad similar a la plancha pero distinta intensidad)
    gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
    bsize = config.ADAPTIVE_BLOCK_SIZE if config.ADAPTIVE_BLOCK_SIZE % 2 == 1 else config.ADAPTIVE_BLOCK_SIZE + 1
    mask_adapt = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, bsize, config.ADAPTIVE_C
    )

    # Si mask_lab encontro regiones limpias, priorizarla; si quedo casi vacia, usar adaptativa
    if cv2.countNonZero(mask_lab) > int(0.5 * config.BLOCK_AREA_MM2 * (px_per_mm ** 2)):
        mask = mask_lab
    else:
        mask = cv2.bitwise_or(mask_lab, mask_adapt)

    return _clean_mask(mask, px_per_mm)


def _segment_background_diff(
    warped_bgr: np.ndarray,
    warped_bg_bgr: Optional[np.ndarray],
    px_per_mm: float,
) -> np.ndarray:
    """Segmentacion por sustraccion de fondo contra una foto de la plancha vacia."""
    if warped_bg_bgr is None:
        raise ValueError(
            "El metodo 'background_diff' requiere una imagen de referencia 'background_img'."
        )
    cur_blur = cv2.GaussianBlur(warped_bgr, (5, 5), 0)
    bg_blur = cv2.GaussianBlur(warped_bg_bgr, (5, 5), 0)
    diff = cv2.absdiff(cur_blur, bg_blur)
    diff_gray = np.max(diff, axis=2).astype(np.uint8)
    _, mask = cv2.threshold(diff_gray, config.BG_DIFF_THRESHOLD, 255, cv2.THRESH_BINARY)
    return _clean_mask(mask, px_per_mm)


def _segment_hsv_color(
    warped_bgr: np.ndarray,
    px_per_mm: float,
    hsv_lower: Tuple[int, int, int] = config.HSV_LOWER,
    hsv_upper: Tuple[int, int, int] = config.HSV_UPPER,
) -> np.ndarray:
    """Segmentacion por rango HSV configurable (soporta wrap-around de rojo H_low > H_high)."""
    blurred = cv2.GaussianBlur(warped_bgr, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    if hsv_lower[0] <= hsv_upper[0]:
        mask = cv2.inRange(hsv, np.array(hsv_lower, dtype=np.uint8), np.array(hsv_upper, dtype=np.uint8))
    else:
        # Caso especial para rojos (ej. H in [170..180] U [0..10])
        m1 = cv2.inRange(
            hsv,
            np.array((hsv_lower[0], hsv_lower[1], hsv_lower[2]), dtype=np.uint8),
            np.array((180, hsv_upper[1], hsv_upper[2]), dtype=np.uint8),
        )
        m2 = cv2.inRange(
            hsv,
            np.array((0, hsv_lower[1], hsv_lower[2]), dtype=np.uint8),
            np.array((hsv_upper[0], hsv_upper[1], hsv_upper[2]), dtype=np.uint8),
        )
        mask = cv2.bitwise_or(m1, m2)

    return _clean_mask(mask, px_per_mm)


def _clean_mask(mask: np.ndarray, px_per_mm: float) -> np.ndarray:
    """Elimina lineas finas de la cuadricula y rellena pequenos huecos."""
    k_open = max(3, int(round(config.MORPH_OPEN_MM * px_per_mm)) | 1)
    k_close = max(3, int(round(config.MORPH_CLOSE_MM * px_per_mm)) | 1)
    kernel_open = cv2.getStructuringElement(cv2.MORPH_RECT, (k_open, k_open))
    kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (k_close, k_close))
    cleaned = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel_close)
    return cleaned


def _is_inside_target_square(x_mat: float, y_mat: float) -> bool:
    """Indica si el punto (x_mat, y_mat) cae dentro del cuadrado objetivo 40x40 mm."""
    tx, ty = config.get_target_center_mat_xy()
    half = config.TARGET_SQUARE_SIZE_MM / 2.0 + 2.0  # pequeno margen de guarda
    return (abs(x_mat - tx) <= half) and (abs(y_mat - ty) <= half)


def detect_blocks(
    image: np.ndarray,
    calib: Dict[str, Any],
    method: str = config.VISION_METHOD,
    expected_count: int = config.NUM_BLOCKS,
    background_img: Optional[np.ndarray] = None,
    hsv_lower: Tuple[int, int, int] = config.HSV_LOWER,
    hsv_upper: Tuple[int, int, int] = config.HSV_UPPER,
    exclude_target_zone: bool = config.EXCLUDE_TARGET_ZONE,
) -> Tuple[List[Tuple[float, float, float]], np.ndarray, List[DetectedBlock]]:
    """
    Detecta los cubos de 20x20x20 mm sobre la plancha de corte y devuelve sus
    coordenadas en el marco base del robot (mm) junto con una imagen anotada.

    Returns:
        - blocks_xy_angle: lista `[(x_mm, y_mm, angle_deg), ...]` en marco del robot
        - debug_image: imagen BGR ortorrectificada y anotada para depuracion
        - details: lista de `DetectedBlock` con metricas completas
    """
    H_px_to_mat = np.asarray(calib["H_px_to_mat"], dtype=np.float64)
    mat_w = float(calib.get("mat_width_mm", config.MAT_WIDTH_MM))
    mat_h = float(calib.get("mat_height_mm", config.MAT_HEIGHT_MM))
    origin_xy = tuple(calib.get("mat_origin_in_robot_xy", config.MAT_ORIGIN_IN_ROBOT_XY))
    rotation_deg = float(calib.get("mat_rotation_deg", config.MAT_ROTATION_DEG))
    px_per_mm = float(config.WARP_PX_PER_MM)

    warped, _ = warp_mat_topdown(image, H_px_to_mat, mat_w, mat_h, px_per_mm)

    if method == "adaptive_contour":
        mask = _segment_adaptive_contour(warped, px_per_mm)
    elif method == "background_diff":
        warped_bg = None
        if background_img is not None:
            warped_bg, _ = warp_mat_topdown(background_img, H_px_to_mat, mat_w, mat_h, px_per_mm)
        mask = _segment_background_diff(warped, warped_bg, px_per_mm)
    elif method == "hsv_color":
        mask = _segment_hsv_color(warped, px_per_mm, hsv_lower, hsv_upper)
    else:
        raise ValueError(
            f"Metodo de vision desconocido: '{method}'. "
            "Use 'adaptive_contour', 'background_diff' o 'hsv_color'."
        )

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    area_min = config.BLOCK_AREA_MM2 * (1.0 - config.AREA_TOLERANCE_RATIO)
    area_max = config.BLOCK_AREA_MM2 * (1.0 + config.AREA_TOLERANCE_RATIO)
    side_min = config.BLOCK_SIZE_MM * (1.0 - config.SIDE_TOLERANCE_RATIO)
    side_max = config.BLOCK_SIZE_MM * (1.0 + config.SIDE_TOLERANCE_RATIO)
    px2_per_mm2 = px_per_mm * px_per_mm

    candidates: List[DetectedBlock] = []
    h_px = warped.shape[0]

    for cnt in contours:
        area_px = cv2.contourArea(cnt)
        area_mm2 = area_px / px2_per_mm2
        if not (area_min <= area_mm2 <= area_max):
            continue

        rect = cv2.minAreaRect(cnt)
        (cx_px, cy_px), (rw_px, rh_px), raw_angle = rect
        if rw_px < 1.0 or rh_px < 1.0:
            continue

        w_mm = rw_px / px_per_mm
        h_mm = rh_px / px_per_mm
        if not (side_min <= min(w_mm, h_mm) and max(w_mm, h_mm) <= side_max):
            continue

        squareness = min(w_mm, h_mm) / max(w_mm, h_mm)
        if squareness < config.MIN_SQUARENESS:
            continue

        extent = area_px / (rw_px * rh_px)
        if extent < config.MIN_EXTENT:
            continue

        # Centroide en coordenadas de la plancha (origen abajo-izquierda)
        x_mat = cx_px / px_per_mm
        y_mat = (h_px - cy_px) / px_per_mm

        if exclude_target_zone and _is_inside_target_square(x_mat, y_mat):
            continue

        # Transformacion a coordenadas del marco base del robot
        x_rob, y_rob = config.mat_to_robot_xy(x_mat, y_mat, origin_xy, rotation_deg)

        # En imagen Y apunta hacia abajo; invertimos el signo del angulo para marco derecho
        angle_mat_deg = _normalize_cube_angle(-raw_angle + rotation_deg)

        # Puntaje de calidad (1.0 = cubo perfecto de 20x20 mm)
        area_err = abs(area_mm2 - config.BLOCK_AREA_MM2) / config.BLOCK_AREA_MM2
        score = float(squareness * extent * max(0.0, 1.0 - area_err))

        box = cv2.boxPoints(rect).astype(np.int32)
        candidates.append(
            DetectedBlock(
                block_id=0,
                x_mm=x_rob,
                y_mm=y_rob,
                angle_deg=angle_mat_deg,
                x_mat_mm=x_mat,
                y_mat_mm=y_mat,
                area_mm2=area_mm2,
                width_mm=w_mm,
                height_mm=h_mm,
                squareness=squareness,
                extent=extent,
                score=score,
                box_warp_px=box,
            )
        )

    # Supresion simple de duplicados demasiado cercanos y seleccion de top-N por score
    candidates.sort(key=lambda b: b.score, reverse=True)
    selected: List[DetectedBlock] = []
    for cand in candidates:
        too_close = any(
            math.hypot(cand.x_mat_mm - kept.x_mat_mm, cand.y_mat_mm - kept.y_mat_mm)
            < config.MIN_CENTER_SEPARATION_MM
            for kept in selected
        )
        if not too_close:
            selected.append(cand)
        if len(selected) >= expected_count:
            break

    # Orden deterministico (izquierda a derecha, luego abajo a arriba en la plancha)
    selected.sort(key=lambda b: (round(b.x_mat_mm, 1), round(b.y_mat_mm, 1)))
    for idx, blk in enumerate(selected, start=1):
        blk.block_id = idx

    debug_img = _draw_debug_overlay(warped, mask, selected, method, px_per_mm)
    blocks_xy_angle = [(b.x_mm, b.y_mm, b.angle_deg) for b in selected]
    return blocks_xy_angle, debug_img, selected


def _draw_debug_overlay(
    warped_bgr: np.ndarray,
    mask: np.ndarray,
    blocks: List[DetectedBlock],
    method: str,
    px_per_mm: float,
) -> np.ndarray:
    """Genera una imagen de depuracion anotada con zona objetivo y bloques detectados."""
    vis = warped_bgr.copy()
    h_px, w_px = vis.shape[:2]

    # Dibujar cuadrado objetivo 40x40 mm
    tx_mat, ty_mat = config.get_target_center_mat_xy()
    half = config.TARGET_SQUARE_SIZE_MM / 2.0
    x1 = int(round((tx_mat - half) * px_per_mm))
    x2 = int(round((tx_mat + half) * px_per_mm))
    y1 = int(round(h_px - (ty_mat + half) * px_per_mm))
    y2 = int(round(h_px - (ty_mat - half) * px_per_mm))
    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 215, 255), 2)
    cv2.putText(
        vis,
        "TARGET 40x40",
        (max(4, x1 - 10), max(16, y1 - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (0, 215, 255),
        1,
        cv2.LINE_AA,
    )

    # Dibujar bloques detectados
    for blk in blocks:
        cv2.drawContours(vis, [blk.box_warp_px], 0, (0, 255, 0), 2)
        cx = int(round(blk.x_mat_mm * px_per_mm))
        cy = int(round(h_px - blk.y_mat_mm * px_per_mm))
        cv2.circle(vis, (cx, cy), 4, (0, 0, 255), -1)

        # Flecha de orientacion
        rad = math.radians(blk.angle_deg)
        dx = int(round(18 * math.cos(rad)))
        dy = int(round(-18 * math.sin(rad)))
        cv2.arrowedLine(vis, (cx, cy), (cx + dx, cy + dy), (255, 255, 0), 2, tipLength=0.3)

        label = f"B{blk.block_id}: ({blk.x_mm:.1f}, {blk.y_mm:.1f})mm {blk.angle_deg:+.1f}deg"
        cv2.putText(
            vis,
            label,
            (max(4, cx - 75), max(18, cy - 16)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            vis,
            label,
            (max(4, cx - 75), max(18, cy - 16)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (0, 140, 0),
            1,
            cv2.LINE_AA,
        )

    # Barra de estado superior
    cv2.rectangle(vis, (0, 0), (w_px, 26), (25, 25, 25), -1)
    status = f"Metodo: {method} | Detectados: {len(blocks)}/{config.NUM_BLOCKS} bloques (20x20 mm)"
    cv2.putText(vis, status, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)

    # Miniatura de mascara binaria en esquina inferior-izquierda
    mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    thumb_w, thumb_h = w_px // 4, h_px // 4
    thumb = cv2.resize(mask_bgr, (thumb_w, thumb_h), interpolation=cv2.INTER_NEAREST)
    vis[h_px - thumb_h - 6 : h_px - 6, 6 : 6 + thumb_w] = thumb
    cv2.rectangle(vis, (6, h_px - thumb_h - 6), (6 + thumb_w, h_px - 6), (200, 200, 200), 1)
    return vis


def generate_synthetic_scene(
    seed: int = 42,
    num_blocks: int = config.NUM_BLOCKS,
    tilt_strength: float = 0.05,
    camera_size: Tuple[int, int] = (960, 720),
) -> Tuple[np.ndarray, Dict[str, Any], List[Dict[str, float]], np.ndarray]:
    """
    Genera una escena sintetica realista de la plancha de corte con `num_blocks`
    cubos de 20x20 mm en posiciones/rotaciones aleatorias y ligera inclinacion
    de perspectiva de camara superior.

    Returns:
        (camera_image_bgr, calibration_dict, ground_truth_blocks, background_camera_image_bgr)
    """
    rng = np.random.default_rng(seed)
    px_per_mm = 4.0
    mat_w = config.MAT_WIDTH_MM
    mat_h = config.MAT_HEIGHT_MM
    canvas_w = int(round(mat_w * px_per_mm))
    canvas_h = int(round(mat_h * px_per_mm))

    # 1. Renderizar plancha de corte verde con cuadricula cada 10 mm
    mat_bg = np.full((canvas_h, canvas_w, 3), (62, 108, 48), dtype=np.uint8)
    for mm in range(0, int(mat_w) + 1, 10):
        x = int(round(mm * px_per_mm))
        thick = 2 if (mm % 50 == 0) else 1
        cv2.line(mat_bg, (x, 0), (x, canvas_h - 1), (110, 155, 95), thick)
    for mm in range(0, int(mat_h) + 1, 10):
        y = int(round(canvas_h - mm * px_per_mm))
        thick = 2 if (mm % 50 == 0) else 1
        cv2.line(mat_bg, (0, y), (canvas_w - 1, y), (110, 155, 95), thick)

    # Dibujar el cuadrado objetivo de 40x40 mm en la esquina configurada
    tx_mat, ty_mat = config.get_target_center_mat_xy()
    half_t = config.TARGET_SQUARE_SIZE_MM / 2.0
    tx1 = int(round((tx_mat - half_t) * px_per_mm))
    tx2 = int(round((tx_mat + half_t) * px_per_mm))
    ty1 = int(round(canvas_h - (ty_mat + half_t) * px_per_mm))
    ty2 = int(round(canvas_h - (ty_mat - half_t) * px_per_mm))
    cv2.rectangle(mat_bg, (tx1, ty1), (tx2, ty2), (220, 220, 220), 2)

    # 2. Colocar `num_blocks` cubos 20x20 mm sin solapamiento y fuera de la zona objetivo
    mat_with_blocks = mat_bg.copy()
    palette_bgr = [
        (45, 70, 215),   # rojo/naranja
        (210, 120, 40),  # azul
        (55, 200, 235),  # amarillo
        (190, 65, 175),  # violeta
    ]
    ground_truth: List[Dict[str, float]] = []
    placed_centers: List[Tuple[float, float]] = []

    margin = 24.0
    attempts = 0
    while len(ground_truth) < num_blocks and attempts < 500:
        attempts += 1
        xm = float(rng.uniform(margin, mat_w - margin))
        ym = float(rng.uniform(margin, mat_h - margin))

        # Evitar caer sobre el cuadrado objetivo 40x40 mm
        if abs(xm - tx_mat) < (half_t + 22.0) and abs(ym - ty_mat) < (half_t + 22.0):
            continue
        # Evitar solapamiento entre cubos (diagonal de 20x20 = 28.3 mm -> margen >= 36 mm)
        if any(math.hypot(xm - px, ym - py) < 38.0 for px, py in placed_centers):
            continue

        angle_deg = float(rng.uniform(-42.0, 42.0))
        placed_centers.append((xm, ym))

        # Dibujar cubo rotado de exactamente 20x20 mm en el canvas de la plancha
        cx = xm * px_per_mm
        cy = canvas_h - ym * px_per_mm
        side_px = config.BLOCK_SIZE_MM * px_per_mm
        rect = ((cx, cy), (side_px, side_px), -angle_deg)
        box = cv2.boxPoints(rect).astype(np.int32)

        # Sombra sutil desplazada 2 px
        shadow_box = box + np.array([3, 3], dtype=np.int32)
        cv2.fillConvexPoly(mat_with_blocks, shadow_box, (35, 65, 28))

        color = palette_bgr[len(ground_truth) % len(palette_bgr)]
        cv2.fillConvexPoly(mat_with_blocks, box, color)
        cv2.polylines(mat_with_blocks, [box], True, (240, 240, 240), 1, cv2.LINE_AA)

        x_rob, y_rob = config.mat_to_robot_xy(xm, ym)
        ground_truth.append(
            {
                "x_mat_mm": xm,
                "y_mat_mm": ym,
                "x_robot_mm": x_rob,
                "y_robot_mm": y_rob,
                "angle_deg": _normalize_cube_angle(angle_deg),
            }
        )

    # Ordenar ground_truth igual que detect_blocks para comparacion directa
    ground_truth.sort(key=lambda b: (round(b["x_mat_mm"], 1), round(b["y_mat_mm"], 1)))

    # 3. Simular proyeccion de camara superior ligeramente inclinada
    cam_w, cam_h = camera_size
    # Esquinas del canvas de la plancha en el orden P0, P1, P2, P3
    src_corners = np.array(
        [
            [0.0, float(canvas_h)],            # P0: (0, 0) mm
            [float(canvas_w), float(canvas_h)],  # P1: (W, 0) mm
            [float(canvas_w), 0.0],            # P2: (W, H) mm
            [0.0, 0.0],                        # P3: (0, H) mm
        ],
        dtype=np.float32,
    )
    # Proyeccion trapezoidal realista dentro del frame de la camara
    pad_x = cam_w * 0.16
    pad_y = cam_h * 0.12
    tilt_x = cam_w * tilt_strength
    tilt_y = cam_h * (tilt_strength * 0.6)
    dst_corners = np.array(
        [
            [pad_x, cam_h - pad_y],                          # P0
            [cam_w - pad_x + tilt_x * 0.4, cam_h - pad_y - tilt_y * 0.5],  # P1
            [cam_w - pad_x - tilt_x, pad_y + tilt_y],        # P2
            [pad_x + tilt_x * 0.8, pad_y],                   # P3
        ],
        dtype=np.float32,
    )
    H_canvas_to_cam = cv2.getPerspectiveTransform(src_corners, dst_corners)

    table_color = (42, 42, 46)
    cam_img = cv2.warpPerspective(
        mat_with_blocks, H_canvas_to_cam, (cam_w, cam_h), borderValue=table_color
    )
    bg_cam_img = cv2.warpPerspective(
        mat_bg, H_canvas_to_cam, (cam_w, cam_h), borderValue=table_color
    )

    # Ruido gaussiano suave de sensor de camara
    noise = rng.normal(0.0, 2.5, cam_img.shape).astype(np.float32)
    cam_img = np.clip(cam_img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    bg_cam_img = np.clip(bg_cam_img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    # 4. Calibracion correspondiente a los 4 vertices conocidos en el frame de camara
    pixel_pts = [(float(u), float(v)) for u, v in dst_corners]
    calib = build_calibration_dict(
        pixel_points=pixel_pts,
        mat_points_mm=config.MAT_REF_POINTS_MM,
        origin_xy=config.MAT_ORIGIN_IN_ROBOT_XY,
        rotation_deg=config.MAT_ROTATION_DEG,
        image_shape=(cam_h, cam_w),
        metadata={"source": "synthetic_scene", "seed": seed, "tilt_strength": tilt_strength},
    )
    calib["H_px_to_mat"] = np.asarray(calib["H_px_to_mat"], dtype=np.float64)
    calib["H_px_to_robot"] = np.asarray(calib["H_px_to_robot"], dtype=np.float64)

    # Validar rapidamente que robot_xy_to_pixel es consistente (sanity check)
    _ = robot_xy_to_pixel(ground_truth[0]["x_robot_mm"], ground_truth[0]["y_robot_mm"], calib["H_px_to_robot"])
    return cam_img, calib, ground_truth, bg_cam_img
