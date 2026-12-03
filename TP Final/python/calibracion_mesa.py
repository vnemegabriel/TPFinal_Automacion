"""
calibracion_mesa.py — Calibracion por homografia (pixel -> mm) de la mesa
de trabajo (plancha de corte) respecto a una camara superior aproximada.

Permite:
  - Calcular la matriz de homografia 3x3 a partir de 4 puntos conocidos.
  - Transformar coordenadas de imagen (u, v) a coordenadas de plancha y robot (mm).
  - Guardar y cargar `calibration.json`.
  - Ejecutar una herramienta interactiva en OpenCV para hacer clic sobre los
    4 puntos de referencia de la plancha de corte en el laboratorio.
"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

import config


Point2D = Tuple[float, float]


def compute_homography(
    pixel_points: Sequence[Point2D],
    world_points_mm: Sequence[Point2D],
) -> Tuple[np.ndarray, float]:
    """
    Calcula la homografia H (3x3, float64) que mapea puntos de imagen (u, v)
    a puntos metricos en el plano de la mesa (x_mm, y_mm).

    Returns:
        (H, mean_reproj_error_mm)
    """
    if len(pixel_points) < 4 or len(world_points_mm) < 4:
        raise ValueError("Se requieren al menos 4 correspondencias para calcular la homografia.")
    if len(pixel_points) != len(world_points_mm):
        raise ValueError("pixel_points y world_points_mm deben tener la misma longitud.")

    src = np.asarray(pixel_points, dtype=np.float64).reshape(-1, 1, 2)
    dst = np.asarray(world_points_mm, dtype=np.float64).reshape(-1, 1, 2)

    method = 0 if len(pixel_points) == 4 else cv2.RANSAC
    H, _ = cv2.findHomography(src, dst, method=method)
    if H is None:
        raise RuntimeError(
            "No se pudo calcular la homografia. Verifique que los 4 puntos no sean colineales."
        )

    # Error medio de reproyeccion en mm
    projected = cv2.perspectiveTransform(src, H).reshape(-1, 2)
    errors = np.linalg.norm(projected - dst.reshape(-1, 2), axis=1)
    mean_err_mm = float(np.mean(errors))
    return H.astype(np.float64), mean_err_mm


def pixel_to_robot_xy(
    u: float,
    v: float,
    H_px_to_robot: np.ndarray,
) -> Tuple[float, float]:
    """Proyecta un pixel (u, v) al plano XY del robot (x_mm, y_mm) usando H."""
    pt = np.array([[[float(u), float(v)]]], dtype=np.float64)
    mapped = cv2.perspectiveTransform(pt, np.asarray(H_px_to_robot, dtype=np.float64))
    return float(mapped[0, 0, 0]), float(mapped[0, 0, 1])


def robot_xy_to_pixel(
    x_mm: float,
    y_mm: float,
    H_px_to_robot: np.ndarray,
) -> Tuple[float, float]:
    """Proyecta un punto (x_mm, y_mm) del plano XY del robot a pixel (u, v)."""
    H_inv = np.linalg.inv(np.asarray(H_px_to_robot, dtype=np.float64))
    pt = np.array([[[float(x_mm), float(y_mm)]]], dtype=np.float64)
    mapped = cv2.perspectiveTransform(pt, H_inv)
    return float(mapped[0, 0, 0]), float(mapped[0, 0, 1])


def build_calibration_dict(
    pixel_points: Sequence[Point2D],
    mat_points_mm: Sequence[Point2D] = config.MAT_REF_POINTS_MM,
    origin_xy: Point2D = config.MAT_ORIGIN_IN_ROBOT_XY,
    rotation_deg: float = config.MAT_ROTATION_DEG,
    robot_points_mm: Optional[Sequence[Point2D]] = None,
    image_shape: Optional[Tuple[int, int]] = None,
    metadata: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Construye el diccionario completo de calibracion (plancha + robot)."""
    mat_pts = [(float(x), float(y)) for x, y in mat_points_mm]
    if robot_points_mm is None:
        rob_pts = config.get_mat_ref_points_robot(mat_pts, origin_xy, rotation_deg)
    else:
        rob_pts = [(float(x), float(y)) for x, y in robot_points_mm]

    px_pts = [(float(u), float(v)) for u, v in pixel_points]

    H_px_to_mat, err_mat = compute_homography(px_pts, mat_pts)
    H_px_to_robot, err_rob = compute_homography(px_pts, rob_pts)

    calib: Dict[str, Any] = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "pixel_points": px_pts,
        "mat_points_mm": mat_pts,
        "robot_points_mm": rob_pts,
        "mat_origin_in_robot_xy": [float(origin_xy[0]), float(origin_xy[1])],
        "mat_rotation_deg": float(rotation_deg),
        "mat_width_mm": float(config.MAT_WIDTH_MM),
        "mat_height_mm": float(config.MAT_HEIGHT_MM),
        "H_px_to_mat": H_px_to_mat.tolist(),
        "H_px_to_robot": H_px_to_robot.tolist(),
        "reprojection_error_mat_mm": err_mat,
        "reprojection_error_robot_mm": err_rob,
        "image_shape": list(image_shape) if image_shape is not None else None,
        "metadata": metadata or {},
    }
    return calib


def save_calibration(
    calib: Dict[str, Any],
    filepath: Union[str, Path] = config.CALIBRATION_FILE,
) -> Path:
    """Guarda el diccionario de calibracion en formato JSON."""
    path = Path(filepath)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as fh:
        json.dump(calib, fh, indent=2)
    return path


def load_calibration(
    filepath: Union[str, Path] = config.CALIBRATION_FILE,
) -> Dict[str, Any]:
    """Carga `calibration.json` y convierte las matrices H a `np.ndarray` (float64)."""
    path = Path(filepath)
    if not path.exists():
        raise FileNotFoundError(
            f"Archivo de calibracion no encontrado: {path}. "
            "Ejecute primero: python main_pick_and_place.py --calibrate"
        )
    with path.open("r", encoding="utf-8") as fh:
        calib = json.load(fh)

    calib["H_px_to_mat"] = np.asarray(calib["H_px_to_mat"], dtype=np.float64)
    calib["H_px_to_robot"] = np.asarray(calib["H_px_to_robot"], dtype=np.float64)
    return calib


def capture_frame_from_camera(
    camera_index: int = config.CAMERA_INDEX,
    warmup_frames: int = config.CAMERA_WARMUP_FRAMES,
) -> np.ndarray:
    """Captura un frame estabilizado desde la camara OpenCV."""
    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la camara con indice {camera_index}.")
    try:
        frame = None
        for _ in range(max(1, warmup_frames)):
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("Error leyendo frame de la camara durante warmup.")
        ok, frame = cap.read()
        if not ok or frame is None:
            raise RuntimeError("No se pudo capturar imagen de la camara.")
        return frame
    finally:
        cap.release()


def run_interactive_calibration(
    image: Optional[np.ndarray] = None,
    camera_index: int = config.CAMERA_INDEX,
    save_path: Union[str, Path] = config.CALIBRATION_FILE,
    origin_xy: Point2D = config.MAT_ORIGIN_IN_ROBOT_XY,
    rotation_deg: float = config.MAT_ROTATION_DEG,
) -> Dict[str, Any]:
    """
    Herramienta interactiva OpenCV para hacer clic en los 4 puntos conocidos de
    la plancha de corte y guardar la calibracion en JSON.

    Controles:
      - Clic izquierdo : agregar punto (en orden P0, P1, P2, P3)
      - Tecla 'r'      : reiniciar seleccion
      - Tecla ENTER / ESPACIO : confirmar cuando hay 4 puntos
      - Tecla ESC / 'q': cancelar
    """
    if image is None:
        print(f"[Calibracion] Capturando imagen desde camara {camera_index}...")
        image = capture_frame_from_camera(camera_index)

    labels = [
        f"P0 (0, 0) mm",
        f"P1 ({config.MAT_WIDTH_MM:.0f}, 0) mm",
        f"P2 ({config.MAT_WIDTH_MM:.0f}, {config.MAT_HEIGHT_MM:.0f}) mm",
        f"P3 (0, {config.MAT_HEIGHT_MM:.0f}) mm",
    ]
    clicked: List[Point2D] = []
    window_name = "Calibracion Mesa (4 puntos) - ENTER confirmar | R reiniciar | ESC salir"

    def _on_mouse(event: int, x: int, y: int, _flags: int, _param: Any) -> None:
        if event == cv2.EVENT_LBUTTONDOWN and len(clicked) < 4:
            clicked.append((float(x), float(y)))
            print(f"  Seleccionado {labels[len(clicked) - 1]} -> pixel=({x}, {y})")

    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window_name, _on_mouse)

    try:
        while True:
            vis = image.copy()
            # Instruccion superior
            if len(clicked) < 4:
                prompt = f"Haga clic en: {labels[len(clicked)]} ({len(clicked)}/4)"
                color = (0, 220, 255)
            else:
                prompt = "4 puntos listos. Presione ENTER para guardar o R para repetir."
                color = (0, 255, 100)

            cv2.rectangle(vis, (0, 0), (vis.shape[1], 36), (20, 20, 20), -1)
            cv2.putText(
                vis, prompt, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2, cv2.LINE_AA
            )

            # Dibujar puntos y poligono
            for idx, (u, v) in enumerate(clicked):
                cv2.circle(vis, (int(u), int(v)), 7, (0, 255, 0), -1)
                cv2.putText(
                    vis,
                    f"P{idx}",
                    (int(u) + 10, int(v) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2,
                )
            if len(clicked) >= 2:
                pts_arr = np.array(clicked, dtype=np.int32).reshape(-1, 1, 2)
                cv2.polylines(vis, [pts_arr], len(clicked) == 4, (0, 255, 255), 2)

            cv2.imshow(window_name, vis)
            key = cv2.waitKey(30) & 0xFF

            if key in (27, ord("q")):
                raise KeyboardInterrupt("Calibracion cancelada por el usuario.")
            if key == ord("r"):
                clicked.clear()
                print("  Seleccion reiniciada.")
            if key in (13, 32) and len(clicked) == 4:
                break
    finally:
        cv2.destroyWindow(window_name)

    calib = build_calibration_dict(
        pixel_points=clicked,
        mat_points_mm=config.MAT_REF_POINTS_MM,
        origin_xy=origin_xy,
        rotation_deg=rotation_deg,
        image_shape=image.shape[:2],
        metadata={"source": "interactive_opencv"},
    )
    saved = save_calibration(calib, save_path)
    print(
        f"[Calibracion] Guardada en {saved} "
        f"(error reproyeccion={calib['reprojection_error_robot_mm']:.4f} mm)."
    )
    # Convertir matrices a ndarray antes de retornar
    calib["H_px_to_mat"] = np.asarray(calib["H_px_to_mat"], dtype=np.float64)
    calib["H_px_to_robot"] = np.asarray(calib["H_px_to_robot"], dtype=np.float64)
    return calib


if __name__ == "__main__":
    run_interactive_calibration()
