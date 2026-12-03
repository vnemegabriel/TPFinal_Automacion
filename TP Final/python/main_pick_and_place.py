"""
main_pick_and_place.py — Punto de entrada CLI para calibracion, deteccion de
bloques por vision y ejecucion de Pick & Place con el Dobot Magician E6.

Modos de ejecucion:
  --dry-run            Prueba completa offline con escena sintetica (camara inclinada
                       + 3 cubos 20x20 mm aleatorios) y MockDobot. Verifica precision
                       metrica (~1-2 mm) y secuencia de apilado sin colisiones.
  --image <ruta>       Ejecuta la deteccion sobre una foto guardada (y opcionalmente
                       simula el apilado con MockDobot o lo ejecuta si se suma --live).
  --calibrate          Lanza la herramienta interactiva OpenCV de 4 puntos y guarda
                       `calibration.json`.
  --live               Captura desde la camara real, detecta los 3 cubos, solicita
                       confirmacion interactiva (salvo `--auto`) y mueve el Dobot E6.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2

import config
from calibracion_mesa import (
    capture_frame_from_camera,
    load_calibration,
    run_interactive_calibration,
)
from control_dobot import DobotPickPlaceController
from vision_bloques import detect_blocks, generate_synthetic_scene


def _match_detections_to_ground_truth(
    detected: List[Tuple[float, float, float]],
    ground_truth: List[Dict[str, float]],
) -> List[Dict[str, float]]:
    """Empareja cada bloque detectado con su ground truth mas cercano para medir error."""
    remaining = list(ground_truth)
    matches: List[Dict[str, float]] = []
    for idx, (dx, dy, dang) in enumerate(detected, start=1):
        best_i = min(
            range(len(remaining)),
            key=lambda i: math.hypot(dx - remaining[i]["x_robot_mm"], dy - remaining[i]["y_robot_mm"]),
        )
        gt = remaining.pop(best_i)
        pos_err_mm = math.hypot(dx - gt["x_robot_mm"], dy - gt["y_robot_mm"])
        # Error angular modulo 90 deg (simetria del cubo)
        ang_diff = ((dang - gt["angle_deg"] + 45.0) % 90.0) - 45.0
        matches.append(
            {
                "id": idx,
                "det_x": dx,
                "det_y": dy,
                "det_ang": dang,
                "gt_x": gt["x_robot_mm"],
                "gt_y": gt["y_robot_mm"],
                "gt_ang": gt["angle_deg"],
                "pos_err_mm": pos_err_mm,
                "ang_err_deg": abs(ang_diff),
            }
        )
    return matches


def run_dry_run(args: argparse.Namespace) -> int:
    print("=" * 72)
    print("MODO DRY-RUN: Escena sintetica (3 cubos 20x20 mm) + MockDobot")
    print("=" * 72)

    cam_img, calib, ground_truth, bg_img = generate_synthetic_scene(
        seed=args.seed, num_blocks=config.NUM_BLOCKS
    )
    print(
        f"[Vision] Homografia calibrada (error reproyeccion="
        f"{calib['reprojection_error_robot_mm']:.4f} mm) | metodo='{args.method}'"
    )

    blocks, debug_img, details = detect_blocks(
        cam_img,
        calib,
        method=args.method,
        expected_count=config.NUM_BLOCKS,
        background_img=bg_img if args.method == "background_diff" else None,
    )

    debug_path = Path(args.save_debug) if args.save_debug else (config.BASE_DIR / "debug_dry_run.png")
    cv2.imwrite(str(debug_path), debug_img)
    print(f"[Vision] Imagen anotada guardada en: {debug_path}")

    if len(blocks) != config.NUM_BLOCKS:
        print(f"[ERROR] Se esperaban {config.NUM_BLOCKS} bloques, se detectaron {len(blocks)}.")
        return 1

    matches = _match_detections_to_ground_truth(blocks, ground_truth)
    max_err_mm = max(m["pos_err_mm"] for m in matches)
    mean_err_mm = sum(m["pos_err_mm"] for m in matches) / len(matches)

    print("\n--- Resultados de deteccion vs Ground Truth ---")
    for m, det in zip(matches, details):
        print(
            f"  Bloque {m['id']}: det=({m['det_x']:6.2f}, {m['det_y']:6.2f}) mm, "
            f"gt=({m['gt_x']:6.2f}, {m['gt_y']:6.2f}) mm | "
            f"err_pos={m['pos_err_mm']:.3f} mm | err_ang={m['ang_err_deg']:.2f} deg | "
            f"area={det.area_mm2:.1f} mm^2, sq={det.squareness:.2f}"
        )
    print(f"  Error medio: {mean_err_mm:.3f} mm | Error maximo: {max_err_mm:.3f} mm")

    print("\n--- Simulacion de secuencia de apilado (MockDobot) ---")
    with DobotPickPlaceController(
        dry_run=True,
        speed_factor=args.speed,
        gripper_mode=args.gripper,
        verbose=True,
    ) as controller:
        summary = controller.run_stacking_sequence(blocks)

    print("\n--- Resumen final DRY-RUN ---")
    print(f"  Bloques apilados : {summary['blocks_stacked']}/{config.NUM_BLOCKS}")
    print(f"  Destino 40x40 mm : ({summary['target_xy_mm'][0]:.2f}, {summary['target_xy_mm'][1]:.2f}) mm")
    for op in summary["operations"]:
        print(
            f"    Nivel {op['block_index']}: pick z={op['pick']['z_pick_mm']:.1f} mm -> "
            f"place z={op['place']['z_place_mm']:.1f} mm (safe z={op['place']['z_safe_mm']:.1f} mm)"
        )
    print(f"  Comandos enviados: {summary['total_commands']}")
    print(f"  Errores          : {summary['errors']}")

    if max_err_mm > 2.0:
        print(f"[ADVERTENCIA] Error maximo ({max_err_mm:.2f} mm) supero 2.0 mm.")
        return 2
    return 0


def run_calibrate(args: argparse.Namespace) -> int:
    img = None
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            print(f"[ERROR] No se pudo leer la imagen: {args.image}")
            return 1
    run_interactive_calibration(
        image=img,
        camera_index=args.camera,
        save_path=args.calib,
    )
    return 0


def run_image_or_live(args: argparse.Namespace) -> int:
    calib = load_calibration(args.calib)

    if args.image:
        image = cv2.imread(args.image)
        if image is None:
            print(f"[ERROR] No se pudo cargar la imagen: {args.image}")
            return 1
        print(f"[Vision] Imagen cargada: {args.image}")
    else:
        print(f"[Camara] Capturando frame desde camara {args.camera}...")
        image = capture_frame_from_camera(args.camera)

    bg_img = None
    if args.bg_image:
        bg_img = cv2.imread(args.bg_image)
        if bg_img is None:
            print(f"[ERROR] No se pudo cargar imagen de fondo: {args.bg_image}")
            return 1

    blocks, debug_img, details = detect_blocks(
        image,
        calib,
        method=args.method,
        expected_count=config.NUM_BLOCKS,
        background_img=bg_img,
    )

    debug_path = Path(args.save_debug) if args.save_debug else config.DEFAULT_DEBUG_IMAGE
    cv2.imwrite(str(debug_path), debug_img)
    print(f"[Vision] Imagen de depuracion guardada en: {debug_path}")

    print(f"\nBloques detectados ({len(blocks)}/{config.NUM_BLOCKS}):")
    for det in details:
        print(
            f"  B{det.block_id}: robot=({det.x_mm:6.2f}, {det.y_mm:6.2f}) mm | "
            f"plancha=({det.x_mat_mm:5.1f}, {det.y_mat_mm:5.1f}) mm | "
            f"ang={det.angle_deg:+5.1f} deg | area={det.area_mm2:.1f} mm^2"
        )

    if not blocks:
        print("[ERROR] No se detecto ningun bloque valido. Revise calibracion/metodo de vision.")
        return 1

    tx, ty = config.get_target_center_robot_xy()
    print(f"Zona objetivo (cuadrado 40x40 mm): ({tx:.2f}, {ty:.2f}) mm")

    if not args.live:
        # Si solo se paso --image (sin --live), ejecutamos validacion en MockDobot
        print("\n[Info] Ejecutando simulacion de trayectorias con MockDobot (use --live para mover el robot real)...")
        with DobotPickPlaceController(
            dry_run=True,
            speed_factor=args.speed,
            gripper_mode=args.gripper,
            verbose=True,
        ) as controller:
            controller.run_stacking_sequence(blocks, target_xy=(tx, ty))
        return 0

    # Modo --live: pedir confirmacion antes de mover el Dobot real salvo que --auto este activo
    if not args.auto:
        print("\nATENCION: Esta a punto de mover el Dobot Magician E6 real.")
        print(f"  IP={args.ip}:{args.port} | Speed={args.speed}% | Gripper={args.gripper}")
        resp = input("Confirmar ejecucion del apilado? [y/N]: ").strip().lower()
        if resp not in ("y", "yes", "s", "si"):
            print("Ejecucion cancelada por el usuario.")
            return 0

    with DobotPickPlaceController(
        ip=args.ip,
        port=args.port,
        dry_run=False,
        speed_factor=args.speed,
        gripper_mode=args.gripper,
        verbose=True,
    ) as controller:
        controller.run_stacking_sequence(blocks, target_xy=(tx, ty))

    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Pick & Place de 3 cubos (20x20x20 mm) con Dobot Magician E6 y OpenCV."
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="Prueba completa offline con escena sintetica + MockDobot.",
    )
    mode.add_argument(
        "--calibrate",
        action="store_true",
        help="Ejecuta la calibracion interactiva de 4 puntos de la plancha de corte.",
    )
    mode.add_argument(
        "--live",
        action="store_true",
        help="Ejecuta con camara real y Dobot Magician E6 real.",
    )
    mode.add_argument(
        "--image",
        type=str,
        default=None,
        help="Ruta a una foto guardada para probar deteccion (y simulacion MockDobot).",
    )

    parser.add_argument(
        "--auto",
        action="store_true",
        help="En modo --live, omite la confirmacion interactiva antes de mover el robot.",
    )
    parser.add_argument(
        "--method",
        choices=("adaptive_contour", "background_diff", "hsv_color"),
        default=config.VISION_METHOD,
        help=f"Metodo de segmentacion de bloques (default: {config.VISION_METHOD}).",
    )
    parser.add_argument(
        "--bg-image",
        type=str,
        default=None,
        help="Ruta a imagen de referencia de la plancha vacia (para --method background_diff).",
    )
    parser.add_argument(
        "--calib",
        type=str,
        default=str(config.CALIBRATION_FILE),
        help=f"Ruta al archivo calibration.json (default: {config.CALIBRATION_FILE}).",
    )
    parser.add_argument(
        "--camera",
        type=int,
        default=config.CAMERA_INDEX,
        help=f"Indice de camara OpenCV (default: {config.CAMERA_INDEX}).",
    )
    parser.add_argument(
        "--ip",
        type=str,
        default=config.ROBOT_IP,
        help=f"IP del Dobot Magician E6 (default: {config.ROBOT_IP}).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=config.ROBOT_PORT,
        help=f"Puerto TCP Dashboard del Dobot (default: {config.ROBOT_PORT}).",
    )
    parser.add_argument(
        "--speed",
        type=int,
        default=config.SPEED_FACTOR,
        help=f"SpeedFactor global 1..100%% (default: {config.SPEED_FACTOR}).",
    )
    parser.add_argument(
        "--gripper",
        choices=("tool_do", "controller_do"),
        default=config.GRIPPER_MODE,
        help=f"Modo de salida digital de la ventosa (default: {config.GRIPPER_MODE}).",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Semilla aleatoria para --dry-run (default: 42).",
    )
    parser.add_argument(
        "--save-debug",
        type=str,
        default=None,
        help="Ruta donde guardar la imagen de depuracion anotada.",
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.dry_run:
        return run_dry_run(args)
    if args.calibrate:
        return run_calibrate(args)
    return run_image_or_live(args)


if __name__ == "__main__":
    sys.exit(main())
