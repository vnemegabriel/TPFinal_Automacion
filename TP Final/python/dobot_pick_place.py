"""Programa principal del Pick & Place (Parte 3).

    1. FOTO:       el brazo se corre fuera de la foto y la camara saca UNA foto.
    2. VISION:     vision.detect_scene -> piezas y objetos extranos.
    3. ORDEN:      las piezas se apilan de la mas cercana a la zona objetivo a la mas lejana.
    4. POR PIEZA:  planificador.plan_pick_place arma los puntos via (rodeando o pasando por arriba
                   de los objetos), se revisan los limites seguros y robot.ejecutar los manda al robot.
    5. FIN:        el brazo vuelve al reposo.

Hipotesis de trabajo: piezas sin superponer ni apilar y escena quieta durante la tarea.

Uso:
    python dobot_pick_place.py --calibrate          calibrar la camara (9 clics)
    python dobot_pick_place.py                      solo vision (no mueve el robot) -> debug_live.png
    python dobot_pick_place.py --live               pick & place con el robot real
    python dobot_pick_place.py --dry-run            prueba sin robot (mundo simulado)
    python dobot_pick_place.py --sim                contra el gemelo digital
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

from calibracion import PX_PER_MM, calibrate_interactive, load_calibration, mat_to_robot_xy, robot_to_mat_xy
from config import cargar_config, cfg_simulacion
from planificador import circulos_prohibidos, plan_pick_place, se_puede_pasar_por_arriba, validar_plan, objetos_debajo
from robot import DobotController, MockDobot  # noqa: F401  (MockDobot: lo usa gemelo_digital)
from vision import detect_scene

BASE_DIR = Path(__file__).resolve().parent


def imprimir_escena(escena: dict, cfg: dict) -> None:
    print(f"Vision: {len(escena['piezas'])} piezas, {len(escena['obstaculos'])} objetos extranos")
    for i, p in enumerate(escena["piezas"], 1):
        print(f"  P{i}: plancha=({p['x_mat_mm']:.1f}, {p['y_mat_mm']:.1f}) mm  robot=({p['x_mm']:.1f}, {p['y_mm']:.1f}) mm")
    for o in escena["obstaculos"]:
        cx, cy = o["centro_mat_mm"]
        alto = "?" if o["alto_mm"] is None else f"{o['alto_mm']:.0f} mm"
        que = "se pasa por arriba" if se_puede_pasar_por_arriba(o, cfg) else "se rodea"
        print(f"  {o['tipo'].upper()}: centro=({cx:.0f}, {cy:.0f}) mm, radio={o['radio_mm']:.0f} mm, alto={alto} [{o['color']}] -> {que}")


def dibujar_plan(plan, escena: dict, cfg: dict, foto_debug: Path, n: int) -> None:
    """debug_plan_N.png: la vista de la vision con los circulos prohibidos (rojo) y el recorrido (amarillo)."""
    img = cv2.imread(str(foto_debug))
    if img is None:
        return
    a_px = lambda xr, yr: tuple(int(round(v * PX_PER_MM)) for v in robot_to_mat_xy(xr, yr, cfg))
    for cx, cy, R in circulos_prohibidos(escena["obstaculos"], cfg)[:-1]:
        cv2.circle(img, a_px(cx, cy), int(R * PX_PER_MM), (0, 0, 255), 2)
    puntos = [a_px(w.x, w.y) for w in plan]
    for a, b in zip(puntos, puntos[1:]):
        cv2.line(img, a, b, (0, 255, 255), 3)
    cv2.imwrite(str(BASE_DIR / f"debug_plan_{n}.png"), img)
    print(f"  Recorrido planificado: debug_plan_{n}.png")


def correr(ctrl: DobotController, tomar_foto, calib: dict, cfg: dict, bg_image=None,
           mover_para_foto: bool = True, debug_path: Path | None = None, **_kw) -> int:
    """Pick & place completo. Devuelve cuantas piezas quedaron apiladas."""
    debug_path = debug_path or BASE_DIR / "debug_live.png"

    # 1-2. Foto y vision
    if mover_para_foto:
        ctrl.park_for_camera()
    escena = detect_scene(tomar_foto(), calib, cfg, bg_image=bg_image, save_debug=debug_path)
    imprimir_escena(escena, cfg)
    ctrl.go_home()

    # 3. Orden: primero la pieza mas cercana a la zona objetivo
    tcx, tcy = cfg["target_center_mat_mm"]
    piezas = sorted(escena["piezas"], key=lambda p: math.hypot(p["x_mat_mm"] - tcx, p["y_mat_mm"] - tcy))
    destino = mat_to_robot_xy(tcx, tcy, cfg)

    # 4. Una pieza por vez
    n_pila = 0
    for i, pieza in enumerate(piezas, 1):
        print(f"\nPieza {i}: ({pieza['x_mat_mm']:.1f}, {pieza['y_mat_mm']:.1f}) mm -> pila nivel {n_pila + 1}")
        desde = ctrl.pose_actual() or (pieza["x_mm"], pieza["y_mm"], cfg["z_safe_mm"])
        try:
            plan = plan_pick_place(desde[:2], pieza, destino, n_pila + 1, escena["obstaculos"], cfg)
        except ValueError as e:
            print(f"  {e} Se saltea la pieza.")
            continue
        problemas = validar_plan(plan, cfg)
        ok, msg = ctrl.plan_ik_ok(plan)            # el robot confirma que llega a todos los puntos
        if problemas or not ok:
            print("  Plan rechazado: " + "; ".join(problemas or [msg]) + ". Se saltea la pieza.")
            continue
        vias = sum(1 for w in plan if w.etiqueta.startswith("via"))
        i_toma = next(k for k, w in enumerate(plan) if w.accion == "tomar")
        ida = [(w.x, w.y) for w in plan[:i_toma + 1]]
        vuelta = [(w.x, w.y) for w in plan[i_toma:]]
        sobre = sorted({ob["tipo"] for ob in objetos_debajo(escena["obstaculos"], ida, cfg, con_pieza=False)
                        + objetos_debajo(escena["obstaculos"], vuelta, cfg)})
        print(f"  Plan: traslado a z={plan[0].z:.0f} mm ({'pasa por arriba de: ' + ', '.join(sobre) if sobre else 'no pasa por arriba de ningun objeto'}), "
              + (f"{vias} punto(s) via para rodear objetos" if vias else "camino directo"))
        dibujar_plan(plan, escena, cfg, debug_path, i)
        if ctrl.ejecutar(plan):
            n_pila += 1
        else:
            print("  No se pudo tomar la pieza. Se saltea.")

    # 5. Al terminar, el brazo se va fuera de la plancha (la misma postura que para sacar la foto)
    print(f"\nPila terminada: {n_pila} pieza(s).")
    ctrl.park_for_camera()
    return n_pila


# ---------------------------------------------------------------------------
# Camara, imagenes y chequeo del modelo
# ---------------------------------------------------------------------------
def grab_frame(cam_idx: int) -> np.ndarray:
    cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la camara {cam_idx}.")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    for _ in range(10):        # las primeras imagenes salen con mala exposicion
        cap.read()
    ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        raise RuntimeError("No se pudo capturar imagen de la camara.")
    return frame


def load_image(path: Path) -> np.ndarray:
    img = cv2.imread(str(path))
    if img is None:
        raise FileNotFoundError(f"No se pudo leer la imagen: {path}")
    return img


def check_dh_firmware(cfg: dict) -> None:
    """Pide al robot la cinematica directa con todas las articulaciones en 0 (no mueve el brazo)
    y la compara con lo que da el modelo DH del URDF."""
    from DobotTCP import Dobot
    bot = Dobot(cfg["robot_ip"], cfg["robot_port"])
    bot.Connect()
    try:
        resp = bot.PositiveKin(0, 0, 0, 0, 0, 0)
    finally:
        bot.Disconnect()
    p = cfg["urdf_dh_mm"]
    print(f"Robot (PositiveKin con q=0): {resp}")
    print(f"Modelo DH: X={-(p['d4'] + p['d6']):.2f} mm, Y=0.00 mm, Z={p['d1'] + p['a2'] + p['a3'] + p['d5']:.2f} mm")


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main() -> None:
    ap = argparse.ArgumentParser(description="Pick & Place Dobot Magician E6")
    ap.add_argument("--calibrate", action="store_true", help="Calibrar la camara (9 clics)")
    ap.add_argument("--live", action="store_true", help="Pick & place con el robot real")
    ap.add_argument("--dry-run", action="store_true", help="Prueba sin robot ni camara (mundo simulado)")
    ap.add_argument("--escena", default="con_objeto_extrano", help="Escena para --dry-run (ver escenas_prueba.py)")
    ap.add_argument("--sim", action="store_true", help="Contra el gemelo digital (127.0.0.1)")
    ap.add_argument("--check-dh", action="store_true", help="Comparar el modelo DH con el robot (no lo mueve)")
    ap.add_argument("--image", type=Path, help="Usar una foto guardada en vez de la camara")
    ap.add_argument("--speed", type=int, help="Velocidad en %%")
    args = ap.parse_args()

    cfg = cargar_config()
    if args.speed:
        cfg["speed_factor"] = args.speed
    calib_path = BASE_DIR / "calibration.json"
    bg_path = BASE_DIR / "mesa_vacia.png"

    if args.check_dh:
        check_dh_firmware(cfg)
        return

    if args.calibrate:
        calibrate_interactive(load_image(args.image) if args.image else grab_frame(cfg["camera_index"]), cfg, calib_path)
        return

    if args.dry_run:
        from escenas_prueba import MundoSimulado, geometria_prueba
        cfg = geometria_prueba(cfg)
        mundo = MundoSimulado(args.escena, cfg)
        with DobotController(cfg, dry_run=True, bot=mundo.bot()) as ctrl:
            n = correr(ctrl, mundo.foto, mundo.calib, cfg, debug_path=BASE_DIR / "debug_dry_run.png")
        print(f"Dry-run: pila={n}, choques={len(mundo.colisiones)}")
        mundo.dibujar(BASE_DIR / "debug_recorrido.png")
        return

    if args.sim:
        cfg = cfg_simulacion(cfg)
        cfg["robot_ip"] = "127.0.0.1"
        args.image = args.image or BASE_DIR / "virtual_cam.png"
        calib_path = BASE_DIR / "virtual_calibration.json"

    calib = load_calibration(calib_path)
    bg = load_image(bg_path) if (bg_path.exists() and not args.sim) else None
    foto = (lambda: load_image(args.image)) if args.image else (lambda: grab_frame(cfg["camera_index"]))

    if not (args.live or args.sim):
        imprimir_escena(detect_scene(foto(), calib, cfg, bg_image=bg, save_debug=BASE_DIR / "debug_live.png"), cfg)
        print("(Solo vision: revisar debug_live.png. Con --live mueve el robot.)")
        return

    if args.live and input(f"Mover el robot a {cfg['speed_factor']} % de velocidad? [s/N]: ").strip().lower() != "s":
        return
    with DobotController(cfg) as ctrl:
        correr(ctrl, foto, calib, cfg, bg_image=bg, mover_para_foto=not args.image)


if __name__ == "__main__":
    main()
