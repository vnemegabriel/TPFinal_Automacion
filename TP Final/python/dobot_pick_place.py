"""Control completo Pick & Place para Dobot Magician E6 (Parte 3 + Lab)."""
from __future__ import annotations
import argparse
import re
import time
from pathlib import Path
import cv2
import numpy as np
from vision import calibrate_interactive, detect_blocks, load_calibration, make_synthetic_scene, mat_to_robot_xy

# === CONFIGURACION CENTRAL (ajustar en laboratorio) ===
CFG = {
    "robot_ip": "192.168.5.1",
    "robot_port": 29999,
    "speed_factor": 20,              # % velocidad inicial segura
    "camera_index": 2,               # Indice de webcam (ver TestOpenCV.py)
    "q_home_deg": [90, -25, -85, 20, 90, 0],
    "tool_rpy_deg": [180.0, 0.0, 0.0],
    "gripper_mode": "tool_do",       # "tool_do" (ES01 en muñeca) o "controller_do" (DO base)
    "vacuum_do": 1,
    "vacuum_delay_s": 0.45,
    # Geometria mesa de corte, cubos 2x2x2 cm y cuadrado objetivo 4x4 cm
    "mat_size_mm": (200.0, 260.0),
    "mat_origin_robot_mm": (150.0, -130.0),
    "mat_rot_deg": 0.0,
    "block_mm": 20.0,
    "target_square_mm": 40.0,
    "target_center_mat_mm": (175.0, 25.0),  # Esquina de 4x4 cm dentro de la mesa
    "z_table_mm": 0.0,               # Ajustar con palpado real del TCP en la mesa
    "z_pick_offset_mm": 1.0,         # Compresion/holgura ventosa
    "z_place_clearance_mm": 2.0,
    "z_safe_mm": 130.0,
    "r_min_mm": 80.0,
    "r_max_mm": 440.0,
    "z_min_mm": 5.0,
    "hsv_lower": [0, 80, 80],
    "hsv_upper": [179, 255, 255],
    # Parametros DH oficiales del URDF me6_robot.urdf (mm)
    "urdf_dh_mm": {"d1": 166.8, "a2": 189.06, "a3": 160.0, "d4": 86.0, "d5": 101.0, "d6": 47.0},
}


class MockDobot:
    """Simulador minimo con la misma interfaz que DobotTCP.Dobot para --dry-run."""
    def __init__(self):
        self.log: list[str] = []

    def _rec(self, cmd: str) -> str:
        self.log.append(cmd)
        return "0,{},OK;"

    def Connect(self): return self._rec("Connect()")
    def ClearError(self): return self._rec("ClearError()")
    def EnableRobot(self): return self._rec("EnableRobot()")
    def DisableRobot(self): return self._rec("DisableRobot()")
    def Disconnect(self): return self._rec("Disconnect()")
    def SpeedFactor(self, v): return self._rec(f"SpeedFactor({v})")
    def SetWaitForMotion(self, v): return self._rec(f"SetWaitForMotion({v})")
    def SetRaiseOnError(self, v): return self._rec(f"SetRaiseOnError({v})")
    def MovJ(self, target): return self._rec(f"MovJ({target})")
    def MovL(self, target): return self._rec(f"MovL({target})")
    def ToolDO(self, idx, val): return self._rec(f"ToolDO({idx},{val})")
    def DO(self, idx, val): return self._rec(f"DO({idx},{val})")
    def PositiveKin(self, *q): return "0,{-133.0,0.0,616.86,0.0,0.0,0.0},PositiveKin();"


class DobotController:
    def __init__(self, cfg: dict, dry_run: bool = False):
        self.cfg = cfg
        self.dry_run = dry_run
        self.bot = None

    def __enter__(self):
        if self.dry_run:
            self.bot = MockDobot()
        else:
            from DobotTCP import Dobot
            self.bot = Dobot(self.cfg["robot_ip"], self.cfg["robot_port"])
        self.bot.Connect()
        self.bot.SetWaitForMotion(True)
        self.bot.SetRaiseOnError(True)
        self.bot.ClearError()
        self.bot.EnableRobot()
        self.bot.SpeedFactor(int(self.cfg["speed_factor"]))
        return self

    def __exit__(self, *_exc):
        if self.bot is not None:
            try:
                self.vacuum(False)
                self.bot.DisableRobot()
            finally:
                self.bot.Disconnect()

    def validate_pose(self, x: float, y: float, z: float) -> None:
        r = float(np.hypot(x, y))
        if not (self.cfg["r_min_mm"] <= r <= self.cfg["r_max_mm"] and z >= self.cfg["z_min_mm"]):
            raise ValueError(f"Pose fuera de limites seguros: ({x:.1f}, {y:.1f}, {z:.1f}) mm, r={r:.1f} mm")

    def _pose_str(self, x: float, y: float, z: float, rz_offset: float = 0.0) -> str:
        self.validate_pose(x, y, z)
        rx, ry, rz = self.cfg["tool_rpy_deg"]
        return f"pose={{{x:.2f},{y:.2f},{z:.2f},{rx:.2f},{ry:.2f},{rz + rz_offset:.2f}}}"

    def go_home(self) -> None:
        q = ",".join(f"{v:.2f}" for v in self.cfg["q_home_deg"])
        self.bot.MovJ(f"joint={{{q}}}")

    def vacuum(self, on: bool) -> None:
        val = 1 if on else 0
        if self.cfg["gripper_mode"] == "tool_do":
            self.bot.ToolDO(self.cfg["vacuum_do"], val)
        else:
            self.bot.DO(self.cfg["vacuum_do"], val)
        if not self.dry_run:
            time.sleep(self.cfg["vacuum_delay_s"])

    def stack_blocks(self, blocks: list[dict]) -> None:
        h = self.cfg["block_mm"]
        z_safe = self.cfg["z_safe_mm"]
        z_pick = self.cfg["z_table_mm"] + h - self.cfg["z_pick_offset_mm"]
        tx, ty = mat_to_robot_xy(*self.cfg["target_center_mat_mm"], self.cfg)

        self.go_home()
        for i, b in enumerate(blocks, 1):
            bx, by, ang = b["x_mm"], b["y_mm"], b["angle_deg"]
            z_place = self.cfg["z_table_mm"] + i * h + self.cfg["z_place_clearance_mm"]
            print(f"[Bloque {i}/3] Pick ({bx:.1f}, {by:.1f}, {z_pick:.1f}) -> Stack ({tx:.1f}, {ty:.1f}, {z_place:.1f}) mm")
            self.bot.MovJ(self._pose_str(bx, by, z_safe))
            self.bot.MovL(self._pose_str(bx, by, z_pick, ang))
            self.vacuum(True)
            self.bot.MovL(self._pose_str(bx, by, z_safe, ang))
            self.bot.MovJ(self._pose_str(tx, ty, z_safe))
            self.bot.MovL(self._pose_str(tx, ty, z_place))
            self.vacuum(False)
            self.bot.MovL(self._pose_str(tx, ty, z_safe))
        self.go_home()


def check_dh_firmware(cfg: dict, dry_run: bool) -> None:
    """Consulta PositiveKin(0,0,0,0,0,0) sin mover el brazo para verificar el URDF."""
    if dry_run:
        resp = MockDobot().PositiveKin(0, 0, 0, 0, 0, 0)
    else:
        from DobotTCP import Dobot
        bot = Dobot(cfg["robot_ip"], cfg["robot_port"])
        bot.Connect()
        try:
            resp = str(bot.PositiveKin(0, 0, 0, 0, 0, 0))
        finally:
            bot.Disconnect()
    nums = [float(x) for x in re.findall(r"[-+]?\d*\.\d+|[-+]?\d+", resp)]
    p = cfg["urdf_dh_mm"]
    z_urdf = p["d1"] + p["a2"] + p["a3"] + p["d5"]
    x_urdf = -(p["d4"] + p["d6"])
    print(f"PositiveKin(0..0) respuesta: {resp}")
    print(f"URDF teorico (Link6 en q=0): X={x_urdf:.2f} mm, Y=0.00 mm, Z={z_urdf:.2f} mm (vals={nums[1:7]})")


def grab_frame(cam_idx: int) -> np.ndarray:
    cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la camara {cam_idx}.")
    for _ in range(10):
        cap.read()
    ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        raise RuntimeError("No se pudo capturar imagen de la camara.")
    return frame


def main() -> None:
    ap = argparse.ArgumentParser(description="Pick & Place Dobot Magician E6 (3 cubos 2x2x2 cm -> zona 4x4 cm)")
    ap.add_argument("--dry-run", action="store_true", help="Prueba offline con imagen sintetica y MockDobot")
    ap.add_argument("--calibrate", action="store_true", help="Calibra homografia haciendo click en 4 esquinas")
    ap.add_argument("--check-dh", action="store_true", help="Verifica URDF contra PositiveKin sin mover el robot")
    ap.add_argument("--live", action="store_true", help="Ejecucion real con camara y Dobot Magician E6")
    ap.add_argument("--ip", type=str, default=CFG["robot_ip"], help="IP del Dobot o gemelo digital (127.0.0.1)")
    ap.add_argument("--port", type=int, default=CFG["robot_port"], help="Puerto TCP Dashboard (default 29999)")
    ap.add_argument("--calib", type=Path, help="Ruta a calibration.json (default: calibration.json local)")
    ap.add_argument("--image", type=Path, help="Foto guardada para probar vision sin camara")
    ap.add_argument("--bg-image", type=Path, help="Foto de mesa vacia (para --method background_diff)")
    ap.add_argument("--method", choices=["adaptive_contour", "background_diff", "hsv_color"], default="adaptive_contour")
    ap.add_argument("--gripper", choices=["tool_do", "controller_do"], default=CFG["gripper_mode"])
    ap.add_argument("--speed", type=int, default=CFG["speed_factor"])
    ap.add_argument("--auto", action="store_true", help="No pedir confirmacion antes de mover en --live")
    args = ap.parse_args()

    CFG["robot_ip"] = args.ip
    CFG["robot_port"] = args.port
    CFG["gripper_mode"] = args.gripper
    CFG["speed_factor"] = args.speed
    base_dir = Path(__file__).resolve().parent
    calib_path = args.calib if args.calib is not None else (base_dir / "calibration.json")

    if args.check_dh:
        check_dh_firmware(CFG, dry_run=args.dry_run)
        return

    if args.calibrate:
        img = cv2.imread(str(args.image)) if args.image else grab_frame(CFG["camera_index"])
        calibrate_interactive(img, CFG, calib_path)
        print(f"Calibracion guardada en {calib_path}")
        return

    if args.dry_run:
        img, H, gt = make_synthetic_scene(CFG)
        blocks = detect_blocks(img, H, CFG, method=args.method, save_debug=base_dir / "debug_dry_run.png")
        errs = [np.hypot(b["x_mm"] - g["x_mm"], b["y_mm"] - g["y_mm"]) for b, g in zip(blocks, gt)]
        print(f"Dry-run vision: {len(blocks)}/3 cubos detectados | error medio = {np.mean(errs):.2f} mm (max {np.max(errs):.2f} mm)")
        with DobotController(CFG, dry_run=True) as ctrl:
            ctrl.stack_blocks(blocks)
            print(f"Dry-run Dobot OK ({len(ctrl.bot.log)} comandos ejecutados, 0 errores).")
        return

    img = cv2.imread(str(args.image)) if args.image else grab_frame(CFG["camera_index"])
    bg = cv2.imread(str(args.bg_image)) if args.bg_image else None
    H = load_calibration(calib_path)
    blocks = detect_blocks(img, H, CFG, method=args.method, bg_image=bg, save_debug=base_dir / "debug_live.png")
    print(f"Detectados {len(blocks)} bloques:", blocks)
    if len(blocks) != 3:
        raise RuntimeError(f"Se esperaban 3 bloques y se detectaron {len(blocks)}. Revisa debug_live.png.")

    if args.live:
        if not args.auto and input("Confirmar ejecucion en Dobot real? [s/N]: ").strip().lower() != "s":
            print("Cancelado.")
            return
        with DobotController(CFG, dry_run=False) as ctrl:
            ctrl.stack_blocks(blocks)


if __name__ == "__main__":
    main()
