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
    "camera_index": 1,               # Indice de webcam (HD Pro Webcam C920)
    "q_home_deg": [90, -25, -85, 20, 90, 0],
    "q_park_deg": [8.0, -31.6, -145.0, 96.1, 90.0, 13.5],  # Fuera de la tabla para foto limpia
    "tool_rpy_deg": [180.0, 0.0, 0.0],
    "gripper_mode": "tool_do",       # "tool_do" (ES01 en muñeca) o "controller_do" (DO base)
    "vacuum_do": 1,
    "vacuum_di": 1,                  # ToolDI(1): 1 = vacio confirmado, 0 = sin vacio
    "use_vacuum_sensor": True,
    "vacuum_delay_s": 0.45,
    "max_stack_probe": 2,            # Niveles de altura a sondear (2->1) para detectar piezas apiladas
    "max_pick_retries": 3,           # Reintentos automaticos si ToolDI(1) == 0
    "retry_offsets_mm": [(0.0, 0.0), (0.0, 0.0), (4.0, 0.0), (-4.0, 0.0)],
    # Geometria zona calibrada de tabla DASA (0..30 cm x 0..41 cm = 300x410 mm)
    "mat_size_mm": (300.0, 410.0),
    # 4 esquinas de la grilla (0..30 cm x 0..41 cm): TL, TR, BR, BL
    "calib_pts_mm": [(0.0, 0.0), (300.0, 0.0), (300.0, 410.0), (0.0, 410.0)],
    "robot_occlusion_box_mm": None,
    "border_margin_mm": 8.0,
    "auto_detect_size": True,
    "detect_overlapped": True,
    "nominal_piece_mm": 40.0,        # Lado nominal de una pieza individual (mm)
    "min_piece_mm": 24.0,
    "max_piece_mm": 85.0,
    "mat_origin_robot_mm": (102.84, 111.11),
    "mat_rot_deg": -178.02,
    "mat_y_flip": True,
    "block_mm": 13.0,
    "target_square_mm": 40.0,
    "target_center_mat_mm": (270.0, 30.0),  # Esquina objetivo 4x4 cm dentro de 30x41 cm
    "staging_mat_mm": (170.0, 120.0),       # Punto temporal si hay 2+ piezas tapando la zona objetivo
    "z_table_mm": 73.2,              # Medido con GetPose() tocando la mesa (73.04 / 73.39 mm)
    "z_pick_offset_mm": 1.0,         # Compresion/holgura ventosa
    "z_place_clearance_mm": 2.0,
    "z_safe_mm": 180.0,
    "r_min_mm": 80.0,
    "r_max_mm": 470.0,
    "z_min_mm": 75.0,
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
    def ToolDI(self, idx): return ("No error", "1", f"ToolDI({idx})")
    def DI(self, idx): return ("No error", "1", f"DI({idx})")
    def RobotMode(self): return ("No error", "5", "RobotMode()")
    def GetPose(self, user=0, tool=0): return ("No error", "0.0,0.0,130.0,180.0,0.0,0.0", "GetPose()")
    def PositiveKin(self, *q): return ("No error: The command has been delivered successfully.", "-133.0,0.0,616.86,0.0,0.0,0.0", "PositiveKin()")
    def InverseKin(self, *p): return ("No error: The command has been delivered successfully.", "0,0,0,0,0,0", "InverseKin()")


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
        try:
            self.bot.SetWaitForMotion(True)
            self.bot.SetRaiseOnError(True)
            self.bot.ClearError()
            if not self.dry_run:
                time.sleep(0.3)
                if int(self.bot.RobotMode()[1]) == 4:
                    self.bot.EnableRobot()
            else:
                self.bot.EnableRobot()
            self.bot.SpeedFactor(int(self.cfg["speed_factor"]))
        except Exception:
            self.bot.Disconnect()
            self.bot = None
            raise
        return self

    def __exit__(self, *_exc):
        if self.bot is not None:
            try:
                if not self.dry_run:
                    try:
                        self.bot.ClearError()
                        time.sleep(0.2)
                    except Exception:
                        pass
                try:
                    self.vacuum(False)
                except Exception:
                    pass
                try:
                    self.bot.DisableRobot()
                except Exception:
                    pass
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

    def _z_pick(self, level: int = 1) -> float:
        return float(self.cfg["z_table_mm"] + level * self.cfg["block_mm"] - self.cfg["z_pick_offset_mm"])

    def _z_place(self, stack_idx: int) -> float:
        return float(self.cfg["z_table_mm"] + stack_idx * self.cfg["block_mm"] + self.cfg["z_place_clearance_mm"])

    def _move_joint(self, q_deg: list[float]) -> None:
        q = ",".join(f"{v:.2f}" for v in q_deg)
        self.bot.MovJ(f"joint={{{q}}}")

    def go_home(self) -> None:
        self._move_joint(self.cfg["q_home_deg"])

    def park_for_camera(self) -> None:
        if not self.dry_run:
            try:
                p = [float(v) for v in self.bot.GetPose()[1].split(",")]
                z_safe = float(self.cfg["z_safe_mm"])
                if p[2] < z_safe - 15.0:
                    self.bot.MovL(f"pose={{{p[0]:.2f},{p[1]:.2f},{z_safe:.2f},{p[3]:.2f},{p[4]:.2f},{p[5]:.2f}}}")
            except Exception:
                pass
        print("Moviendo brazo fuera de la tabla para captura limpia...")
        self._move_joint(self.cfg["q_park_deg"])
        if not self.dry_run:
            time.sleep(0.3)

    def _check_point_ik(self, x: float, y: float, z: float, rz_offset: float = 0.0) -> tuple[bool, str]:
        try:
            self.validate_pose(x, y, z)
        except ValueError as e:
            return False, str(e)
        if self.dry_run:
            return True, "OK"
        rx, ry, rz = self.cfg["tool_rpy_deg"]
        self.bot.SetRaiseOnError(False)
        try:
            resp = self.bot.InverseKin(
                round(x, 2), round(y, 2), round(z, 2),
                round(rx, 2), round(ry, 2), round(rz + rz_offset, 2),
            )
        finally:
            self.bot.SetRaiseOnError(True)
        ok = isinstance(resp, tuple) and str(resp[0]).startswith("No error")
        return ok, (str(resp[0]) if isinstance(resp, tuple) else str(resp))

    def check_plan_ik(self, blocks: list[dict], start_stack_idx: int = 0) -> list[dict]:
        """Pre-valida alcance y cinematica inversa (InverseKin) antes de mover el brazo."""
        z_safe = self.cfg["z_safe_mm"]
        z_pick = self._z_pick(1)
        tx, ty = mat_to_robot_xy(*self.cfg["target_center_mat_mm"], self.cfg)
        ok_blocks: list[dict] = []
        print("Pre-validacion InverseKin (sin mover el robot):")
        for idx, b in enumerate(blocks, 1):
            bx, by, ang = b["x_mm"], b["y_mm"], b["angle_deg"]
            z_place = self._z_place(start_stack_idx + len(ok_blocks) + 1)
            checks = [
                ("pick_safe", bx, by, z_safe, 0.0),
                ("pick", bx, by, z_pick, ang),
                ("place_safe", tx, ty, z_safe, 0.0),
                ("place", tx, ty, z_place, 0.0),
            ]
            err_msg = None
            for label, x, y, z, rz_off in checks:
                ok, msg = self._check_point_ik(x, y, z, rz_off)
                if not ok:
                    err_msg = f"{label} ({x:.1f},{y:.1f},{z:.1f}): {msg}"
                    break
            if err_msg is None:
                ok_blocks.append(b)
                print(f"  [OK] P{idx}: pick=({bx:.1f}, {by:.1f}, {z_pick:.1f}) -> stack=({tx:.1f}, {ty:.1f}, {z_place:.1f}) mm")
            else:
                print(f"  [OMITIDA] P{idx}: {err_msg}")
        return ok_blocks

    def vacuum(self, on: bool) -> None:
        val = 1 if on else 0
        if self.cfg["gripper_mode"] == "tool_do":
            self.bot.ToolDO(self.cfg["vacuum_do"], val)
        else:
            self.bot.DO(self.cfg["vacuum_do"], val)
        if not self.dry_run:
            time.sleep(self.cfg["vacuum_delay_s"])

    def has_vacuum(self) -> bool:
        """Lee el presostato de la ventosa (ToolDI(1) == 1 cuando hay vacio real)."""
        if self.dry_run or not self.cfg.get("use_vacuum_sensor", True):
            return True
        if self.cfg["gripper_mode"] == "tool_do":
            resp = self.bot.ToolDI(self.cfg.get("vacuum_di", 1))
        else:
            resp = self.bot.DI(self.cfg.get("vacuum_di", 1))
        return isinstance(resp, tuple) and str(resp[1]).strip() == "1"

    def pick_piece(self, bx: float, by: float, ang: float, max_level: int | None = None) -> tuple[bool, int]:
        """Agarra una pieza sondeando altura (apiladas) y verificando vacio con reintentos."""
        h = self.cfg["block_mm"]
        z_safe = self.cfg["z_safe_mm"]
        use_sensor = (not self.dry_run) and self.cfg.get("use_vacuum_sensor", True)
        if not use_sensor:
            z_pick = self._z_pick(1)
            self.bot.MovJ(self._pose_str(bx, by, z_safe))
            self.bot.MovL(self._pose_str(bx, by, z_pick, ang))
            self.vacuum(True)
            self.bot.MovL(self._pose_str(bx, by, z_safe, ang))
            return True, 1

        top_level = max(1, int(max_level if max_level is not None else self.cfg.get("max_stack_probe", 2)))
        max_retries = max(1, int(self.cfg.get("max_pick_retries", 3)))
        offsets = self.cfg.get("retry_offsets_mm", [(0.0, 0.0)])

        self.bot.MovJ(self._pose_str(bx, by, z_safe))
        for attempt in range(1, max_retries + 1):
            dx, dy = offsets[min(attempt - 1, len(offsets) - 1)]
            extra_z = 1.0 if attempt >= 2 else 0.0
            px, py = bx + dx, by + dy
            if attempt > 1:
                print(f"  [Reintento {attempt}/{max_retries}] en ({px:.1f}, {py:.1f}) mm (extra_z={extra_z:.1f} mm)...")
                self.bot.MovJ(self._pose_str(px, py, z_safe))

            # Descenso fino cada ~4.5 mm desde nivel superior hasta nivel 1 (maneja piezas apiladas Y inclinadas)
            z_top = self._z_pick(top_level)
            z_bot = self._z_pick(1) - extra_z
            n_steps = max(2, int(np.ceil((z_top - z_bot) / 4.5)) + 1)
            z_levels = np.linspace(z_top, z_bot, n_steps)

            grabbed_z = None
            self.vacuum(True)
            for z_lvl in z_levels:
                try:
                    self.bot.MovL(self._pose_str(px, py, float(z_lvl), ang))
                except RuntimeError as e:
                    if "COLLISION" in str(e).upper():
                        print(f"  -> Contacto/colision detectado en z={z_lvl:.1f} mm: recuperando suavemente...")
                        self.bot.ClearError()
                        time.sleep(0.3)
                        if int(self.bot.RobotMode()[1]) == 4:
                            self.bot.EnableRobot()
                        time.sleep(0.35)
                        if self.has_vacuum():
                            grabbed_z = float(z_lvl)
                        break
                    raise
                time.sleep(0.25)
                if self.has_vacuum():
                    z_lift = min(z_safe, float(z_lvl) + 20.0)
                    self.bot.MovL(self._pose_str(px, py, z_lift, ang))
                    if self.has_vacuum():
                        grabbed_z = float(z_lvl)
                        break
                    print(f"  -> Vacio perdido al despegar en z={z_lvl:.1f} mm. Reintentando...")
                    self.vacuum(False)
                    break

            if grabbed_z is not None:
                self.bot.MovL(self._pose_str(px, py, z_safe, ang))
                height_above_table = grabbed_z + self.cfg["z_pick_offset_mm"] - self.cfg["z_table_mm"]
                grabbed_level = max(1, int(round(height_above_table / h)))
                if grabbed_level > 1:
                    print(f"  -> ¡Detectada pieza APILADA en z={grabbed_z:.1f} mm (nivel ~{grabbed_level})! Queda pieza debajo.")
                return True, grabbed_level

            print(f"  -> [Intento {attempt}/{max_retries}] Sin vacio detectado (ToolDI({self.cfg.get('vacuum_di', 1)})=0).")
            self.vacuum(False)
            self.bot.MovL(self._pose_str(px, py, z_safe, ang))

        print(f"  -> No se pudo agarrar la pieza en ({bx:.1f}, {by:.1f}) tras {max_retries} intentos.")
        return False, 0

    def place_piece(self, tx: float, ty: float, stack_idx: int) -> None:
        z_safe = self.cfg["z_safe_mm"]
        z_place = self._z_place(stack_idx)
        self.bot.MovJ(self._pose_str(tx, ty, z_safe))
        self.bot.MovL(self._pose_str(tx, ty, z_place))
        self.vacuum(False)
        self.bot.MovL(self._pose_str(tx, ty, z_safe))

    def stack_blocks(self, blocks: list[dict], start_stack_idx: int = 0, rescan_roi_fn=None) -> tuple[int, bool]:
        """Apila bloques; maneja apiladas (re-agarre), superpuestas (ROI rapido sin salir del plano) y zona objetivo."""
        z_pick = self._z_pick(1)
        tcx, tcy = self.cfg["target_center_mat_mm"]
        tx, ty = mat_to_robot_xy(tcx, tcy, self.cfg)
        sx, sy = mat_to_robot_xy(*self.cfg.get("staging_mat_mm", (170.0, 120.0)), self.cfg)
        n_in_target = sum(1 for b in blocks if b.get("in_target_zone"))
        stack_idx = start_stack_idx
        needs_rescan = False

        if start_stack_idx == 0:
            self.go_home()
        queue = list(blocks)
        idx = 0
        while idx < len(queue):
            b = queue[idx]
            idx += 1
            bx, by, ang = b["x_mm"], b["y_mm"], b["angle_deg"]
            xm, ym = b["x_mat_mm"], b["y_mat_mm"]
            is_ov = bool(b.get("overlapped", False))
            in_tgt = bool(b.get("in_target_zone", False))
            probe_lvl = self.cfg.get("max_stack_probe", 2)
            while True:
                z_place_next = self._z_place(stack_idx + 1)
                tag = " [EN OBJETIVO]" if in_tgt else (" [SUPERPUESTA]" if is_ov else "")
                print(f"[Bloque {idx}/{len(queue)}{tag}] Pick ({bx:.1f}, {by:.1f}, z~{z_pick:.1f}) -> Stack #{stack_idx + 1} ({tx:.1f}, {ty:.1f}, {z_place_next:.1f}) mm")
                ok, picked_lvl = self.pick_piece(bx, by, ang, max_level=probe_lvl)
                if not ok:
                    break
                # Si habia varias piezas (o apiladas/superpuestas) tapando la zona objetivo, despejar primero a staging
                if in_tgt and (n_in_target > 1 or is_ov or picked_lvl > 1):
                    print(f"  -> Zona objetivo obstruida por multiples piezas: apartando pieza a punto temporal ({sx:.1f}, {sy:.1f}) mm y re-escaneando...")
                    self.place_piece(sx, sy, 1)
                    needs_rescan = True
                    break
                stack_idx += 1
                self.place_piece(tx, ty, stack_idx)
                if is_ov:
                    # Si la superposicion esta lejos de la zona objetivo (>110 mm), re-escanear ROI local sin salir del plano
                    if rescan_roi_fn is not None and np.hypot(xm - tcx, ym - tcy) > 110.0:
                        print(f"  -> Re-escaneo rapido por ROI en ({xm:.0f}, {ym:.0f}) mm sin retirar el brazo...")
                        sub_blocks = rescan_roi_fn(xm, ym)
                        if sub_blocks:
                            sub_ok = self.check_plan_ik(sub_blocks, start_stack_idx=stack_idx)
                            for sb in reversed(sub_ok):
                                queue.insert(idx, sb)
                        break
                    print("  -> Pieza superior retirada cerca de zona objetivo: retirando brazo para re-escaneo completo.")
                    needs_rescan = True
                    break
                if picked_lvl > 1:
                    print(f"  -> Volviendo a ({bx:.1f}, {by:.1f}) a buscar la pieza inferior (nivel {picked_lvl - 1})...")
                    probe_lvl = picked_lvl - 1
                    continue
                break
            if needs_rescan:
                break
        if self.dry_run:
            self.go_home()
        return stack_idx, needs_rescan


def check_dh_firmware(cfg: dict, dry_run: bool) -> None:
    """Consulta PositiveKin(0,0,0,0,0,0) sin mover el brazo para verificar el URDF."""
    if dry_run:
        resp = MockDobot().PositiveKin(0, 0, 0, 0, 0, 0)
    else:
        from DobotTCP import Dobot
        bot = Dobot(cfg["robot_ip"], cfg["robot_port"])
        bot.Connect()
        try:
            resp = bot.PositiveKin(0, 0, 0, 0, 0, 0)
        finally:
            bot.Disconnect()
    pose_str = resp[1] if isinstance(resp, tuple) and len(resp) > 1 else str(resp)
    nums = [float(x) for x in re.findall(r"[-+]?\d*\.\d+|[-+]?\d+", pose_str)]
    p = cfg["urdf_dh_mm"]
    z_urdf = p["d1"] + p["a2"] + p["a3"] + p["d5"]
    x_urdf = -(p["d4"] + p["d6"])
    print(f"PositiveKin(0..0) respuesta: {resp}")
    print(f"URDF teorico (Link6 en q=0): X={x_urdf:.2f} mm, Y=0.00 mm, Z={z_urdf:.2f} mm (vals={nums[:6]})")


def load_image(path: Path) -> np.ndarray:
    img = cv2.imread(str(path))
    if img is None:
        raise FileNotFoundError(f"No se pudo leer la imagen: {path}")
    return img


def grab_frame(cam_idx: int) -> np.ndarray:
    cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir la camara {cam_idx}.")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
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
    ap.add_argument("--sim", action="store_true", help="Atajo para correr contra el gemelo digital local (127.0.0.1)")
    ap.add_argument("--reset", action="store_true", help="Con --sim, resetea piezas y robot antes de correr")
    ap.add_argument("--ip", type=str, default=CFG["robot_ip"], help="IP del Dobot o gemelo digital (127.0.0.1)")
    ap.add_argument("--port", type=int, default=CFG["robot_port"], help="Puerto TCP Dashboard (default 29999)")
    ap.add_argument("--calib", type=Path, help="Ruta a calibration.json (default: calibration.json local)")
    ap.add_argument("--image", type=Path, help="Foto guardada para probar vision sin camara")
    ap.add_argument("--bg-image", type=Path, help="Foto de mesa vacia (para --method background_diff)")
    ap.add_argument("--method", choices=["adaptive_contour", "background_diff", "hsv_color"], default="adaptive_contour")
    ap.add_argument("--gripper", choices=["tool_do", "controller_do"], default=CFG["gripper_mode"])
    ap.add_argument("--speed", type=int, default=CFG["speed_factor"])
    ap.add_argument("--auto", action="store_true", help="No pedir confirmacion antes de mover en --live")
    ap.add_argument("--no-park", action="store_true", help="No mover brazo a q_park_deg antes de capturar foto")
    args = ap.parse_args()

    base_dir = Path(__file__).resolve().parent
    cfg = dict(CFG)
    if args.sim or args.dry_run:
        cfg["mat_size_mm"] = (200.0, 260.0)
        cfg["calib_pts_mm"] = [(0.0, 0.0), (200.0, 0.0), (200.0, 260.0), (0.0, 260.0)]
        cfg["robot_occlusion_box_mm"] = None
        cfg["mat_origin_robot_mm"] = (150.0, -130.0)
        cfg["mat_rot_deg"] = 0.0
        cfg["mat_y_flip"] = False
        cfg["z_table_mm"] = 0.0
        cfg["z_safe_mm"] = 130.0
        cfg["r_max_mm"] = 440.0
        cfg["z_min_mm"] = 5.0
        cfg["block_mm"] = 20.0
        cfg["nominal_piece_mm"] = 20.0
        cfg["min_piece_mm"] = 12.0
        cfg["use_vacuum_sensor"] = False
        cfg["detect_overlapped"] = False
        cfg["target_center_mat_mm"] = (175.0, 25.0)
    if args.sim:
        args.ip, args.live, args.auto = "127.0.0.1", True, True
        args.image = args.image or (base_dir / "virtual_cam.png")
        args.calib = args.calib or (base_dir / "virtual_calibration.json")
        if args.reset:
            import socket
            with socket.create_connection((args.ip, args.port), timeout=3.0) as s:
                s.sendall(b"ResetTwin()\n")
                s.recv(256)
    cfg["robot_ip"] = args.ip
    cfg["robot_port"] = args.port
    cfg["gripper_mode"] = args.gripper
    cfg["speed_factor"] = args.speed
    calib_path = args.calib if args.calib is not None else (base_dir / "calibration.json")
    if args.method == "background_diff" and args.bg_image is None:
        print("[Aviso] --method background_diff sin --bg-image; usando adaptive_contour.")

    if args.check_dh:
        check_dh_firmware(cfg, dry_run=args.dry_run)
        return

    if args.calibrate:
        img = load_image(args.image) if args.image else grab_frame(cfg["camera_index"])
        calibrate_interactive(img, cfg, calib_path)
        print(f"Calibracion guardada en {calib_path}")
        return

    if args.dry_run:
        img, H, gt = make_synthetic_scene(cfg)
        blocks = detect_blocks(img, H, cfg, method=args.method, save_debug=base_dir / "debug_dry_run.png")
        errs = [min(float(np.hypot(b["x_mm"] - g["x_mm"], b["y_mm"] - g["y_mm"])) for g in gt) for b in blocks]
        err_msg = f"error medio = {np.mean(errs):.2f} mm (max {np.max(errs):.2f} mm)" if errs else "sin detecciones"
        print(f"Dry-run vision: {len(blocks)}/{len(gt)} cubos detectados | {err_msg}")
        with DobotController(cfg, dry_run=True) as ctrl:
            ctrl.stack_blocks(blocks)
            print(f"Dry-run Dobot OK ({len(ctrl.bot.log)} comandos ejecutados, 0 errores).")
        return

    def capture_and_detect(allow_empty: bool = False, exclude_target: bool = False, roi_mat_mm=None) -> list[dict]:
        img = load_image(args.image) if args.image else grab_frame(cfg["camera_index"])
        bg = load_image(args.bg_image) if args.bg_image else None
        H = load_calibration(calib_path)
        blocks = detect_blocks(
            img, H, cfg, method=args.method, bg_image=bg,
            save_debug=base_dir / "debug_live.png", exclude_target=exclude_target, roi_mat_mm=roi_mat_mm,
        )
        print(f"Detectadas {len(blocks)} piezas:")
        for i, b in enumerate(blocks, 1):
            tags = []
            if b.get("in_target_zone"):
                tags.append("EN ZONA OBJETIVO")
            if b.get("overlapped"):
                tags.append("SUPERPUESTA")
            tag_str = f" [{', '.join(tags)}]" if tags else ""
            print(
                f"  P{i}{tag_str}: tamano={b['width_mm']:.1f}x{b['height_mm']:.1f} mm "
                f"(lado~{b['size_mm']:.1f} mm) | mat=({b['x_mat_mm']:.1f}, {b['y_mat_mm']:.1f}) mm | "
                f"robot=({b['x_mm']:.1f}, {b['y_mm']:.1f}) mm | ang={b['angle_deg']:.1f} deg"
            )
        if not blocks and not allow_empty:
            raise RuntimeError("No se detectaron piezas en la tabla. Revisa debug_live.png.")
        return blocks

    if args.live:
        use_park = args.image is None and not args.sim and not args.no_park
        max_scans = 8 if (args.image is None and not args.sim) else 1
        with DobotController(cfg, dry_run=False) as ctrl:
            stack_idx = 0
            for scan in range(1, max_scans + 1):
                if use_park:
                    ctrl.park_for_camera()
                # Solo excluir zona objetivo una vez que ya empezamos a apilar la torre alli
                blocks = capture_and_detect(allow_empty=(scan > 1), exclude_target=(stack_idx > 0 or args.sim))
                if not blocks:
                    print(f"Mesa vacia tras {stack_idx} piezas apiladas. Ciclo completo.")
                    break
                reachable = ctrl.check_plan_ik(blocks, start_stack_idx=stack_idx)
                if not reachable:
                    print("Ninguna pieza restante es alcanzable segun InverseKin. Finalizando.")
                    break
                if scan == 1 and not args.auto:
                    ans = input(f"Confirmar ejecucion en Dobot real ({len(reachable)}/{len(blocks)} piezas)? [s/N]: ")
                    if ans.strip().lower() != "s":
                        print("Cancelado.")
                        return
                roi_cb = (
                    (lambda xm, ym: capture_and_detect(
                        allow_empty=True, exclude_target=True,
                        roi_mat_mm=(xm - 75.0, ym - 75.0, xm + 75.0, ym + 75.0),
                    ))
                    if (args.image is None and not args.sim) else None
                )
                stack_idx, needs_rescan = ctrl.stack_blocks(reachable, start_stack_idx=stack_idx, rescan_roi_fn=roi_cb)
                if not needs_rescan:
                    break
            if use_park:
                ctrl.park_for_camera()
    else:
        capture_and_detect()


if __name__ == "__main__":
    main()
