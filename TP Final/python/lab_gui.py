"""lab_gui.py — GUI minimal (Tkinter) para seteo rapido, calibracion y ejecucion en el laboratorio."""
from __future__ import annotations

import json
import math
import re
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

import cv2
from DobotTCP import Dobot

from dobot_pick_place import CFG, DobotController, grab_frame
from vision import calibrate_interactive, detect_blocks, load_calibration

BASE_DIR = Path(__file__).resolve().parent
LAB_CFG_PATH = BASE_DIR / "lab_config.json"
CALIB_PATH = BASE_DIR / "calibration.json"


def _parse_floats(resp: object) -> list[float]:
    return [float(x) for x in re.findall(r"[-+]?\d*\.\d+|[-+]?\d+", str(resp))]


def _query_dobot(ip: str, port: int, fn):
    bot = Dobot(ip, port)
    bot.SetDebugLevel(0)
    bot.SetRaiseOnError(True)
    bot.Connect()
    try:
        return fn(bot)
    finally:
        bot.Disconnect()


class LabGUI(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("Dobot Magician E6 — Seteo Rapido Lab")
        self.geometry("690x640")
        self.cfg = dict(CFG)
        if LAB_CFG_PATH.exists():
            self.cfg.update(json.loads(LAB_CFG_PATH.read_text(encoding="utf-8")))
        self.vars: dict[str, tk.StringVar] = {}
        self._build_ui()
        self._log("Listo. Tip: usa modo Drag en el Dobot para palpar Z_TABLE y esquinas de la plancha.")

    def _add_field(self, parent, row: int, col: int, label: str, key: str, val: object, width: int = 11) -> None:
        tk.Label(parent, text=label).grid(row=row, column=col * 2, sticky="e", padx=4, pady=3)
        v = tk.StringVar(value=str(val))
        self.vars[key] = v
        tk.Entry(parent, textvariable=v, width=width).grid(row=row, column=col * 2 + 1, sticky="w", padx=4, pady=3)

    def _build_ui(self) -> None:
        # 1. Conexion y modo
        f1 = ttk.LabelFrame(self, text="1. Conexion y Modo", padding=6)
        f1.pack(fill="x", padx=8, pady=4)
        self._add_field(f1, 0, 0, "IP:", "robot_ip", self.cfg["robot_ip"], 13)
        self._add_field(f1, 0, 1, "Puerto:", "robot_port", self.cfg["robot_port"], 7)
        self._add_field(f1, 0, 2, "Vel %:", "speed_factor", 10, 5)
        self._add_field(f1, 1, 0, "Camara:", "camera_index", self.cfg["camera_index"], 5)
        self._add_field(f1, 1, 1, "Gripper:", "gripper_mode", self.cfg["gripper_mode"], 11)
        self._add_field(f1, 1, 2, "Metodo:", "method", "adaptive_contour", 15)
        bf = tk.Frame(f1)
        bf.grid(row=0, column=6, rowspan=2, padx=6)
        ttk.Button(bf, text="Lab (192.168.5.1)", command=lambda: self.vars["robot_ip"].set("192.168.5.1")).pack(fill="x", pady=1)
        ttk.Button(bf, text="Gemelo (127.0.0.1)", command=lambda: self.vars["robot_ip"].set("127.0.0.1")).pack(fill="x", pady=1)

        # 2. Geometria de la mesa y piezas
        f2 = ttk.LabelFrame(self, text="2. Geometria Mesa y Piezas (mm / deg)", padding=6)
        f2.pack(fill="x", padx=8, pady=4)
        ox, oy = self.cfg["mat_origin_robot_mm"]
        tx, ty = self.cfg["target_center_mat_mm"]
        mw, mh = self.cfg["mat_size_mm"]
        self._add_field(f2, 0, 0, "Z mesa:", "z_table_mm", self.cfg["z_table_mm"])
        self._add_field(f2, 0, 1, "Z safe:", "z_safe_mm", self.cfg["z_safe_mm"])
        self._add_field(f2, 0, 2, "Pieza (mm):", "block_mm", self.cfg["block_mm"])
        self._add_field(f2, 1, 0, "Origen X:", "ox", ox)
        self._add_field(f2, 1, 1, "Origen Y:", "oy", oy)
        self._add_field(f2, 1, 2, "Rot plancha:", "mat_rot_deg", self.cfg["mat_rot_deg"])
        self._add_field(f2, 2, 0, "Plancha W:", "mw", mw)
        self._add_field(f2, 2, 1, "Plancha H:", "mh", mh)
        self._add_field(f2, 2, 2, "Obj (x,y):", "target_xy", f"{tx},{ty}")

        # 3. Acciones rapidas de palpado (sin mover motores)
        f3 = ttk.LabelFrame(self, text="3. Chequeo y Palpado (sin habilitar motores)", padding=6)
        f3.pack(fill="x", padx=8, pady=4)
        btns_palp = [
            ("Check DH", self.on_check_dh),
            ("Leer Pose (GetPose)", self.on_read_pose),
            ("Fijar Z mesa", self.on_set_z_table),
            ("Fijar Origen (0,0)", self.on_set_origin),
            ("Fijar Eje +X (W,0)", self.on_set_x_axis),
            ("Vacio ON", lambda: self.on_vacuum(True)),
            ("Vacio OFF", lambda: self.on_vacuum(False)),
            ("Guardar Config", self.on_save_cfg),
        ]
        for i, (txt, cmd) in enumerate(btns_palp):
            ttk.Button(f3, text=txt, command=cmd).grid(row=i // 4, column=i % 4, sticky="ew", padx=3, pady=3)
        for c in range(4):
            f3.columnconfigure(c, weight=1)

        # 4. Vision y ejecucion
        f4 = ttk.LabelFrame(self, text="4. Vision y Ejecucion Pick & Place", padding=6)
        f4.pack(fill="x", padx=8, pady=4)
        ttk.Button(f4, text="Calibrar Camara (4 clicks)", command=self.on_calibrate).pack(side="left", expand=True, fill="x", padx=3)
        ttk.Button(f4, text="Probar Vision (sin mover)", command=self.on_test_vision).pack(side="left", expand=True, fill="x", padx=3)
        ttk.Button(f4, text="EJECUTAR PICK & PLACE", command=self.on_run_live).pack(side="left", expand=True, fill="x", padx=3)

        # 5. Log
        self.log = scrolledtext.ScrolledText(self, height=13, font=("Consolas", 9), state="disabled")
        self.log.pack(fill="both", expand=True, padx=8, pady=6)

    def _log(self, msg: str) -> None:
        self.after(0, self._append_log, msg)

    def _append_log(self, msg: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", msg + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _sync_cfg(self) -> dict:
        c = dict(self.cfg)
        c["robot_ip"] = self.vars["robot_ip"].get().strip()
        c["robot_port"] = int(self.vars["robot_port"].get())
        c["speed_factor"] = int(float(self.vars["speed_factor"].get()))
        c["camera_index"] = int(self.vars["camera_index"].get())
        c["gripper_mode"] = self.vars["gripper_mode"].get().strip()
        c["z_table_mm"] = float(self.vars["z_table_mm"].get())
        c["z_safe_mm"] = float(self.vars["z_safe_mm"].get())
        c["block_mm"] = float(self.vars["block_mm"].get())
        c["mat_origin_robot_mm"] = (float(self.vars["ox"].get()), float(self.vars["oy"].get()))
        c["mat_rot_deg"] = float(self.vars["mat_rot_deg"].get())
        c["mat_size_mm"] = (float(self.vars["mw"].get()), float(self.vars["mh"].get()))
        tx, ty = [float(v) for v in self.vars["target_xy"].get().split(",")]
        c["target_center_mat_mm"] = (tx, ty)
        self.cfg = c
        return c

    def _run_bg(self, fn) -> None:
        def wrap():
            try:
                fn()
            except Exception as exc:
                self._log(f"[ERROR] {exc}")
        threading.Thread(target=wrap, daemon=True).start()

    def on_save_cfg(self) -> None:
        c = self._sync_cfg()
        LAB_CFG_PATH.write_text(json.dumps(c, indent=2), encoding="utf-8")
        self._log(f"[OK] Configuracion guardada en {LAB_CFG_PATH.name}")

    def on_check_dh(self) -> None:
        c = self._sync_cfg()
        self._run_bg(lambda: self._log(f"[DH] PositiveKin(0..0) -> {_query_dobot(c['robot_ip'], c['robot_port'], lambda b: b.PositiveKin(0,0,0,0,0,0))[1]}"))

    def on_read_pose(self) -> None:
        c = self._sync_cfg()
        def task():
            pose, ang = _query_dobot(c["robot_ip"], c["robot_port"], lambda b: (b.GetPose()[1], b.GetAngle()[1]))
            self._log(f"[POSE] XYZRPY = {pose} | J1-6 = {ang}")
        self._run_bg(task)

    def _read_xyz(self) -> tuple[float, float, float]:
        c = self._sync_cfg()
        rsp = _query_dobot(c["robot_ip"], c["robot_port"], lambda b: b.GetPose()[1])
        vals = _parse_floats(rsp)
        return vals[0], vals[1], vals[2]

    def on_set_z_table(self) -> None:
        def task():
            x, y, z = self._read_xyz()
            self.after(0, lambda: self.vars["z_table_mm"].set(f"{z:.2f}"))
            self._log(f"[OK] Z mesa fijado en {z:.2f} mm (desde pose X={x:.1f}, Y={y:.1f})")
        self._run_bg(task)

    def on_set_origin(self) -> None:
        def task():
            x, y, z = self._read_xyz()
            self.after(0, lambda: (self.vars["ox"].set(f"{x:.2f}"), self.vars["oy"].set(f"{y:.2f}")))
            self._log(f"[OK] Origen plancha (0,0) -> ({x:.2f}, {y:.2f}) mm (Z={z:.1f})")
        self._run_bg(task)

    def on_set_x_axis(self) -> None:
        def task():
            x, y, _ = self._read_xyz()
            ox, oy = float(self.vars["ox"].get()), float(self.vars["oy"].get())
            rot = math.degrees(math.atan2(y - oy, x - ox))
            w = math.hypot(x - ox, y - oy)
            self.after(0, lambda: (self.vars["mat_rot_deg"].set(f"{rot:.2f}"), self.vars["mw"].set(f"{w:.1f}")))
            self._log(f"[OK] Eje +X plancha -> rot={rot:.2f} deg, ancho={w:.1f} mm")
        self._run_bg(task)

    def on_vacuum(self, on: bool) -> None:
        c = self._sync_cfg()
        val = 1 if on else 0
        def task():
            _query_dobot(c["robot_ip"], c["robot_port"], lambda b: b.ToolDOInstant(c["vacuum_do"], val) if c["gripper_mode"] == "tool_do" else b.DOInstant(c["vacuum_do"], val))
            self._log(f"[OK] Vacio {'ON' if on else 'OFF'} ({c['gripper_mode']}, pin {c['vacuum_do']})")
        self._run_bg(task)

    def _get_image(self, c: dict):
        if c["robot_ip"] == "127.0.0.1" and (BASE_DIR / "virtual_cam.png").exists():
            return cv2.imread(str(BASE_DIR / "virtual_cam.png")), BASE_DIR / "virtual_calibration.json"
        return grab_frame(c["camera_index"]), CALIB_PATH

    def on_calibrate(self) -> None:
        c = self._sync_cfg()
        def task():
            img, cal_p = self._get_image(c)
            calibrate_interactive(img, c, cal_p)
            self._log(f"[OK] Calibracion guardada en {cal_p.name}")
        self._run_bg(task)

    def on_test_vision(self) -> None:
        c = self._sync_cfg()
        method = self.vars["method"].get().strip()
        def task():
            img, cal_p = self._get_image(c)
            H = load_calibration(cal_p)
            dbg = BASE_DIR / "debug_live.png"
            blocks = detect_blocks(img, H, c, method=method, save_debug=dbg)
            self._log(f"[VISION] Detectados {len(blocks)}/3 bloques: {[(round(b['x_mm'],1), round(b['y_mm'],1)) for b in blocks]}")
            cv2.imshow("Debug Vision (tecla para cerrar)", cv2.imread(str(dbg)))
            cv2.waitKey(0)
            cv2.destroyAllWindows()
        self._run_bg(task)

    def on_run_live(self) -> None:
        c = self._sync_cfg()
        if not messagebox.askyesno("Confirmar ejecucion", f"Mover Dobot en {c['robot_ip']}:{c['robot_port']} a Vel={c['speed_factor']}%?"):
            return
        method = self.vars["method"].get().strip()
        def task():
            img, cal_p = self._get_image(c)
            H = load_calibration(cal_p)
            blocks = detect_blocks(img, H, c, method=method, save_debug=BASE_DIR / "debug_live.png")
            if len(blocks) != 3:
                raise RuntimeError(f"Se esperaban 3 bloques y se detectaron {len(blocks)}.")
            self._log(f"[LIVE] Iniciando apilado de 3 bloques en {c['robot_ip']}...")
            with DobotController(c, dry_run=False) as ctrl:
                ctrl.stack_blocks(blocks)
            self._log("[OK] Apilado completado con exito.")
        self._run_bg(task)


if __name__ == "__main__":
    LabGUI().mainloop()
