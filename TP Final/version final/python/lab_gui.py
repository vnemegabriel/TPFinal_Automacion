"""lab_gui.py — GUI minimal (Tkinter) para seteo rapido, calibracion y ejecucion en el laboratorio."""
from __future__ import annotations

import json
import os
import re
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

import cv2
from DobotTCP import Dobot

from calibracion import ajuste_plancha_robot, calibrate_interactive, load_calibration
from config import cargar_config
from dobot_pick_place import correr, grab_frame, imprimir_escena
from robot import DobotController
from vision import detect_scene

BASE_DIR = Path(__file__).resolve().parent
LAB_CFG_PATH = BASE_DIR / "lab_config.json"
CALIB_PATH = BASE_DIR / "calibration.json"
BG_PATH = BASE_DIR / "mesa_vacia.png"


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
        self.cfg = cargar_config(LAB_CFG_PATH)
        self.pares_ajuste: list[tuple[tuple[float, float], tuple[float, float]]] = []   # ((x,y) plancha, (x,y) robot)
        self.vars: dict[str, tk.StringVar] = {}
        self.bot_arrastre = None     # conexion abierta mientras el brazo esta en modo arrastre
        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self._log("Listo. Para mover el brazo con la mano: 'Arrastre ON' (luz verde); al terminar, 'Arrastre OFF'.")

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
        bf = tk.Frame(f1)
        bf.grid(row=0, column=6, rowspan=2, padx=6)
        ttk.Button(bf, text="Lab (192.168.5.1)", command=lambda: self.vars["robot_ip"].set("192.168.5.1")).pack(fill="x", pady=1)
        ttk.Button(bf, text="Gemelo (127.0.0.1)", command=lambda: self.vars["robot_ip"].set("127.0.0.1")).pack(fill="x", pady=1)

        # 2. Geometria de la mesa y piezas
        f2 = ttk.LabelFrame(self, text="2. Geometria Mesa y Piezas (mm)", padding=6)
        f2.pack(fill="x", padx=8, pady=4)
        tx, ty = self.cfg["target_center_mat_mm"]
        mw, mh = self.cfg["mat_size_mm"]
        self._add_field(f2, 0, 0, "Z plancha (mat):", "z_table_mm", self.cfg["z_table_mm"])
        self._add_field(f2, 0, 1, "Z safe:", "z_safe_mm", self.cfg["z_safe_mm"])
        self._add_field(f2, 0, 2, "Alto pieza (mm):", "block_mm", self.cfg["block_mm"])
        self._add_field(f2, 2, 0, "Plancha W:", "mw", mw)
        self._add_field(f2, 2, 1, "Plancha H:", "mh", mh)
        self._add_field(f2, 2, 2, "Obj (x,y):", "target_xy", f"{tx},{ty}")

        # 3. Palpado: el brazo se mueve con la mano (modo arrastre) y se leen posiciones
        f3 = ttk.LabelFrame(self, text="3. Palpado (Arrastre ON para mover el brazo con la mano)", padding=6)
        f3.pack(fill="x", padx=8, pady=4)
        btns_palp = [
            ("Arrastre ON", self.on_drag_on),
            ("Arrastre OFF", self.on_drag_off),
            ("Check DH", self.on_check_dh),
            ("Leer Pose (GetPose)", self.on_read_pose),
            ("Fijar Z plancha", self.on_set_z_table),
            ("Vacio ON", lambda: self.on_vacuum(True)),
            ("Vacio OFF", lambda: self.on_vacuum(False)),
            ("Guardar Config", self.on_save_cfg),
        ]
        for i, (txt, cmd) in enumerate(btns_palp):
            ttk.Button(f3, text=txt, command=cmd).grid(row=i // 4, column=i % 4, sticky="ew", padx=3, pady=3)
        for c in range(4):
            f3.columnconfigure(c, weight=1)

        # 3b. Ajuste plancha -> robot por puntos (mas robusto que origen + eje)
        f3b = ttk.LabelFrame(self, text="3b. Ajuste plancha -> robot (apoyar la ventosa en cruces de la grilla)", padding=6)
        f3b.pack(fill="x", padx=8, pady=4)
        self._add_field(f3b, 0, 0, "Reglas (abajo,costado) cm:", "punto_mat", "0,10", 12)
        ttk.Button(f3b, text="Agregar punto (GetPose)", command=self.on_add_fit_point).grid(row=0, column=2, padx=3, sticky="ew")
        ttk.Button(f3b, text="Calcular ajuste", command=self.on_fit).grid(row=0, column=3, padx=3, sticky="ew")
        ttk.Button(f3b, text="Borrar puntos", command=self.on_clear_fit).grid(row=0, column=4, padx=3, sticky="ew")

        # 4. Vision y ejecucion
        f4 = ttk.LabelFrame(self, text="4. Vision y Ejecucion Pick & Place", padding=6)
        f4.pack(fill="x", padx=8, pady=4)
        ttk.Button(f4, text="Calibrar Camara (9 clicks)", command=self.on_calibrate).pack(side="left", expand=True, fill="x", padx=3)
        ttk.Button(f4, text="Foto mesa vacia", command=self.on_bg_photo).pack(side="left", expand=True, fill="x", padx=3)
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
        guardado = json.loads(LAB_CFG_PATH.read_text(encoding="utf-8")) if LAB_CFG_PATH.exists() else {}
        for k in ("robot_ip", "robot_port", "speed_factor", "camera_index", "gripper_mode", "z_table_mm",
                  "z_safe_mm", "block_mm", "mat_size_mm", "target_center_mat_mm", "H_plancha_robot"):
            if c.get(k) is not None:
                guardado[k] = c[k]
        LAB_CFG_PATH.write_text(json.dumps(guardado, indent=2), encoding="utf-8")
        self._log(f"[OK] Configuracion guardada en {LAB_CFG_PATH.name}")

    def _consulta(self, c: dict, fn):
        """Le pregunta algo al robot. Si el modo arrastre esta activo se usa esa misma conexion."""
        if self.bot_arrastre is not None:
            return fn(self.bot_arrastre)
        return _query_dobot(c["robot_ip"], c["robot_port"], fn)

    def on_drag_on(self) -> None:
        """Habilita el robot (luz verde) y lo pone en modo arrastre: se mueve con la mano."""
        if self.bot_arrastre is not None:
            self._log("[ARRASTRE] Ya esta activo.")
            return
        c = self._sync_cfg()
        def task():
            bot = Dobot(c["robot_ip"], c["robot_port"])
            bot.SetDebugLevel(0)
            bot.Connect()
            bot.ClearError()
            bot.EnableRobot()
            bot.StartDrag()
            self.bot_arrastre = bot
            self._log("[ARRASTRE] ON: mover el brazo con la mano, despacio. Leer Pose / Fijar Z plancha / Agregar punto funcionan igual.")
        self._run_bg(task)

    def on_drag_off(self) -> None:
        """Sale del modo arrastre, deshabilita (luz azul) y desconecta."""
        bot, self.bot_arrastre = self.bot_arrastre, None
        if bot is None:
            self._log("[ARRASTRE] No estaba activo.")
            return
        def task():
            for paso in (bot.StopDrag, bot.DisableRobot, bot.Disconnect):
                try:
                    paso()
                except Exception as e:
                    self._log(f"[ARRASTRE] aviso: {e}")
            self._log("[ARRASTRE] OFF: robot deshabilitado y desconectado.")
        self._run_bg(task)

    def on_close(self) -> None:
        if self.bot_arrastre is not None:
            for paso in (self.bot_arrastre.StopDrag, self.bot_arrastre.DisableRobot, self.bot_arrastre.Disconnect):
                try:
                    paso()
                except Exception:
                    pass
        self.destroy()

    def on_check_dh(self) -> None:
        c = self._sync_cfg()
        self._run_bg(lambda: self._log(f"[DH] PositiveKin(0..0) -> {self._consulta(c, lambda b: b.PositiveKin(0,0,0,0,0,0))[1]}"))

    def on_read_pose(self) -> None:
        c = self._sync_cfg()
        def task():
            pose, ang = self._consulta(c, lambda b: (b.GetPose()[1], b.GetAngle()[1]))
            self._log(f"[POSE] XYZRPY = {pose} | J1-6 = {ang}")
        self._run_bg(task)

    def _read_xyz(self) -> tuple[float, float, float]:
        c = self._sync_cfg()
        rsp = self._consulta(c, lambda b: b.GetPose()[1])
        vals = _parse_floats(rsp)
        return vals[0], vals[1], vals[2]

    def on_set_z_table(self) -> None:
        def task():
            x, y, z = self._read_xyz()
            self.after(0, lambda: self.vars["z_table_mm"].set(f"{z:.2f}"))
            self._log(f"[OK] Z de la plancha (mat) fijado en {z:.2f} mm (desde pose X={x:.1f}, Y={y:.1f})")
        self._run_bg(task)

    def on_vacuum(self, on: bool) -> None:
        c = self._sync_cfg()
        val = 1 if on else 0
        def task():
            self._consulta(c, lambda b: b.ToolDOInstant(c["vacuum_do"], val) if c["gripper_mode"] == "tool_do" else b.DOInstant(c["vacuum_do"], val))
            self._log(f"[OK] Vacio {'ON' if on else 'OFF'} ({c['gripper_mode']}, pin {c['vacuum_do']})")
        self._run_bg(task)

    def _get_image(self, c: dict):
        if c["robot_ip"] == "127.0.0.1" and (BASE_DIR / "virtual_cam.png").exists():
            return cv2.imread(str(BASE_DIR / "virtual_cam.png")), BASE_DIR / "virtual_calibration.json"
        return grab_frame(c["camera_index"]), CALIB_PATH

    def on_calibrate(self) -> None:
        """Ventana de 9 clics. Corre en el hilo principal: en Windows una ventana de OpenCV abierta
        desde otro hilo no recibe los clics. Mientras esta abierta, esta ventana queda en pausa."""
        c = self._sync_cfg()
        try:
            img, cal_p = self._get_image(c)
            data = calibrate_interactive(img, c, cal_p)
            errs = ", ".join(f"{e:.2f}" for e in data["errores_mm"])
            self._log(f"[OK] Camara calibrada: error de cada punto (mm) {errs}. Guardada en {cal_p.name}")
        except Exception as exc:
            self._log(f"[ERROR] {exc}")

    def on_bg_photo(self) -> None:
        c = self._sync_cfg()
        def task():
            img, _ = self._get_image(c)
            cv2.imwrite(str(BG_PATH), img)
            self._log(f"[OK] Foto de la mesa vacia guardada en {BG_PATH.name} (mejora la deteccion de objetos extranos)")
        self._run_bg(task)

    def _bg(self):
        return cv2.imread(str(BG_PATH)) if BG_PATH.exists() else None

    def on_add_fit_point(self) -> None:
        def task():
            # Se escribe lo que se lee en las reglas (cm); se pasa a mm del area de trabajo
            rx, ry = [float(v) for v in self.vars["punto_mat"].get().split(",")]
            ox, oy = self.cfg.get("regla_offset_mm", (0.0, 0.0))
            xm, ym = rx * 10.0 - ox, ry * 10.0 - oy
            xr, yr, zr = self._read_xyz()
            self.pares_ajuste.append(((xm, ym), (xr, yr)))
            self._log(f"[AJUSTE] Punto {len(self.pares_ajuste)}: plancha ({xm:.1f}, {ym:.1f}) -> robot ({xr:.2f}, {yr:.2f}) (z={zr:.1f})")
        self._run_bg(task)

    def on_clear_fit(self) -> None:
        self.pares_ajuste.clear()
        self._log("[AJUSTE] Puntos borrados.")

    def on_fit(self) -> None:
        if len(self.pares_ajuste) < 4:
            self._log("[AJUSTE] Hacen falta 4 puntos (o mas), repartidos por toda la plancha.")
            return
        aj = ajuste_plancha_robot([p[0] for p in self.pares_ajuste], [p[1] for p in self.pares_ajuste])
        self.cfg["H_plancha_robot"] = aj["H"]
        self._log("[AJUSTE] error de cada punto (mm): " + ", ".join(f"{e:.2f}" for e in aj["errores_mm"])
                  + f" | escala {aj['escala']:.3f} (tiene que dar ~1.00)")
        if aj["max_mm"] > self.cfg.get("max_fit_residual_mm", 1.5):
            self._log("[AJUSTE] OJO: error alto. Repetir el punto con mayor error (ventosa mal centrada en el cruce).")
        self._log("[AJUSTE] Guardar Config para usarlo en las corridas.")

    def on_test_vision(self) -> None:
        c = self._sync_cfg()
        def task():
            img, cal_p = self._get_image(c)
            calib = load_calibration(cal_p)
            dbg = BASE_DIR / "debug_live.png"
            esc = detect_scene(img, calib, c, bg_image=self._bg(), save_debug=dbg)
            self._log(f"[VISION] {len(esc['piezas'])} piezas, {len(esc['obstaculos'])} objetos extranos: "
                      f"{[(round(b['x_mm'], 1), round(b['y_mm'], 1)) for b in esc['piezas']]}")
            imprimir_escena(esc, c)
            self._log(f"[VISION] Imagen con las detecciones: {dbg.name} (se abre en el visor de fotos)")
            # Se abre con el visor de imagenes del sistema: una ventana de OpenCV desde este hilo
            # puede colgar la interfaz en Windows.
            try:
                os.startfile(str(dbg))
            except AttributeError:   # no es Windows
                pass
        self._run_bg(task)

    def on_run_live(self) -> None:
        if self.bot_arrastre is not None:
            messagebox.showwarning("Arrastre activo", "Primero tocar 'Arrastre OFF'.")
            return
        c = self._sync_cfg()
        if not messagebox.askyesno("Confirmar ejecucion", f"Mover Dobot en {c['robot_ip']}:{c['robot_port']} a Vel={c['speed_factor']}%?"):
            return
        def task():
            _, cal_p = self._get_image(c)
            calib = load_calibration(cal_p)
            foto = lambda: self._get_image(c)[0]
            sim = c["robot_ip"] == "127.0.0.1"
            self._log(f"[LIVE] Iniciando ciclo percibir -> planificar -> ejecutar en {c['robot_ip']}...")
            with DobotController(c, dry_run=False) as ctrl:
                n = correr(ctrl, foto, calib, c, max_ciclos=1 if sim else 8, bg_image=self._bg(),
                           mover_para_foto=not sim, debug_path=BASE_DIR / "debug_live.png")
            self._log(f"[OK] Pila terminada con {n} pieza(s).")
        self._run_bg(task)


if __name__ == "__main__":
    LabGUI().mainloop()
