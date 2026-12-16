"""Capa de robot: comunicacion TCP/IP con el Dobot E6 y movimientos basicos.

Este modulo NO decide que hacer: recibe un plan (lista de puntos de paso del
planificador) y lo ejecuta. Asi la logica de la tarea queda en `dobot_pick_place.py`
y la geometria en `planificador.py`.

- `MockDobot`: robot falso con la misma interfaz que `DobotTCP.Dobot` (para --dry-run).
- `DobotController`: conecta/habilita, valida limites, mueve por puntos de paso,
  maneja la ventosa y el sensor de vacio.

Seguridad: si el robot reporta un error (por ejemplo una COLISION detectada por el
controlador), la excepcion NO se oculta: la secuencia se corta y el programa termina
con el robot deshabilitado. Una colision es justamente lo que el TP pide que no ocurra.
"""
from __future__ import annotations

import re
import time

import numpy as np


class MockDobot:
    """Robot simulado: registra los comandos y siempre responde OK."""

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
    def GetPose(self, user=0, tool=0): return ("No error", "250.0,0.0,180.0,180.0,0.0,0.0", "GetPose()")
    def PositiveKin(self, *q): return ("No error: The command has been delivered successfully.", "-133.0,0.0,616.86,0.0,0.0,0.0", "PositiveKin()")
    def InverseKin(self, *p): return ("No error: The command has been delivered successfully.", "0,0,0,0,0,0", "InverseKin()")

    # Para los tests: recorrido cartesiano que se le pidio al robot (solo MovL/MovJ con pose)
    def recorrido_xyz(self) -> list[tuple[str, float, float, float]]:
        out = []
        for c in self.log:
            m = re.match(r"(MovL|MovJ)\(pose=\{([^}]*)\}", c)
            if m:
                v = [float(t) for t in m.group(2).split(",")]
                out.append((m.group(1), v[0], v[1], v[2]))
        return out


class DobotController:
    """Ejecuta movimientos en el Dobot (real, gemelo digital o simulado)."""

    def __init__(self, cfg: dict, dry_run: bool = False, bot=None):
        self.cfg = cfg
        self.dry_run = dry_run
        self.bot = bot              # se puede inyectar un robot (ej.: adaptador del gemelo digital)
        self._bot_externo = bot is not None

    # ------------------------------------------------------------------ conexion
    def __enter__(self):
        if self.bot is None:
            if self.dry_run:
                self.bot = MockDobot()
            else:
                from DobotTCP import Dobot
                self.bot = Dobot(self.cfg["robot_ip"], self.cfg["robot_port"])
        self.bot.Connect()
        try:
            self.bot.SetWaitForMotion(True)
            self.bot.SetRaiseOnError(True)     # cualquier error del robot corta la secuencia
            self.bot.ClearError()
            if not self.dry_run:
                time.sleep(0.3)
                if int(self.bot.RobotMode()[1]) == 4:   # 4 = deshabilitado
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
        if self.bot is None:
            return
        try:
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

    # ------------------------------------------------------------------ limites
    def validate_pose(self, x: float, y: float, z: float) -> None:
        """Limites seguros del espacio de trabajo (Parte 1): anillo r_min..r_max y z >= z_min."""
        r = float(np.hypot(x, y))
        if not (self.cfg["r_min_mm"] <= r <= self.cfg["r_max_mm"] and z >= self.cfg["z_min_mm"]):
            raise ValueError(f"Pose fuera de limites seguros: ({x:.1f}, {y:.1f}, {z:.1f}) mm, r={r:.1f} mm")

    def _rz_base(self) -> float:
        """Giro de la muneca de referencia: el que tiene el robot en q_home (asi no da vueltas grandes)."""
        rb = getattr(self, "rz_base", None)
        return self.cfg["tool_rpy_deg"][2] if rb is None else rb

    def _pose_str(self, x: float, y: float, z: float, rz_offset: float = 0.0) -> str:
        self.validate_pose(x, y, z)
        rx, ry, _ = self.cfg["tool_rpy_deg"]
        rz = self._rz_base()
        return f"pose={{{x:.2f},{y:.2f},{z:.2f},{rx:.2f},{ry:.2f},{rz + rz_offset:.2f}}}"

    def ik_ok(self, x: float, y: float, z: float, rz_offset: float = 0.0) -> tuple[bool, str]:
        """Consulta InverseKin del controlador sin mover el robot."""
        try:
            self.validate_pose(x, y, z)
        except ValueError as e:
            return False, str(e)
        if self.dry_run:
            return True, "OK"
        rx, ry, _ = self.cfg["tool_rpy_deg"]
        rz = self._rz_base()
        self.bot.SetRaiseOnError(False)
        try:
            resp = self.bot.InverseKin(round(x, 2), round(y, 2), round(z, 2),
                                       round(rx, 2), round(ry, 2), round(rz + rz_offset, 2))
        finally:
            self.bot.SetRaiseOnError(True)
        ok = isinstance(resp, tuple) and str(resp[0]).startswith("No error")
        return ok, (str(resp[0]) if isinstance(resp, tuple) else str(resp))

    def plan_ik_ok(self, plan: list) -> tuple[bool, str]:
        """Pre-valida con InverseKin todos los puntos de paso de un plan."""
        for wp in plan:
            ok, msg = self.ik_ok(wp.x, wp.y, wp.z, wp.rz)
            if not ok:
                return False, f"{wp.etiqueta} ({wp.x:.1f},{wp.y:.1f},{wp.z:.1f}): {msg}"
        return True, "OK"

    # ------------------------------------------------------------------ movimientos basicos
    def mover(self, x: float, y: float, z: float, rz: float = 0.0, modo: str = "L") -> None:
        """MovL = recta en el espacio cartesiano (la que usa el planificador para esquivar);
        MovJ = interpolacion articular (camino curvo, solo para ir a posturas conocidas)."""
        pose = self._pose_str(x, y, z, rz)
        (self.bot.MovL if modo == "L" else self.bot.MovJ)(pose)

    def _move_joint(self, q_deg: list[float]) -> None:
        q = ",".join(f"{v:.2f}" for v in q_deg)
        self.bot.MovJ(f"joint={{{q}}}")

    def pose_actual(self) -> tuple[float, float, float] | None:
        try:
            p = [float(v) for v in re.findall(r"[-+]?\d*\.?\d+", str(self.bot.GetPose()[1]))]
            return p[0], p[1], p[2]
        except Exception:
            return None

    def subir_a_z_segura(self) -> None:
        """Antes de cualquier MovJ: subir en vertical hasta z_safe (asi el MovJ no barre la mesa).
        Sube sin cambiar la orientacion que tiene la herramienta en ese momento."""
        z_safe = float(self.cfg["z_safe_mm"])
        try:
            p = [float(v) for v in re.findall(r"[-+]?\d*\.?\d+", str(self.bot.GetPose()[1]))][:6]
        except Exception:
            return
        if len(p) == 6 and p[2] < z_safe - 5.0 and not self.dry_run:
            self.validate_pose(p[0], p[1], z_safe)
            self.bot.MovL(f"pose={{{p[0]:.2f},{p[1]:.2f},{z_safe:.2f},{p[3]:.2f},{p[4]:.2f},{p[5]:.2f}}}")

    def go_home(self) -> None:
        self.subir_a_z_segura()
        self._move_joint(self.cfg["q_home_deg"])
        if not self.dry_run and getattr(self, "rz_base", None) is None:
            try:
                p = [float(v) for v in re.findall(r"[-+]?\d*\.?\d+", str(self.bot.GetPose()[1]))]
                self.rz_base = p[5]
            except Exception:
                pass

    def park_for_camera(self) -> None:
        """Lleva el brazo fuera de la foto (postura q_park) para que la camara vea la plancha limpia."""
        self.subir_a_z_segura()
        self._move_joint(self.cfg["q_park_deg"])
        if not self.dry_run:
            time.sleep(0.3)

    # ------------------------------------------------------------------ ventosa
    def vacuum(self, on: bool) -> None:
        val = 1 if on else 0
        if self.cfg["gripper_mode"] == "tool_do":
            self.bot.ToolDO(self.cfg["vacuum_do"], val)
        else:
            self.bot.DO(self.cfg["vacuum_do"], val)
        if not self.dry_run:
            time.sleep(self.cfg["vacuum_delay_s"])

    def has_vacuum(self) -> bool:
        """Presostato de la ventosa: ToolDI(1) == 1 cuando la copa esta sellada sobre una pieza."""
        if self.dry_run or not self.cfg.get("use_vacuum_sensor", True):
            return True
        if self.cfg["gripper_mode"] == "tool_do":
            resp = self.bot.ToolDI(self.cfg.get("vacuum_di", 1))
        else:
            resp = self.bot.DI(self.cfg.get("vacuum_di", 1))
        return isinstance(resp, tuple) and str(resp[1]).strip() == "1"

    def tomar_con_sensor(self, x: float, y: float, ang: float, nivel: int) -> bool:
        """Baja en pasos cortos con la ventosa prendida hasta sentir vacio (sensor ToolDI).

        Arranca medio bloque arriba del nivel esperado y baja como maximo hasta el nivel 1.
        Es un lazo cerrado simple sobre la altura: la camara da (x, y) y el sensor confirma z.
        Si no hay vacio, reintenta con un pequeno corrimiento (retry_offsets_mm).
        """
        h = float(self.cfg["block_mm"])
        z_safe = float(self.cfg["z_safe_mm"])
        z_lvl = lambda n: self.cfg["z_table_mm"] + n * h - self.cfg["z_pick_offset_mm"]
        offsets = self.cfg.get("retry_offsets_mm", [(0.0, 0.0)])
        intentos = max(1, int(self.cfg.get("max_pick_retries", 3)))
        for k in range(intentos):
            dx, dy = offsets[min(k, len(offsets) - 1)]
            px, py = x + dx, y + dy
            if k > 0:
                print(f"  [Reintento {k + 1}/{intentos}] en ({px:.1f}, {py:.1f}) mm")
                self.mover(px, py, z_safe, ang, "L")
            z_ini, z_fin = z_lvl(nivel) + 0.5 * h, z_lvl(1) - (1.0 if k > 0 else 0.0)
            n = max(2, int(np.ceil((z_ini - z_fin) / float(self.cfg.get("probe_step_mm", 4.5)))) + 1)
            self.vacuum(True)
            for z in np.linspace(z_ini, z_fin, n):
                self.mover(px, py, float(z), ang, "L")
                if not self.dry_run:
                    time.sleep(0.25)
                if self.has_vacuum():
                    self.mover(px, py, min(z_safe, float(z) + 20.0), ang, "L")
                    if self.has_vacuum():
                        return True
                    print("  -> Se perdio el vacio al levantar.")
                    break
            self.vacuum(False)
            self.mover(px, py, z_safe, ang, "L")
        return False

    # ------------------------------------------------------------------ ejecutar un plan
    def ejecutar(self, plan: list) -> bool:
        """Ejecuta los puntos de paso del planificador, en orden.

        - "mover":  MovL (o MovJ) al punto.
        - "tomar":  bajar en vertical, prender vacio y subir (con sensor: `tomar_con_sensor`).
        - "soltar": bajar en vertical a la altura de la pila, apagar vacio y subir.
        Devuelve False si no se pudo tomar la pieza (el plan se corta ahi).
        """
        z_safe = float(self.cfg["z_safe_mm"])   # altura a la que se vuelve despues de tomar/soltar
        usar_sensor = (not self.dry_run) and self.cfg.get("use_vacuum_sensor", True)
        for wp in plan:
            if wp.accion == "mover":
                self.mover(wp.x, wp.y, wp.z, wp.rz, wp.modo)
                z_safe = wp.z                    # altura de traslado del plan
            elif wp.accion == "tomar":
                if usar_sensor:
                    if not self.tomar_con_sensor(wp.x, wp.y, wp.rz, wp.nivel):
                        print(f"  -> No se pudo tomar la pieza en ({wp.x:.1f}, {wp.y:.1f}).")
                        return False
                    self.mover(wp.x, wp.y, z_safe, wp.rz, "L")
                else:
                    self.mover(wp.x, wp.y, wp.z, wp.rz, "L")
                    self.vacuum(True)
                    self.mover(wp.x, wp.y, z_safe, wp.rz, "L")
            elif wp.accion == "soltar":
                self.mover(wp.x, wp.y, wp.z, wp.rz, "L")
                self.vacuum(False)
                self.mover(wp.x, wp.y, z_safe, wp.rz, "L")
        return True
