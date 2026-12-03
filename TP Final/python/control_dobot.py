"""
control_dobot.py — Controlador seguro de Pick & Place y apilado para el
Dobot Magician E6 mediante `DobotTCP` (v1.2.0), mas simulador `MockDobot`
para pruebas offline (`--dry-run`).

Garantias de seguridad y cero colisiones:
  - Validacion estricta de espacio de trabajo (Cartesian + radio XY + piso Z_TABLE)
    antes de enviar cualquier comando de movimiento.
  - Todos los traslados horizontales se ejecutan exclusivamente a `Z_SAFE`.
  - Descenso y ascenso estrictamente verticales (`MovL`) con velocidad reducida
    al aproximarse a cada cubo o a la torre de apilado.
  - Alturas de apilado secuenciales: `z_table + 20`, `z_table + 40`, `z_table + 60` mm
    (+ offset de ventosa y holgura de liberacion).
  - Soporte configurable para ventosa en `ToolDO` (`DobotTCP.Sucker`) o `DO`
    del controlador (`robot.DO`), seleccionable desde `config.py` o CLI.
"""

from __future__ import annotations

import math
import re
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

from DobotTCP import Dobot, Sucker

import config


def _format_pose(x: float, y: float, z: float, rx: float, ry: float, rz: float) -> str:
    return f"pose={{{x:.2f},{y:.2f},{z:.2f},{rx:.2f},{ry:.2f},{rz:.2f}}}"


def _format_joint(q: Sequence[float]) -> str:
    if len(q) != 6:
        raise ValueError(f"Se esperan 6 angulos articulares, se recibieron {len(q)}.")
    vals = ",".join(f"{float(v):.2f}" for v in q)
    return f"joint={{{vals}}}"


class MockDobot:
    """
    Simulador offline con las mismas firmas que `DobotTCP.Dobot` (v1.2.0).
    Registra todas las ordenes de movimiento y E/S digitales para verificacion.
    """

    error_codes = Dobot.error_codes

    def __init__(self, ip: str = config.ROBOT_IP, port: int = config.ROBOT_PORT) -> None:
        self.ip = ip
        self.port = port
        self.isEnabled = False
        self.connected = False
        self.debugLevel = 0
        self.raiseOnError = True
        self.waitForMotion = True
        self.speed_factor = 100
        self.current_pose: List[float] = [250.0, 0.0, config.Z_SAFE, 180.0, 0.0, 0.0]
        self.current_joints: List[float] = list(config.Q_HOME)
        self.do_state: Dict[int, int] = {}
        self.tool_do_state: Dict[int, int] = {}
        self.history: List[Dict[str, Any]] = []

    def _ok(self, cmd: str, rsp: str = "") -> Tuple[str, str, str]:
        return (self.error_codes[0], rsp, cmd)

    def Connect(self) -> None:
        self.connected = True
        self.history.append({"cmd": "Connect", "ip": self.ip, "port": self.port})

    def Disconnect(self) -> Tuple[str, str, str]:
        self.connected = False
        self.history.append({"cmd": "Disconnect"})
        return self._ok("Disconnect()")

    def SetWaitForMotion(self, enabled: bool, timeout: Optional[float] = None) -> None:
        self.waitForMotion = enabled

    def SetRaiseOnError(self, enabled: bool) -> None:
        self.raiseOnError = enabled

    def SetDebugLevel(self, debugLevel: int) -> Tuple[str, str, str]:
        self.debugLevel = debugLevel
        return self._ok(f"SetDebugLevel({debugLevel})")

    def ClearError(self) -> Tuple[str, str, str]:
        self.history.append({"cmd": "ClearError"})
        return self._ok("ClearError()")

    def EnableRobot(self) -> Tuple[str, str, str]:
        self.isEnabled = True
        self.history.append({"cmd": "EnableRobot"})
        return self._ok("EnableRobot()")

    def DisableRobot(self) -> Tuple[str, str, str]:
        self.isEnabled = False
        self.history.append({"cmd": "DisableRobot"})
        return self._ok("DisableRobot()")

    def SpeedFactor(self, ratio: int = 20) -> Tuple[str, str, str]:
        self.speed_factor = int(ratio)
        self.history.append({"cmd": "SpeedFactor", "ratio": self.speed_factor})
        return self._ok(f"SpeedFactor({ratio})")

    def _parse_and_update(self, move_type: str, target: str) -> None:
        m_pose = re.match(r"^pose=\{([^}]+)\}$", target.strip())
        m_joint = re.match(r"^joint=\{([^}]+)\}$", target.strip())
        if m_pose:
            vals = [float(v) for v in m_pose.group(1).split(",")]
            self.current_pose = vals
            self.history.append(
                {"cmd": move_type, "kind": "pose", "values": vals, "speed": self.speed_factor}
            )
        elif m_joint:
            vals = [float(v) for v in m_joint.group(1).split(",")]
            self.current_joints = vals
            self.history.append(
                {"cmd": move_type, "kind": "joint", "values": vals, "speed": self.speed_factor}
            )
        else:
            raise ValueError(f"Formato de destino invalido para {move_type}: {target}")

    def MovJ(self, P: str) -> Tuple[str, str, str]:
        if not self.isEnabled:
            raise RuntimeError("MockDobot: robot no habilitado.")
        self._parse_and_update("MovJ", P)
        return self._ok(f"MovJ({P})", "0")

    def MovL(self, P: str) -> Tuple[str, str, str]:
        if not self.isEnabled:
            raise RuntimeError("MockDobot: robot no habilitado.")
        self._parse_and_update("MovL", P)
        return self._ok(f"MovL({P})", "0")

    def DO(self, index: int, status: int) -> Tuple[str, str, str]:
        self.do_state[int(index)] = int(status)
        self.history.append({"cmd": "DO", "index": int(index), "status": int(status)})
        return self._ok(f"DO({index},{status})")

    def DOInstant(self, index: int, status: int) -> Tuple[str, str, str]:
        return self.DO(index, status)

    def ToolDO(self, index: int, status: int) -> Tuple[str, str, str]:
        self.tool_do_state[int(index)] = int(status)
        self.history.append({"cmd": "ToolDO", "index": int(index), "status": int(status)})
        return self._ok(f"ToolDO({index},{status})")

    def ToolDOInstant(self, index: int, status: int) -> Tuple[str, str, str]:
        return self.ToolDO(index, status)

    def SendCommand(self, command: str, quiet: bool = False) -> Tuple[str, str, str]:
        # Soporte para Sucker.IsAdsorbed() -> ToolDI(idx)
        if command.startswith("ToolDI("):
            return self._ok(command, "1" if self.tool_do_state.get(config.GRIPPER_DO_INDEX, 0) else "0")
        return self._ok(command, "0")

    def GetPose(self, user: int = 0, tool: int = 0) -> Tuple[str, str, str]:
        rsp = ",".join(f"{v:.2f}" for v in self.current_pose)
        return self._ok(f"GetPose({user},{tool})", rsp)

    def GetAngle(self) -> Tuple[str, str, str]:
        rsp = ",".join(f"{v:.2f}" for v in self.current_joints)
        return self._ok("GetAngle()", rsp)


class DobotPickPlaceController:
    """Controlador de alto nivel para Pick & Place y apilado en el Dobot Magician E6."""

    def __init__(
        self,
        ip: str = config.ROBOT_IP,
        port: int = config.ROBOT_PORT,
        dry_run: bool = False,
        speed_factor: int = config.SPEED_FACTOR,
        approach_speed_factor: int = config.APPROACH_SPEED_FACTOR,
        gripper_mode: str = config.GRIPPER_MODE,
        gripper_do_index: int = config.GRIPPER_DO_INDEX,
        gripper_di_index: int = config.GRIPPER_DI_INDEX,
        use_vacuum_feedback: bool = config.GRIPPER_USE_FEEDBACK,
        verbose: bool = True,
    ) -> None:
        if gripper_mode not in ("tool_do", "controller_do"):
            raise ValueError(
                f"gripper_mode invalido: '{gripper_mode}'. Use 'tool_do' o 'controller_do'."
            )

        self.ip = ip
        self.port = port
        self.dry_run = dry_run
        self.speed_factor = int(max(1, min(100, speed_factor)))
        self.approach_speed_factor = int(max(1, min(self.speed_factor, approach_speed_factor)))
        self.gripper_mode = gripper_mode
        self.gripper_do_index = int(gripper_do_index)
        self.gripper_di_index = int(gripper_di_index)
        self.use_vacuum_feedback = bool(use_vacuum_feedback)
        self.verbose = verbose

        self.robot: Any = MockDobot(ip=ip, port=port) if dry_run else Dobot(ip=ip, port=port)
        self.sucker: Optional[Sucker] = (
            Sucker(self.robot, DOsuction=self.gripper_do_index, DIadsorbed=self.gripper_di_index)
            if self.gripper_mode == "tool_do"
            else None
        )
        self._connected = False
        self._vacuum_active = False

    def _log(self, msg: str) -> None:
        if self.verbose:
            tag = "[MOCK-DOBOT]" if self.dry_run else "[DOBOT-E6]"
            print(f"{tag} {msg}")

    def _sleep(self, seconds: float) -> None:
        if not self.dry_run and seconds > 0:
            time.sleep(seconds)

    def connect(self) -> None:
        """Establece conexion TCP/IP, limpia alarmas, habilita el brazo y fija velocidad."""
        self._log(f"Conectando a {self.ip}:{self.port} (gripper={self.gripper_mode}, DO={self.gripper_do_index})...")
        self.robot.Connect()
        self._connected = True
        self.robot.SetWaitForMotion(True)
        self.robot.SetRaiseOnError(True)
        if not self.dry_run:
            self.robot.SetDebugLevel(1 if self.verbose else 0)

        self.robot.ClearError()
        self.robot.EnableRobot()
        self._sleep(1.5)
        self.robot.SpeedFactor(self.speed_factor)
        self._log(f"Robot habilitado y listo (SpeedFactor={self.speed_factor}%).")

    def disconnect(self) -> None:
        """Apaga la ventosa, deshabilita el brazo y cierra el socket de forma segura."""
        if not self._connected:
            return
        try:
            if self._vacuum_active:
                self.vacuum_off()
        except Exception as exc:
            self._log(f"Advertencia al apagar ventosa en disconnect: {exc}")
        try:
            if self.robot.isEnabled:
                self.robot.DisableRobot()
        except Exception as exc:
            self._log(f"Advertencia al deshabilitar robot: {exc}")
        try:
            self.robot.Disconnect()
        finally:
            self._connected = False
            self._log("Conexion cerrada.")

    def __enter__(self) -> "DobotPickPlaceController":
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.disconnect()

    def validate_target_pose(
        self,
        x: float,
        y: float,
        z: float,
        rx: float = config.TOOL_RX_DEG,
        ry: float = config.TOOL_RY_DEG,
        rz: float = config.TOOL_RZ_DEG,
    ) -> Tuple[float, float, float, float, float, float]:
        """
        Verifica que la postura objetivo este estrictamente dentro de los limites
        de espacio de trabajo y por encima del plano de la mesa (`Z_TABLE`).
        """
        lim = config.WORKSPACE_LIMITS
        if not (lim["x_min"] <= x <= lim["x_max"]):
            raise ValueError(f"X={x:.2f} mm fuera de limites [{lim['x_min']}, {lim['x_max']}].")
        if not (lim["y_min"] <= y <= lim["y_max"]):
            raise ValueError(f"Y={y:.2f} mm fuera de limites [{lim['y_min']}, {lim['y_max']}].")

        z_floor = max(lim["z_min"], config.Z_TABLE + config.SUCTION_CUP_OFFSET_Z)
        if not (z_floor <= z <= lim["z_max"]):
            raise ValueError(f"Z={z:.2f} mm fuera de limites seguros [{z_floor:.2f}, {lim['z_max']}].")

        radius = math.hypot(x, y)
        if not (lim["r_min"] <= radius <= lim["r_max"]):
            raise ValueError(
                f"Radio XY={radius:.2f} mm fuera de alcance seguro [{lim['r_min']}, {lim['r_max']}]."
            )

        return (float(x), float(y), float(z), float(rx), float(ry), float(rz))

    def go_home(self) -> None:
        """Lleva el robot a la postura articular segura `Q_HOME`."""
        self._log(f"Yendo a Q_HOME={config.Q_HOME}...")
        self.robot.SpeedFactor(self.speed_factor)
        self.robot.MovJ(_format_joint(config.Q_HOME))

    def vacuum_on(self) -> None:
        """Activa la ventosa de vacio segun `gripper_mode`."""
        self._log(f"Activando vacio ({self.gripper_mode}, DO={self.gripper_do_index})...")
        if self.gripper_mode == "tool_do" and self.sucker is not None:
            self.sucker.On()
        else:
            self.robot.DO(self.gripper_do_index, 1)
        self._vacuum_active = True
        self._sleep(config.VACUUM_SETTLE_TIME_S)

        if self.use_vacuum_feedback and self.sucker is not None and not self.dry_run:
            if not self.sucker.IsAdsorbed():
                raise RuntimeError("Sensor de vacio (ToolDI) no detecto sujecion del bloque.")

    def vacuum_off(self) -> None:
        """Desactiva la ventosa de vacio segun `gripper_mode`."""
        self._log(f"Desactivando vacio ({self.gripper_mode}, DO={self.gripper_do_index})...")
        if self.gripper_mode == "tool_do" and self.sucker is not None:
            self.sucker.Off()
        else:
            self.robot.DO(self.gripper_do_index, 0)
        self._vacuum_active = False
        self._sleep(config.RELEASE_SETTLE_TIME_S)

    def _movj_pose(self, pose: Tuple[float, float, float, float, float, float]) -> None:
        validated = self.validate_target_pose(*pose)
        self.robot.MovJ(_format_pose(*validated))

    def _movl_pose(self, pose: Tuple[float, float, float, float, float, float]) -> None:
        validated = self.validate_target_pose(*pose)
        self.robot.MovL(_format_pose(*validated))

    def pick_block(self, x_mm: float, y_mm: float, angle_deg: float = 0.0) -> Dict[str, float]:
        """
        Secuencia libre de colisiones para recoger un cubo de 20x20x20 mm:
          1. Traslado articular (MovJ) a (x, y, Z_SAFE)
          2. Descenso lineal (MovL) a altura de aproximacion
          3. Descenso lineal lento (MovL) hasta cara superior del cubo (z_table + 20 mm)
          4. Activacion de vacio y estabilizacion
          5. Ascenso vertical lineal (MovL) hasta Z_SAFE
        """
        rz = config.TOOL_RZ_DEG + (angle_deg if config.ALIGN_BLOCK_YAW else 0.0)
        rx, ry = config.TOOL_RX_DEG, config.TOOL_RY_DEG

        z_pick = (
            config.Z_TABLE
            + config.BLOCK_SIZE_MM
            + config.SUCTION_CUP_OFFSET_Z
            + config.Z_PICK_CLEARANCE
        )
        z_approach = min(config.Z_SAFE, z_pick + config.Z_APPROACH_OFFSET)
        z_safe = max(config.Z_SAFE, z_approach)

        # Validar todas las posturas antes de iniciar el movimiento
        p_safe = self.validate_target_pose(x_mm, y_mm, z_safe, rx, ry, rz)
        p_approach = self.validate_target_pose(x_mm, y_mm, z_approach, rx, ry, rz)
        p_pick = self.validate_target_pose(x_mm, y_mm, z_pick, rx, ry, rz)

        self._log(
            f"PICK bloque en ({x_mm:.2f}, {y_mm:.2f}) mm | ang={angle_deg:+.1f} deg | "
            f"z_pick={z_pick:.1f} mm, z_safe={z_safe:.1f} mm"
        )
        self.robot.SpeedFactor(self.speed_factor)
        self._movj_pose(p_safe)
        self._movl_pose(p_approach)

        self.robot.SpeedFactor(self.approach_speed_factor)
        self._movl_pose(p_pick)
        self.vacuum_on()

        self._movl_pose(p_approach)
        self.robot.SpeedFactor(self.speed_factor)
        self._movl_pose(p_safe)

        return {"x_mm": x_mm, "y_mm": y_mm, "z_pick_mm": z_pick, "z_safe_mm": z_safe}

    def place_block(
        self,
        target_x_mm: float,
        target_y_mm: float,
        stack_level: int,
        target_angle_deg: float = 0.0,
    ) -> Dict[str, float]:
        """
        Secuencia libre de colisiones para apilar un cubo en el nivel `stack_level`
        (0 = 1er cubo, 1 = 2do cubo, 2 = 3er cubo):
          z_place = Z_TABLE + (stack_level + 1) * 20 mm + SUCTION_CUP_OFFSET_Z + Z_PLACE_CLEARANCE
          -> nivel 0: z_table + 20 mm (+ offset/clearance)
          -> nivel 1: z_table + 40 mm (+ offset/clearance)
          -> nivel 2: z_table + 60 mm (+ offset/clearance)
        """
        if stack_level < 0:
            raise ValueError(f"stack_level debe ser >= 0, recibido {stack_level}.")

        rx, ry = config.TOOL_RX_DEG, config.TOOL_RY_DEG
        rz = config.TOOL_RZ_DEG + target_angle_deg

        z_place = (
            config.Z_TABLE
            + (stack_level + 1) * config.BLOCK_SIZE_MM
            + config.SUCTION_CUP_OFFSET_Z
            + config.Z_PLACE_CLEARANCE
        )
        z_approach = min(config.WORKSPACE_LIMITS["z_max"], z_place + config.Z_APPROACH_OFFSET)
        z_safe = max(config.Z_SAFE, z_approach)

        p_safe = self.validate_target_pose(target_x_mm, target_y_mm, z_safe, rx, ry, rz)
        p_approach = self.validate_target_pose(target_x_mm, target_y_mm, z_approach, rx, ry, rz)
        p_place = self.validate_target_pose(target_x_mm, target_y_mm, z_place, rx, ry, rz)

        self._log(
            f"PLACE nivel {stack_level + 1} en ({target_x_mm:.2f}, {target_y_mm:.2f}) mm | "
            f"z_place={z_place:.1f} mm, z_safe={z_safe:.1f} mm"
        )
        self.robot.SpeedFactor(self.speed_factor)
        self._movj_pose(p_safe)
        self._movl_pose(p_approach)

        self.robot.SpeedFactor(self.approach_speed_factor)
        self._movl_pose(p_place)
        self.vacuum_off()

        self._movl_pose(p_approach)
        self.robot.SpeedFactor(self.speed_factor)
        self._movl_pose(p_safe)

        return {
            "stack_level": stack_level,
            "target_x_mm": target_x_mm,
            "target_y_mm": target_y_mm,
            "z_place_mm": z_place,
            "z_safe_mm": z_safe,
        }

    def run_stacking_sequence(
        self,
        blocks: Sequence[Tuple[float, float, float]],
        target_xy: Optional[Tuple[float, float]] = None,
    ) -> Dict[str, Any]:
        """
        Ejecuta la secuencia completa de apilado para una lista de bloques
        `[(x_mm, y_mm, angle_deg), ...]` hacia el centro del cuadrado 40x40 mm.
        """
        if not blocks:
            raise ValueError("No se recibieron bloques para ejecutar la secuencia de apilado.")

        tx, ty = target_xy if target_xy is not None else config.get_target_center_robot_xy()
        self._log(
            f"Iniciando secuencia de apilado de {len(blocks)} bloques hacia "
            f"objetivo ({tx:.2f}, {ty:.2f}) mm..."
        )

        # Pre-validacion completa antes de mover el robot
        for level, (bx, by, _ang) in enumerate(blocks):
            z_pick = config.Z_TABLE + config.BLOCK_SIZE_MM + config.SUCTION_CUP_OFFSET_Z + config.Z_PICK_CLEARANCE
            z_place = (
                config.Z_TABLE
                + (level + 1) * config.BLOCK_SIZE_MM
                + config.SUCTION_CUP_OFFSET_Z
                + config.Z_PLACE_CLEARANCE
            )
            self.validate_target_pose(bx, by, z_pick)
            self.validate_target_pose(tx, ty, z_place)

        self.go_home()
        operations: List[Dict[str, Any]] = []
        for level, (bx, by, angle_deg) in enumerate(blocks):
            pick_info = self.pick_block(bx, by, angle_deg)
            place_info = self.place_block(tx, ty, stack_level=level, target_angle_deg=0.0)
            operations.append({"block_index": level + 1, "pick": pick_info, "place": place_info})

        self.go_home()
        summary: Dict[str, Any] = {
            "dry_run": self.dry_run,
            "gripper_mode": self.gripper_mode,
            "blocks_stacked": len(operations),
            "target_xy_mm": (tx, ty),
            "operations": operations,
            "total_commands": len(self.robot.history) if isinstance(self.robot, MockDobot) else None,
            "errors": 0,
        }
        self._log(f"Secuencia completada con exito: {len(operations)} bloques apilados, 0 errores.")
        return summary
