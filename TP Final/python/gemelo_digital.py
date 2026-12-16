"""
gemelo_digital.py — Gemelo Digital del Dobot Magician E6 (URDF + TCP/IP V4 + Visor 3D).

Levanta un servidor TCP Dobot V4 real en 127.0.0.1:29999 compatible con DobotTCP 1.2.0,
simula cinematica FK/IK exacta del URDF, fisica de ventosa/apilado y camara cenital virtual.
Permite cargar fotos reales de la plancha y cubos desde `TP Final/fotos_piezas/`.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import re
import socketserver
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from calibracion import PX_PER_MM, homografia, mat_to_robot_xy, robot_to_mat_xy
from config import CFG, cfg_simulacion
from robot import DobotController
from vision import detect_blocks

# === 1. CINEMATICA EXACTA DEL URDF (me6_robot.urdf) ===
DH_D = (166.80, 0.0, 0.0, 86.00, 101.00, 47.00)
DH_A = (0.0, 189.06, 160.00, 0.0, 0.0, 0.0)
DH_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)
DH_OFFSET = (-math.pi / 2, math.pi / 2, 0.0, math.pi / 2, 0.0, 0.0)
L_TOOL_MM = 65.0
JOINT_LIM_DEG = [(-359.2, 359.2), (-135.0, 135.0), (-154.0, 154.0), (-160.0, 160.0), (-173.0, 173.0), (-359.2, 359.2)]
BASE_DIR = Path(__file__).resolve().parent
PHOTOS_DIR = BASE_DIR.parent / "fotos_piezas"
W3, H3, WR = 760, 640, 480
CAM_PANEL_BOX = (W3 + 10, 10, WR - 20, 340)


def build_sim_cfg(base_cfg: dict | None = None) -> dict:
    """Configuracion del gemelo digital: la misma celda que MATLAB y que `dobot_pick_place.py --sim`."""
    return cfg_simulacion(base_cfg)


def _quintic_s(u: float) -> float:
    return 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5


def _parse_nums(text: str) -> list[float]:
    return [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", text)]


def _dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]], float)


def _euler_to_rot(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
    cy, sy = math.cos(math.radians(ry)), math.sin(math.radians(ry))
    cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
    return (
        np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], float)
        @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], float)
        @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], float)
    )


def _rot_to_euler(R: np.ndarray) -> tuple[float, float, float]:
    sy = max(-1.0, min(1.0, -float(R[2, 0])))
    ry = math.asin(sy)
    if abs(math.cos(ry)) > 1e-6:
        rx, rz = math.atan2(float(R[2, 1]), float(R[2, 2])), math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx, rz = 0.0, math.atan2(-float(R[0, 1]), float(R[1, 1]))
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def _rot_err(R_cur: np.ndarray, R_tgt: np.ndarray) -> np.ndarray:
    R_e = R_tgt @ R_cur.T
    ang = math.acos(max(-1.0, min(1.0, (float(np.trace(R_e)) - 1.0) * 0.5)))
    if ang < 1e-9:
        return np.zeros(3)
    if abs(math.pi - ang) < 1e-5:
        ax = np.sqrt(np.maximum(0.0, (np.diag(R_e) + 1.0) * 0.5))
        n = float(np.linalg.norm(ax))
        return (ax / n) * ang if n > 1e-9 else np.array([ang, 0.0, 0.0])
    return np.array([R_e[2, 1] - R_e[1, 2], R_e[0, 2] - R_e[2, 0], R_e[1, 0] - R_e[0, 1]]) * (ang / (2.0 * math.sin(ang)))


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class DobotE6Kin:
    """FK, Jacobiano e IK (DLS) del Dobot Magician E6 basado en me6_robot.urdf."""

    def fk_frames(self, q_deg: list[float] | np.ndarray, include_tool: bool = True) -> list[np.ndarray]:
        T = np.eye(4)
        frames = [T.copy()]
        for i in range(6):
            T = T @ _dh(math.radians(float(q_deg[i])) + DH_OFFSET[i], DH_D[i], DH_A[i], DH_ALPHA[i])
            frames.append(T.copy())
        if include_tool:
            Tt = np.eye(4)
            Tt[2, 3] = L_TOOL_MM
            frames.append(T @ Tt)
        return frames

    def fk(self, q_deg: list[float] | np.ndarray, include_tool: bool = True) -> list[float]:
        T = self.fk_frames(q_deg, include_tool)[-1]
        rx, ry, rz = _rot_to_euler(T[:3, :3])
        return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), rx, ry, rz]

    def _dls(self, p_t: np.ndarray, R_t: np.ndarray, q0: list[float], include_tool: bool) -> tuple[np.ndarray, bool]:
        q, lam, rs = np.array(q0, float), 1.0, 180.0
        for _ in range(70):
            frames = self.fk_frames(q, include_tool)
            T = frames[-1]
            ep, er = p_t - T[:3, 3], _rot_err(T[:3, :3], R_t)
            pe, re_ = float(np.linalg.norm(ep)), float(np.linalg.norm(er))
            if pe <= 0.05 and re_ <= 1e-3:
                return q, True
            J = np.zeros((6, 6))
            for i in range(6):
                z_i, p_i = frames[i][:3, 2], frames[i][:3, 3]
                J[:3, i], J[3:, i] = np.cross(z_i, T[:3, 3] - p_i), z_i * rs
            dq = np.degrees(np.linalg.solve(J.T @ J + (lam ** 2) * np.eye(6), J.T @ np.concatenate([ep, er * rs])))
            ms = float(np.max(np.abs(dq)))
            if ms > 25.0:
                dq *= 25.0 / ms
            qc = np.array([_wrap_deg(v) if lo <= -359 else float(np.clip(_wrap_deg(v), lo, hi)) for v, (lo, hi) in zip(q + dq, JOINT_LIM_DEG)])
            Tc = self.fk_frames(qc, include_tool)[-1]
            ec = float(np.linalg.norm(p_t - Tc[:3, 3])) + float(np.linalg.norm(_rot_err(Tc[:3, :3], R_t))) * rs
            if ec < pe + re_ * rs:
                q, lam = qc, max(0.05, lam * 0.6)
            else:
                lam = min(50.0, lam * 2.2)
        T = self.fk_frames(q, include_tool)[-1]
        return q, (float(np.linalg.norm(p_t - T[:3, 3])) <= 0.25 and float(np.linalg.norm(_rot_err(T[:3, :3], R_t))) <= 5e-3)

    def ik(self, pose: list[float], q_near: list[float] | None = None, include_tool: bool = True) -> list[float] | None:
        p_t, R_t = np.array(pose[:3], float), _euler_to_rot(*pose[3:6])
        r_xy = math.hypot(pose[0], pose[1])
        az = math.degrees(math.atan2(pose[1], pose[0])) if r_xy > 1e-3 else 0.0
        d4_sh = math.degrees(math.asin(min(0.95, DH_D[3] / max(r_xy, 1.0))))
        seeds: list[list[float]] = []
        if q_near is not None:
            seeds.append(list(q_near))
        seeds.extend([
            [_wrap_deg(az + 90.0 + d4_sh), -25.0, -85.0, 20.0, 90.0, _wrap_deg(pose[5])],
            [_wrap_deg(az + 90.0 + d4_sh), 20.0, -135.0, 25.0, 90.0, _wrap_deg(pose[5])],
            [_wrap_deg(az + 90.0), -50.0, -95.0, 55.0, 90.0, _wrap_deg(pose[5])],
            [_wrap_deg(az + 90.0), -10.0, -125.0, 45.0, 90.0, _wrap_deg(pose[5])],
            [_wrap_deg(az - 90.0), 25.0, 85.0, -20.0, -90.0, _wrap_deg(pose[5])],
            list(CFG["q_home_deg"]),
        ])
        for s in seeds:
            q_sol, ok = self._dls(p_t, R_t, s, include_tool)
            if ok:
                return [float(v) for v in q_sol]
        return None


# === 2. ESTADO DEL GEMELO DIGITAL, FOTOS REALES Y FISICA DE VENTOSA ===
def _extract_real_textures(side_px: int, mat_w: int, mat_h: int) -> tuple[np.ndarray | None, list[np.ndarray]]:
    """Extrae texturas reales de la plancha DASA y piezas desde `TP Final/fotos_piezas/`."""
    if not PHOTOS_DIR.exists():
        return None, []
    photos = sorted(p for p in PHOTOS_DIR.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    if not photos:
        return None, []
    img = cv2.imread(str(photos[0]))
    if img is None:
        return None, []
    # Segmentar piezas blancas sobre la plancha verde DASA por canal L en Lab
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
    _, mask = cv2.threshold(lab[:, :, 0], 175, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Extraer sprites cuadrados reales de las piezas detectadas
    pieces: list[np.ndarray] = []
    img_area = img.shape[0] * img.shape[1]
    for c in sorted(cnts, key=cv2.contourArea, reverse=True):
        a = cv2.contourArea(c)
        if not (0.008 * img_area <= a <= 0.12 * img_area):
            continue
        x, y, w, h = cv2.boundingRect(c)
        # Recorte interior 10% para textura limpia de la cara superior real
        mx, my = int(w * 0.1), int(h * 0.1)
        crop = img[y + my : y + h - my, x + mx : x + w - mx]
        if crop.size > 0:
            pieces.append(cv2.resize(crop, (side_px, side_px), interpolation=cv2.INTER_AREA))
        if len(pieces) == 3:
            break

    # Extraer parche limpio de la plancha verde DASA (franja superior sin piezas ni marcas blancas)
    h_im, w_im = img.shape[:2]
    mat_patch = img[int(h_im * 0.04) : int(h_im * 0.16), int(w_im * 0.14) : int(w_im * 0.88)]
    if mat_patch.size > 0:
        mp_lab = cv2.cvtColor(mat_patch, cv2.COLOR_BGR2LAB)
        med_bgr = np.median(mat_patch.reshape(-1, 3), axis=0).astype(np.uint8)
        mat_patch = mat_patch.copy()
        mat_patch[mp_lab[:, :, 0] > 145] = med_bgr
        mat_tex = cv2.resize(mat_patch, (mat_w, mat_h), interpolation=cv2.INTER_AREA)
    else:
        mat_tex = None
    return mat_tex, pieces


class DigitalTwin:
    """Mantiene estado fisico del Dobot E6, los 3 cubos y la camara cenital virtual."""

    def __init__(self, cfg: dict, seed: int = 42, sim_speed: float = 2.5) -> None:
        self.cfg = cfg
        self.kin = DobotE6Kin()
        self.seed = seed
        self.sim_speed = max(0.2, float(sim_speed))
        self.lock = threading.Lock()
        self.cmd_q: queue.Queue[tuple[int, str, Any]] = queue.Queue()
        self._stop = threading.Event()

        # Estado del controlador Dobot V4
        self.q_deg = [float(v) for v in cfg["q_home_deg"]]
        self.enabled = False
        self.robot_mode = 4  # 4=DISABLED, 5=ENABLE(IDLE), 7=RUNNING
        self.speed_factor = int(cfg["speed_factor"])
        self.next_cmd_id = 0
        self.current_cmd_id = 0
        self.vacuum_on = False
        self.tool_do: dict[int, int] = {1: 0, 2: 0}
        self.ctrl_do: dict[int, int] = {}
        self.trail: deque[np.ndarray] = deque(maxlen=300)
        self.collisions: list[str] = []
        self.max_dq_deg = 0.0
        self.last_cmd = "Init"

        # Texturas reales extraidas de `TP Final/fotos_piezas/` (con respaldo procedural)
        w_mm, h_mm = cfg["mat_size_mm"]
        self.W_mat, self.H_mat = int(w_mm * PX_PER_MM), int(h_mm * PX_PER_MM)
        self.side_px = int(cfg["pieza_diametro_mm"] * PX_PER_MM)
        real_mat, real_pieces = _extract_real_textures(self.side_px, self.W_mat, self.H_mat)
        self.using_real_photos = bool(real_pieces)
        self.mat_tex = self._build_mat_texture(real_mat)
        self.cube_textures = self._load_cube_textures(real_pieces, self.side_px)
        self.cube_colors = [tuple(int(v) for v in np.median(t.reshape(-1, 3), axis=0)) for t in self.cube_textures]
        self.cam_dst_pts = np.array([[95, 70], [725, 82], [755, 575], [60, 560]], np.float64)
        self.cam_size = (820, 640)
        mat_corners = np.array([[0, 0], [w_mm, 0], [w_mm, h_mm], [0, h_mm]], np.float64)
        self.H_cam_to_mat = homografia(self.cam_dst_pts, mat_corners)
        self.H_matpx_to_cam = cv2.getPerspectiveTransform(
            np.array([[0, 0], [self.W_mat, 0], [self.W_mat, self.H_mat], [0, self.H_mat]], np.float32),
            self.cam_dst_pts.astype(np.float32),
        )
        self._cam_mask = cv2.warpPerspective(
            np.full((self.H_mat, self.W_mat), 255, np.uint8), self.H_matpx_to_cam, self.cam_size
        ) > 127
        # las piezas son discos: la camara virtual ve un circulo
        self._cube_mask_src = np.zeros((self.side_px, self.side_px), np.uint8)
        cv2.circle(self._cube_mask_src, (self.side_px // 2, self.side_px // 2), self.side_px // 2, 255, -1)

        self.cubes: list[dict[str, Any]] = []
        self.held_idx: int | None = None
        self.reset_cubes(seed)
        self.export_virtual_camera_files()

        self._worker = threading.Thread(target=self._motion_loop, daemon=True)
        self._worker.start()

    def _build_mat_texture(self, real_mat: np.ndarray | None) -> np.ndarray:
        if real_mat is not None:
            mat = real_mat.copy()
        else:
            mat = np.full((self.H_mat, self.W_mat, 3), (65, 115, 55), np.uint8)
            w_mm, h_mm = self.cfg["mat_size_mm"]
            for g in range(0, int(w_mm) + 1, 10):
                cv2.line(mat, (int(g * PX_PER_MM), 0), (int(g * PX_PER_MM), self.H_mat), (85, 135, 75), 1)
            for g in range(0, int(h_mm) + 1, 10):
                cv2.line(mat, (0, int(g * PX_PER_MM)), (self.W_mat, int(g * PX_PER_MM)), (85, 135, 75), 1)
        tcx, tcy = self.cfg["target_center_mat_mm"]
        hs = self.cfg["target_size_mm"][0] / 2.0
        cv2.rectangle(
            mat,
            (int((tcx - hs) * PX_PER_MM), int((tcy - hs) * PX_PER_MM)),
            (int((tcx + hs) * PX_PER_MM), int((tcy + hs) * PX_PER_MM)),
            (70, 70, 210),
            2,
        )
        return mat

    def _load_cube_textures(self, real_pieces: list[np.ndarray], side_px: int) -> list[np.ndarray]:
        fallback_colors = [(230, 235, 235), (225, 230, 232), (220, 228, 230)]
        out = []
        for i in range(3):
            if real_pieces:
                out.append(real_pieces[i % len(real_pieces)].copy())
            else:
                tex = np.full((side_px, side_px, 3), fallback_colors[i], np.uint8)
                cv2.rectangle(tex, (2, 2), (side_px - 3, side_px - 3), (170, 175, 180), 2)
                out.append(tex)
        return out

    def reset_cubes(self, seed: int | None = None) -> None:
        rng = np.random.default_rng(self.seed if seed is None else seed)
        w_mm, h_mm = self.cfg["mat_size_mm"]
        tcx, tcy = self.cfg["target_center_mat_mm"]
        pts: list[tuple[float, float]] = []
        while len(pts) < 3:
            xm, ym = float(rng.uniform(30, w_mm - 30)), float(rng.uniform(35, h_mm - 35))
            xr, yr = mat_to_robot_xy(xm, ym, self.cfg)
            r_xy = math.hypot(xr, yr)
            if not (215.0 <= r_xy <= float(self.cfg["r_max_mm"]) - 15.0):  # Limite fisico J3=-154 deg y alcance maximo
                continue
            if abs(xm - tcx) < 42 and abs(ym - tcy) < 42:
                continue
            if any(math.hypot(xm - px, ym - py) < 48 for px, py in pts):
                continue
            pts.append((xm, ym))
        with self.lock:
            while not self.cmd_q.empty():
                try:
                    self.cmd_q.get_nowait()
                except queue.Empty:
                    break
            self.cubes = []
            for i, (xm, ym) in enumerate(pts):
                xr, yr = mat_to_robot_xy(xm, ym, self.cfg)
                self.cubes.append({
                    "id": i + 1, "x": xr, "y": yr, "z": float(self.cfg["z_table_mm"]),
                    "angle": float(rng.uniform(-35, 35)),
                })
            self.q_deg = [float(v) for v in self.cfg["q_home_deg"]]
            self.vacuum_on = False
            self.held_idx = None
            self.robot_mode = 5 if self.enabled else 4
            self.trail.clear()
            self.collisions.clear()
            self.max_dq_deg = 0.0

    def render_virtual_camera(self, include_cubes: bool = True) -> np.ndarray:
        """Renderiza la mesa (con texturas reales si existen) y proyecta a la camara virtual."""
        top = self.mat_tex.copy()
        if include_cubes:
            side_px = self.side_px
            with self.lock:
                cubes_snap = sorted(enumerate(self.cubes), key=lambda it: it[1]["z"])
            for idx, c in cubes_snap:
                xm, ym = robot_to_mat_xy(c["x"], c["y"], self.cfg)
                cx, cy = xm * PX_PER_MM, ym * PX_PER_MM
                tex = self.cube_textures[idx]
                M = cv2.getRotationMatrix2D((side_px / 2.0, side_px / 2.0), -c["angle"], 1.0)
                M[0, 2] += cx - side_px / 2.0
                M[1, 2] += cy - side_px / 2.0
                warped_cube = cv2.warpAffine(tex, M, (self.W_mat, self.H_mat), borderValue=(0, 0, 0))
                mask = cv2.warpAffine(self._cube_mask_src, M, (self.W_mat, self.H_mat)) > 127
                top[mask] = warped_cube[mask]
        bg = np.full((self.cam_size[1], self.cam_size[0], 3), (38, 42, 46), np.uint8)
        warped = cv2.warpPerspective(top, self.H_matpx_to_cam, self.cam_size)
        bg[self._cam_mask] = warped[self._cam_mask]
        return bg

    def export_virtual_camera_files(self) -> None:
        cv2.imwrite(str(BASE_DIR / "virtual_bg.png"), self.render_virtual_camera(include_cubes=False))
        cv2.imwrite(str(BASE_DIR / "virtual_cam.png"), self.render_virtual_camera(include_cubes=True))
        w_mm, h_mm = self.cfg["mat_size_mm"]
        calib = {
            "H_px_to_mat": self.H_cam_to_mat.tolist(),
            "img_pts": self.cam_dst_pts.tolist(),
            "mat_pts_mm": [[0, 0], [w_mm, 0], [w_mm, h_mm], [0, h_mm]],
        }
        (BASE_DIR / "virtual_calibration.json").write_text(json.dumps(calib, indent=2), encoding="utf-8")

    def enqueue_motion(self, kind: str, target: Any) -> int:
        with self.lock:
            self.next_cmd_id += 1
            cid = self.next_cmd_id
            self.robot_mode = 7
        self.cmd_q.put((cid, kind, target))
        return cid

    def _set_vacuum_locked(self, on: bool) -> None:
        h = float(self.cfg["block_mm"])
        tcp = self.kin.fk(self.q_deg, include_tool=True)
        self.vacuum_on = on
        if on and self.held_idx is None:
            for idx, c in sorted(enumerate(self.cubes), key=lambda it: -it[1]["z"]):
                d_xy = math.hypot(tcp[0] - c["x"], tcp[1] - c["y"])
                d_z = abs(tcp[2] - (c["z"] + h))
                if d_xy <= 14.0 and d_z <= 12.0:
                    self.held_idx = idx
                    break
        elif not on and self.held_idx is not None:
            idx = self.held_idx
            c = self.cubes[idx]
            z_base = float(self.cfg["z_table_mm"])
            for j, other in enumerate(self.cubes):
                if j != idx and math.hypot(c["x"] - other["x"], c["y"] - other["y"]) < h * 0.9:
                    z_base = max(z_base, other["z"] + h)
            c["z"] = z_base
            self.held_idx = None

    def _update_held_cube_locked(self) -> None:
        if self.held_idx is None:
            return
        tcp = self.kin.fk(self.q_deg, include_tool=True)
        c = self.cubes[self.held_idx]
        c["x"], c["y"], c["z"] = tcp[0], tcp[1], max(float(self.cfg["z_table_mm"]), tcp[2] - float(self.cfg["block_mm"]))
        c["angle"] = tcp[5]

    def _motion_loop(self) -> None:
        while not self._stop.is_set():
            try:
                cid, kind, target = self.cmd_q.get(timeout=0.05)
            except queue.Empty:
                continue
            with self.lock:
                q_start = list(self.q_deg)
                speed = max(5, self.speed_factor)
            steps: list[list[float]] = []
            if kind in ("joint", "movj_pose"):
                q_end = list(target) if kind == "joint" else self.kin.ik(target, q_near=q_start)
                if q_end is None:
                    with self.lock:
                        self.collisions.append("IK sin solucion en MovJ")
                else:
                    deltas = [
                        _wrap_deg(b - a) if (lo <= -359 and lo <= a + _wrap_deg(b - a) <= hi) else (b - a)
                        for a, b, (lo, hi) in zip(q_start, q_end, JOINT_LIM_DEG)
                    ]
                    dur = max(0.08, max(abs(d) for d in deltas) / (1.2 * speed * self.sim_speed))
                    n = max(4, int(dur / 0.025))
                    # Polinomio quintico reposo-a-reposo (Craig Cap. 7 / jtraj): s(u) = 10u^3 - 15u^4 + 6u^5
                    steps = [[a + d * _quintic_s(k / n) for a, d in zip(q_start, deltas)] for k in range(1, n + 1)]
            elif kind == "movl_pose":
                p_start = self.kin.fk(q_start, include_tool=True)
                dist = float(np.linalg.norm(np.array(target[:3]) - np.array(p_start[:3])))
                dur = max(0.06, dist / (4.0 * speed * self.sim_speed))
                n = max(4, int(dur / 0.025))
                q_prev = q_start
                for k in range(1, n + 1):
                    t = _quintic_s(k / n)
                    p_k = [p_start[i] + (target[i] - p_start[i]) * t for i in range(3)] + [
                        _wrap_deg(p_start[i] + _wrap_deg(target[i] - p_start[i]) * t) for i in range(3, 6)
                    ]
                    q_k = self.kin.ik(p_k, q_near=q_prev)
                    if q_k is None:
                        with self.lock:
                            self.collisions.append("Punto intermedio inalcanzable en MovL (Craig §7.3)")
                        break
                    dq_step = max(abs(_wrap_deg(a - b)) for a, b in zip(q_k, q_prev))
                    with self.lock:
                        self.max_dq_deg = max(self.max_dq_deg, dq_step)
                    steps.append(q_k)
                    q_prev = q_k
            elif kind == "vacuum":
                with self.lock:
                    self._set_vacuum_locked(bool(target))
                self.export_virtual_camera_files()

            for q_step in steps:
                with self.lock:
                    self.q_deg = q_step
                    self._update_held_cube_locked()
                    p_tcp = self.kin.fk(q_step, include_tool=True)
                    if p_tcp[2] < float(self.cfg["z_table_mm"]) - 1.0:
                        self.collisions.append(f"Colision mesa Z={p_tcp[2]:.1f} mm")
                    self.trail.append(np.array(p_tcp[:3]))
                time.sleep(0.015)

            with self.lock:
                self.current_cmd_id = cid
                if self.cmd_q.empty():
                    self.robot_mode = 5 if self.enabled else 4

    def stacked_count(self) -> int:
        tx, ty = mat_to_robot_xy(*self.cfg["target_center_mat_mm"], self.cfg)
        hs = self.cfg["target_size_mm"][0] / 2.0
        with self.lock:
            return sum(
                1 for i, c in enumerate(self.cubes)
                if i != self.held_idx and abs(c["x"] - tx) <= hs and abs(c["y"] - ty) <= hs
            )

    def cam_panel_to_robot(self, px: int, py: int, panel_box: tuple[int, int, int, int] = CAM_PANEL_BOX) -> tuple[float, float] | None:
        """Convierte un pixel del panel de camara virtual a coordenadas (x, y) del robot (mm)."""
        x0, y0, pw, ph = panel_box
        if not (x0 <= px < x0 + pw and y0 <= py < y0 + ph):
            return None
        u = (px - x0) * (self.cam_size[0] / pw)
        v = (py - y0) * (self.cam_size[1] / ph)
        pt = self.H_cam_to_mat @ np.array([u, v, 1.0])
        xm, ym = float(pt[0] / pt[2]), float(pt[1] / pt[2])
        w_mm, h_mm = self.cfg["mat_size_mm"]
        if not (0.0 <= xm <= w_mm and 0.0 <= ym <= h_mm):
            return None
        return mat_to_robot_xy(float(np.clip(xm, 15.0, w_mm - 15.0)), float(np.clip(ym, 15.0, h_mm - 15.0)), self.cfg)

    def pick_cube_at(self, xr: float, yr: float, tol_mm: float = 25.0) -> int | None:
        with self.lock:
            best = min(range(len(self.cubes)), key=lambda i: math.hypot(self.cubes[i]["x"] - xr, self.cubes[i]["y"] - yr), default=None)
            if best is not None and math.hypot(self.cubes[best]["x"] - xr, self.cubes[best]["y"] - yr) <= tol_mm:
                return best
        return None

    def edit_cube(self, idx: int, xr: float | None = None, yr: float | None = None, d_ang: float = 0.0) -> None:
        with self.lock:
            if 0 <= idx < len(self.cubes):
                if xr is not None and yr is not None:
                    self.cubes[idx]["x"], self.cubes[idx]["y"], self.cubes[idx]["z"] = xr, yr, float(self.cfg["z_table_mm"])
                if d_ang:
                    self.cubes[idx]["angle"] = _wrap_deg(self.cubes[idx]["angle"] + d_ang)

    def handle_command(self, raw: str) -> str:
        """Interpreta un comando TCP Dobot V4 y devuelve 'err,{val},cmd;'."""
        cmd = raw.strip()
        m = re.match(r"^([A-Za-z0-9_]+)\((.*)\)$", cmd)
        if not m:
            return f"-10000,{{}},{cmd};"
        name, args_s = m.group(1), m.group(2).strip()
        low = name.lower()
        with self.lock:
            self.last_cmd = cmd

        def ok(val: str = "") -> str:
            return f"0,{{{val}}},{cmd};"

        if low in ("clearerror", "requestcontrol", "poweron", "stop", "pause", "continue"):
            return ok()
        if low == "enablerobot":
            with self.lock:
                self.enabled, self.robot_mode = True, 5
            return ok()
        if low == "disablerobot":
            with self.lock:
                self.enabled, self.robot_mode = False, 4
            return ok()
        if low == "speedfactor":
            nums = _parse_nums(args_s)
            if nums:
                with self.lock:
                    self.speed_factor = int(max(1, min(100, nums[0])))
            return ok()
        if low == "robotmode":
            with self.lock:
                return ok(str(self.robot_mode))
        if low == "getcurrentcommandid":
            with self.lock:
                return ok(str(self.current_cmd_id))
        if low == "robottype":
            return ok("150")
        if low == "getangle":
            with self.lock:
                return ok(",".join(f"{v:.2f}" for v in self.q_deg))
        if low == "getpose":
            with self.lock:
                p = self.kin.fk(self.q_deg, include_tool=True)
            return ok(",".join(f"{v:.2f}" for v in p))
        if low == "positivekin":
            nums = _parse_nums(args_s)
            if len(nums) < 6:
                return f"-20000,{{}},{cmd};"
            # tool=0 devuelve brida (Link6), coherente con check_dh_firmware()
            tool_idx = int(nums[7]) if len(nums) >= 8 else 0
            p = self.kin.fk(nums[:6], include_tool=(tool_idx != 0))
            return ok(",".join(f"{v:.2f}" for v in p))
        if low == "inversekin":
            nums = _parse_nums(args_s)
            if len(nums) < 6:
                return f"-20000,{{}},{cmd};"
            with self.lock:
                q_near = list(self.q_deg)
            sol = self.kin.ik(nums[:6], q_near=q_near, include_tool=True)
            return ok(",".join(f"{v:.2f}" for v in sol)) if sol else f"-1,{{}},{cmd};"
        if low in ("movj", "movl"):
            with self.lock:
                if not self.enabled:
                    return f"-1,{{}},{cmd};"
            mj = re.search(r"joint=\{([^}]+)\}", args_s)
            mp = re.search(r"pose=\{([^}]+)\}", args_s)
            if mj:
                vals = _parse_nums(mj.group(1))
                return ok(str(self.enqueue_motion("joint", vals[:6]))) if len(vals) >= 6 else f"-20000,{{}},{cmd};"
            if mp:
                vals = _parse_nums(mp.group(1))
                if len(vals) < 6:
                    return f"-20000,{{}},{cmd};"
                return ok(str(self.enqueue_motion("movj_pose" if low == "movj" else "movl_pose", vals[:6])))
            return f"-20000,{{}},{cmd};"
        if low in ("tooldo", "tooldoinstant", "do", "doinstant"):
            nums = [int(x) for x in _parse_nums(args_s)]
            if len(nums) >= 2:
                idx, val = nums[0], nums[1]
                with self.lock:
                    (self.tool_do if low.startswith("tool") else self.ctrl_do)[idx] = val
                if idx == int(self.cfg["vacuum_do"]):
                    self.enqueue_motion("vacuum", bool(val))
            return ok()
        if low == "tooldi":
            with self.lock:
                return ok("1" if self.held_idx is not None else "0")
        if low == "resettwin":
            nums = [int(float(x)) for x in re.findall(r"[-+]?\d+", args_s)]
            self.reset_cubes(nums[0] if nums else int(time.time() * 1000) % 100000)
            self.export_virtual_camera_files()
            return ok("RESET")
        return ok()


# === 3. SERVIDOR TCP DOBOT V4 ===
class _DobotTCPHandler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        twin: DigitalTwin = self.server.twin  # type: ignore[attr-defined]
        for raw_line in self.rfile:
            text = raw_line.decode("utf-8", errors="ignore").strip()
            if not text:
                continue
            reply = twin.handle_command(text)
            self.wfile.write(reply.encode("utf-8"))
            self.wfile.flush()


class DobotV4Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, host: str, port: int, twin: DigitalTwin) -> None:
        self.twin = twin
        super().__init__((host, port), _DobotTCPHandler)


# === 4. RENDERIZADOR 3D + PANEL DE TELEMETRIA (OPENCV PURO) ===
def _project_pts(pts3d: np.ndarray, yaw_deg: float, pitch_deg: float, dist: float, size: tuple[int, int]) -> np.ndarray:
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    target = np.array([220.0, 0.0, 110.0])
    cam = target + dist * np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)])
    fwd = (target - cam) / np.linalg.norm(target - cam)
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    rel = np.atleast_2d(pts3d) - cam
    z = np.maximum(20.0, rel @ fwd)
    f = size[0] * 0.92
    u = size[0] * 0.5 + f * (rel @ right) / z
    v = size[1] * 0.52 - f * (rel @ up) / z
    return np.column_stack([u, v]).astype(np.int32)


def render_dashboard(twin: DigitalTwin, yaw: float = -40.0, pitch: float = 30.0, dist: float = 760.0) -> np.ndarray:
    canvas = np.full((H3, W3 + WR, 3), (24, 27, 32), np.uint8)
    v3d = canvas[:, :W3]

    # Plancha de corte y cuadrado objetivo 4x4 cm en 3D
    w_mm, h_mm = twin.cfg["mat_size_mm"]
    z0 = float(twin.cfg["z_table_mm"])
    mat_3d = np.array([[*mat_to_robot_xy(x, y, twin.cfg), z0] for x, y in ((0, 0), (w_mm, 0), (w_mm, h_mm), (0, h_mm))])
    cv2.fillConvexPoly(v3d, _project_pts(mat_3d, yaw, pitch, dist, (W3, H3)), (52, 92, 46))
    cv2.polylines(v3d, [_project_pts(mat_3d, yaw, pitch, dist, (W3, H3))], True, (110, 175, 100), 2, cv2.LINE_AA)

    tx, ty = mat_to_robot_xy(*twin.cfg["target_center_mat_mm"], twin.cfg)
    hs = twin.cfg["target_size_mm"][0] / 2.0
    tgt_3d = np.array([[tx - hs, ty - hs, z0 + 0.5], [tx + hs, ty - hs, z0 + 0.5], [tx + hs, ty + hs, z0 + 0.5], [tx - hs, ty + hs, z0 + 0.5]])
    cv2.polylines(v3d, [_project_pts(tgt_3d, yaw, pitch, dist, (W3, H3))], True, (80, 90, 240), 2, cv2.LINE_AA)

    # Ejes base del robot
    axes = _project_pts(np.array([[0, 0, 0], [80, 0, 0], [0, 80, 0], [0, 0, 80]], float), yaw, pitch, dist, (W3, H3))
    for k, col in enumerate(((60, 60, 230), (60, 220, 60), (230, 140, 60)), 1):
        cv2.line(v3d, tuple(axes[0]), tuple(axes[k]), col, 2, cv2.LINE_AA)

    # Cubos 20x20x20 mm en 3D (color muestreado de las fotos reales)
    s = float(twin.cfg["block_mm"]) / 2.0
    cube_cols = twin.cube_colors
    with twin.lock:
        cubes_copy = [dict(c) for c in twin.cubes]
        q_copy = list(twin.q_deg)
        trail_copy = list(twin.trail)
        vac, mode, held, last_cmd, n_col = twin.vacuum_on, twin.robot_mode, twin.held_idx, twin.last_cmd, len(twin.collisions)

    for idx, c in sorted(enumerate(cubes_copy), key=lambda it: it[1]["z"]):
        rad = math.radians(c["angle"])
        ca, sa = math.cos(rad), math.sin(rad)
        base_v = np.array([[-s, -s], [s, -s], [s, s], [-s, s]]) @ np.array([[ca, sa], [-sa, ca]])
        bot = np.column_stack([base_v[:, 0] + c["x"], base_v[:, 1] + c["y"], np.full(4, c["z"])])
        top = np.column_stack([base_v[:, 0] + c["x"], base_v[:, 1] + c["y"], np.full(4, c["z"] + 2 * s)])
        pb, pt = _project_pts(bot, yaw, pitch, dist, (W3, H3)), _project_pts(top, yaw, pitch, dist, (W3, H3))
        col = cube_cols[idx % 3]
        for k in range(4):
            kn = (k + 1) % 4
            cv2.fillConvexPoly(v3d, np.array([pb[k], pb[kn], pt[kn], pt[k]]), tuple(int(v * 0.72) for v in col))
            cv2.polylines(v3d, [np.array([pb[k], pb[kn], pt[kn], pt[k]])], True, (30, 30, 30), 1, cv2.LINE_AA)
        cv2.fillConvexPoly(v3d, pt, col)
        cv2.polylines(v3d, [pt], True, (255, 255, 255), 1, cv2.LINE_AA)

    # Estela TCP y brazo articulado Dobot Magician E6
    if len(trail_copy) >= 2:
        pts_t = _project_pts(np.array(trail_copy), yaw, pitch, dist, (W3, H3))
        cv2.polylines(v3d, [pts_t], False, (0, 210, 210), 1, cv2.LINE_AA)

    frames = twin.kin.fk_frames(q_copy, include_tool=True)
    j_pts = _project_pts(np.array([T[:3, 3] for T in frames]), yaw, pitch, dist, (W3, H3))
    for i in range(len(j_pts) - 1):
        col = (0, 230, 120) if (i == len(j_pts) - 2 and vac) else ((225, 225, 230) if i < 6 else (80, 190, 255))
        cv2.line(v3d, tuple(j_pts[i]), tuple(j_pts[i + 1]), col, 6 if i < 5 else 4, cv2.LINE_AA)
    for i, pt in enumerate(j_pts):
        cv2.circle(v3d, tuple(pt), 6 if i < 6 else 5, (40, 120, 255) if i < 6 else (0, 255, 160), -1, cv2.LINE_AA)

    # Panel derecho: camara virtual + telemetria
    cam_img = cv2.resize(twin.render_virtual_camera(True), (WR - 20, 340))
    canvas[10:350, W3 + 10 : W3 + WR - 10] = cam_img
    cv2.putText(canvas, "Camara Cenital Virtual", (W3 + 18, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)

    tcp = twin.kin.fk(q_copy, include_tool=True)
    lines = [
        f"GEMELO DIGITAL DOBOT E6 (URDF)",
        f"Modo: {mode} | Vacio: {'ON' if vac else 'OFF'} | Held: {held + 1 if held is not None else '-'}",
        f"TCP: X={tcp[0]:.1f} Y={tcp[1]:.1f} Z={tcp[2]:.1f} mm",
        f"RPY: {tcp[3]:.1f}, {tcp[4]:.1f}, {tcp[5]:.1f} deg",
        "J1-3: " + ", ".join(f"{v:.1f}" for v in q_copy[:3]),
        "J4-6: " + ", ".join(f"{v:.1f}" for v in q_copy[3:]),
        f"Apilados en 4x4: {twin.stacked_count()}/3 | Colisiones: {n_col}",
        f"Ultimo cmd: {last_cmd[:42]}",
        "[3D: rotar | Cam: arrastrar/rueda pieza | ,/.: girar | r/n: reset | q: salir]",
    ]
    for i, txt in enumerate(lines):
        col = (90, 235, 160) if i == 0 else ((180, 185, 195) if i < 8 else (130, 140, 150))
        cv2.putText(canvas, txt, (W3 + 16, 385 + i * 27), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return canvas


class BotGemelo:
    """Adaptador con la interfaz de DobotTCP.Dobot que habla directo con el gemelo (sin TCP).
    Permite correr el programa principal completo (vision + planificador + robot) contra el gemelo."""

    def __init__(self, twin: "DigitalTwin"):
        self.twin = twin
        self.log: list[str] = []

    def esperar(self) -> None:
        while self.twin.robot_mode == 7 or not self.twin.cmd_q.empty():
            time.sleep(0.01)

    def _send(self, cmd: str):
        self.log.append(cmd)
        r = self.twin.handle_command(cmd)
        m = re.match(r"^(-?\d+),\{(.*)\},", r)
        code = m.group(1) if m else "-1"
        if code != "0":
            raise RuntimeError(f"Gemelo: error {code} en {cmd}")
        return ("No error", m.group(2), cmd)

    def Connect(self): return None
    def Disconnect(self): return None
    def SetWaitForMotion(self, v): return None
    def SetRaiseOnError(self, v): return None
    def ClearError(self): return self._send("ClearError()")
    def EnableRobot(self): return self._send("EnableRobot()")
    def DisableRobot(self): return self._send("DisableRobot()")
    def SpeedFactor(self, v): return self._send(f"SpeedFactor({v})")
    def RobotMode(self): return self._send("RobotMode()")
    def MovJ(self, t): return self._send(f"MovJ({t})")
    def MovL(self, t): return self._send(f"MovL({t})")
    def ToolDO(self, i, v): return self._send(f"ToolDO({i},{v})")
    def DO(self, i, v): return self._send(f"DO({i},{v})")
    def ToolDI(self, i):
        self.esperar()
        return self._send(f"ToolDI({i})")
    def DI(self, i): return self.ToolDI(i)
    def GetPose(self, user=0, tool=0):
        self.esperar()
        return self._send("GetPose()")
    def InverseKin(self, *p): return self._send("InverseKin(" + ",".join(str(v) for v in p) + ")")


def run_self_test(n_seeds: int = 10) -> int:
    """Bateria de robustez: tests negativos de seguridad + N escenas aleatorias resueltas por el
    programa principal completo (percibir -> planificar -> ejecutar) contra el gemelo."""
    import contextlib
    import io
    from dobot_pick_place import correr

    sim_cfg = build_sim_cfg()
    twin = DigitalTwin(sim_cfg, seed=1, sim_speed=25.0)
    ctrl = DobotController(sim_cfg, dry_run=True)
    ok_all = True
    pos_errs: list[float] = []
    max_dq_all, total_col = 0.0, 0

    # 1. Tests negativos de seguridad (limites de espacio de trabajo y mesa vacia)
    bad_poses = [
        ("r<r_min", (sim_cfg["r_min_mm"] - 20.0, 0.0, 100.0)),
        ("r>r_max", (sim_cfg["r_max_mm"] + 20.0, 0.0, 100.0)),
        ("z<z_min", (250.0, 0.0, sim_cfg["z_min_mm"] - 3.0)),
    ]
    for label, p in bad_poses:
        try:
            ctrl.validate_pose(*p)
            print(f"[FAIL] Seguridad {label} no fue rechazada")
            ok_all = False
        except ValueError:
            pass
    empty_det = detect_blocks(twin.render_virtual_camera(False), twin.H_cam_to_mat, sim_cfg)
    if len(empty_det) != 0:
        print(f"[FAIL] Mesa vacia detecto {len(empty_det)} falsos positivos")
        ok_all = False

    # 2. N semillas: el programa principal resuelve cada escena en el gemelo
    calib = {"H": twin.H_cam_to_mat, "camera": None}
    for seed in range(1, n_seeds + 1):
        twin.reset_cubes(seed)
        gt = [(c["x"], c["y"]) for c in twin.cubes]
        bot = BotGemelo(twin)
        first = detect_blocks(twin.render_virtual_camera(True), twin.H_cam_to_mat, sim_cfg)
        for b in first:
            pos_errs.append(min(math.hypot(b["x_mm"] - gx, b["y_mm"] - gy) for gx, gy in gt))

        def foto():
            bot.esperar()
            return twin.render_virtual_camera(True)

        with contextlib.redirect_stdout(io.StringIO()):
            with DobotController(sim_cfg, dry_run=True, bot=bot) as c:
                bot.SpeedFactor(100)
                correr(c, foto, calib, sim_cfg, mover_para_foto=False)
        bot.esperar()
        max_dq_all = max(max_dq_all, twin.max_dq_deg)
        total_col += len(twin.collisions)
        if twin.stacked_count() != 3 or twin.collisions or twin.max_dq_deg > 45.0:
            print(f"[FAIL] Seed {seed}: apilados={twin.stacked_count()}/3 col={len(twin.collisions)} max_dq={twin.max_dq_deg:.1f}")
            ok_all = False

    twin._stop.set()
    status = "PASS" if ok_all else "FAIL"
    mean_err = float(np.mean(pos_errs)) if pos_errs else float("nan")
    max_err = float(np.max(pos_errs)) if pos_errs else float("nan")
    print(
        f"[SELF-TEST {status}] {n_seeds} semillas + 4 tests negativos | "
        f"err_vision_medio={mean_err:.2f} mm (max {max_err:.2f} mm) | "
        f"max_salto_IK={max_dq_all:.1f} deg | colisiones={total_col}"
    )
    return 0 if ok_all else 1


def main() -> None:
    ap = argparse.ArgumentParser(description="Gemelo Digital TCP/IP + 3D del Dobot Magician E6")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=29999)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--sim-speed", type=float, default=2.5, help="Aceleracion de la animacion (default 2.5x)")
    ap.add_argument("--headless", action="store_true", help="Sin ventana OpenCV (para tests automaticos)")
    ap.add_argument("--reset", action="store_true", help="Resetea el gemelo digital ya abierto via TCP")
    ap.add_argument("--self-test", action="store_true", help="Corre bateria de robustez (10 semillas + seguridad)")
    args = ap.parse_args()

    if args.self_test:
        raise SystemExit(run_self_test(10))

    if args.reset:
        import socket
        with socket.create_connection((args.host, args.port), timeout=3.0) as s:
            s.sendall(b"ResetTwin()\n")
            print("[GEMELO] Reset OK:", s.recv(256).decode().strip())
        return

    twin = DigitalTwin(build_sim_cfg(), seed=args.seed, sim_speed=args.sim_speed)
    server = DobotV4Server(args.host, args.port, twin)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[GEMELO] Servidor Dobot V4 activo en {args.host}:{args.port} | fotos_reales={twin.using_real_photos} ({PHOTOS_DIR})")
    print(f"[GEMELO] Camara virtual exportada: virtual_cam.png, virtual_bg.png, virtual_calibration.json")

    try:
        if args.headless:
            cv2.imwrite(str(BASE_DIR / "gemelo_snapshot.png"), render_dashboard(twin))
            while True:
                time.sleep(0.2)
        else:
            win = "Gemelo Digital - Dobot Magician E6"
            ui: dict[str, Any] = {"yaw": -40.0, "pitch": 30.0, "drag_3d": False, "sel": None, "drag_c": False, "x": 0, "y": 0}

            def on_mouse(ev: int, x: int, y: int, flags: int, _p: Any) -> None:
                rob = twin.cam_panel_to_robot(x, y)
                if ev == cv2.EVENT_LBUTTONDOWN:
                    if rob is not None:
                        idx = twin.pick_cube_at(*rob)
                        ui["sel"], ui["drag_c"] = idx, idx is not None
                    else:
                        ui.update(drag_3d=True, x=x, y=y)
                elif ev == cv2.EVENT_LBUTTONUP:
                    if ui["drag_c"]:
                        twin.export_virtual_camera_files()
                    ui["drag_3d"], ui["drag_c"] = False, False
                elif ev == cv2.EVENT_MOUSEMOVE:
                    if ui["drag_c"] and ui["sel"] is not None and rob is not None:
                        twin.edit_cube(ui["sel"], rob[0], rob[1])
                    elif ui["drag_3d"]:
                        ui["yaw"] -= (x - ui["x"]) * 0.4
                        ui["pitch"] = float(np.clip(ui["pitch"] + (y - ui["y"]) * 0.3, 5.0, 85.0))
                        ui["x"], ui["y"] = x, y
                elif ev == cv2.EVENT_MOUSEWHEEL and rob is not None:
                    idx = twin.pick_cube_at(*rob)
                    if idx is not None:
                        ui["sel"] = idx
                        twin.edit_cube(idx, d_ang=10.0 if flags > 0 else -10.0)
                        twin.export_virtual_camera_files()

            cv2.namedWindow(win)
            cv2.setMouseCallback(win, on_mouse)
            while True:
                cv2.imshow(win, render_dashboard(twin, ui["yaw"], ui["pitch"]))
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    twin.reset_cubes()
                    twin.export_virtual_camera_files()
                if key == ord("n"):
                    twin.reset_cubes(int(time.time() * 1000) % 100000)
                    twin.export_virtual_camera_files()
                if key in (ord(","), ord(".")) and ui["sel"] is not None:
                    twin.edit_cube(ui["sel"], d_ang=-10.0 if key == ord(",") else 10.0)
                    twin.export_virtual_camera_files()
                if key == ord("s"):
                    twin.export_virtual_camera_files()
                    cv2.imwrite(str(BASE_DIR / "gemelo_snapshot.png"), render_dashboard(twin, ui["yaw"], ui["pitch"]))
            cv2.destroyAllWindows()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.imwrite(str(BASE_DIR / "gemelo_snapshot.png"), render_dashboard(twin))
        twin._stop.set()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
