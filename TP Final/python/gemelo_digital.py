"""
gemelo_digital.py — Gemelo Digital del Dobot Magician E6 (URDF + TCP/IP V4 + Visor 3D).

Levanta un servidor TCP Dobot V4 real en 127.0.0.1:29999 compatible con DobotTCP 1.2.0,
simula cinematica FK/IK exacta del URDF, fisica de ventosa/apilado y camara cenital virtual.
Permite cargar fotos reales de la plancha y cubos desde `assets_gemelo/`.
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
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from dobot_pick_place import CFG
from vision import PX_PER_MM, compute_homography, mat_to_robot_xy

# === 1. CINEMATICA EXACTA DEL URDF (me6_robot.urdf) ===
DH_D = (166.80, 0.0, 0.0, 86.00, 101.00, 47.00)
DH_A = (0.0, 189.06, 160.00, 0.0, 0.0, 0.0)
DH_ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)
DH_OFFSET = (-math.pi / 2, math.pi / 2, 0.0, math.pi / 2, 0.0, 0.0)
L_TOOL_MM = 65.0
JOINT_LIM_DEG = [(-359.2, 359.2), (-135.0, 135.0), (-154.0, 154.0), (-160.0, 160.0), (-173.0, 173.0), (-359.2, 359.2)]
BASE_DIR = Path(__file__).resolve().parent
ASSETS_DIR = BASE_DIR / "assets_gemelo"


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
        az = math.degrees(math.atan2(pose[1], pose[0])) if math.hypot(pose[0], pose[1]) > 1e-3 else 0.0
        seeds: list[list[float]] = []
        if q_near is not None:
            seeds.append(list(q_near))
        seeds.extend([
            [_wrap_deg(az + 90.0), -25.0, -85.0, 20.0, 90.0, _wrap_deg(pose[5])],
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
def _load_asset_image(stem: str) -> np.ndarray | None:
    for ext in (".png", ".jpg", ".jpeg", ".bmp", ".webp"):
        p = ASSETS_DIR / f"{stem}{ext}"
        if p.exists():
            img = cv2.imread(str(p))
            if img is not None:
                return img
    return None


def _square_crop(img: np.ndarray, size: int) -> np.ndarray:
    h, w = img.shape[:2]
    m = min(h, w)
    crop = img[(h - m) // 2 : (h + m) // 2, (w - m) // 2 : (w + m) // 2]
    return cv2.resize(crop, (size, size), interpolation=cv2.INTER_AREA)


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
        self.trail: list[np.ndarray] = []
        self.collisions: list[str] = []
        self.last_cmd = "Init"

        # Texturas reales opcionales en assets_gemelo/
        w_mm, h_mm = cfg["mat_size_mm"]
        self.W_mat, self.H_mat = int(w_mm * PX_PER_MM), int(h_mm * PX_PER_MM)
        self.mat_tex = self._build_mat_texture()
        self.cube_textures = self._load_cube_textures()
        self.cam_dst_pts = np.array([[95, 70], [725, 82], [755, 575], [60, 560]], np.float64)
        self.cam_size = (820, 640)
        mat_corners = np.array([[0, 0], [w_mm, 0], [w_mm, h_mm], [0, h_mm]], np.float64)
        self.H_cam_to_mat = compute_homography(self.cam_dst_pts, mat_corners)
        self.H_matpx_to_cam = cv2.getPerspectiveTransform(
            np.array([[0, 0], [self.W_mat, 0], [self.W_mat, self.H_mat], [0, self.H_mat]], np.float32),
            self.cam_dst_pts.astype(np.float32),
        )

        self.cubes: list[dict[str, Any]] = []
        self.held_idx: int | None = None
        self.reset_cubes(seed)
        self.export_virtual_camera_files()

        self._worker = threading.Thread(target=self._motion_loop, daemon=True)
        self._worker.start()

    def _build_mat_texture(self) -> np.ndarray:
        real_mat = _load_asset_image("plancha")
        if real_mat is not None:
            mat = cv2.resize(real_mat, (self.W_mat, self.H_mat), interpolation=cv2.INTER_AREA)
        else:
            mat = np.full((self.H_mat, self.W_mat, 3), (65, 115, 55), np.uint8)
            w_mm, h_mm = self.cfg["mat_size_mm"]
            for g in range(0, int(w_mm) + 1, 10):
                cv2.line(mat, (int(g * PX_PER_MM), 0), (int(g * PX_PER_MM), self.H_mat), (85, 135, 75), 1)
            for g in range(0, int(h_mm) + 1, 10):
                cv2.line(mat, (0, int(g * PX_PER_MM)), (self.W_mat, int(g * PX_PER_MM)), (85, 135, 75), 1)
        tcx, tcy = self.cfg["target_center_mat_mm"]
        hs = self.cfg["target_square_mm"] / 2.0
        cv2.rectangle(
            mat,
            (int((tcx - hs) * PX_PER_MM), int((tcy - hs) * PX_PER_MM)),
            (int((tcx + hs) * PX_PER_MM), int((tcy + hs) * PX_PER_MM)),
            (70, 70, 210),
            2,
        )
        return mat

    def _load_cube_textures(self) -> list[np.ndarray]:
        side_px = int(self.cfg["block_mm"] * PX_PER_MM)
        fallback_colors = [(55, 175, 235), (75, 145, 225), (145, 195, 230)]
        generic = _load_asset_image("cubo")
        out = []
        for i in range(3):
            img = _load_asset_image(f"cubo_{i + 1}") or generic
            if img is not None:
                out.append(_square_crop(img, side_px))
            else:
                tex = np.full((side_px, side_px, 3), fallback_colors[i], np.uint8)
                cv2.rectangle(tex, (2, 2), (side_px - 3, side_px - 3), (40, 90, 140), 2)
                out.append(tex)
        return out

    def reset_cubes(self, seed: int | None = None) -> None:
        rng = np.random.default_rng(self.seed if seed is None else seed)
        w_mm, h_mm = self.cfg["mat_size_mm"]
        tcx, tcy = self.cfg["target_center_mat_mm"]
        pts: list[tuple[float, float]] = []
        while len(pts) < 3:
            xm, ym = float(rng.uniform(30, w_mm - 30)), float(rng.uniform(35, h_mm - 35))
            if abs(xm - tcx) < 42 and abs(ym - tcy) < 42:
                continue
            if any(math.hypot(xm - px, ym - py) < 48 for px, py in pts):
                continue
            pts.append((xm, ym))
        with self.lock:
            self.cubes = []
            for i, (xm, ym) in enumerate(pts):
                xr, yr = mat_to_robot_xy(xm, ym, self.cfg)
                self.cubes.append({
                    "id": i + 1, "x": xr, "y": yr, "z": float(self.cfg["z_table_mm"]),
                    "angle": float(rng.uniform(-35, 35)),
                })
            self.held_idx = None
            self.trail.clear()
            self.collisions.clear()

    def render_virtual_camera(self, include_cubes: bool = True) -> np.ndarray:
        """Renderiza la mesa (con texturas reales si existen) y proyecta a la camara virtual."""
        top = self.mat_tex.copy()
        if include_cubes:
            ox, oy = self.cfg["mat_origin_robot_mm"]
            side_px = int(self.cfg["block_mm"] * PX_PER_MM)
            with self.lock:
                cubes_snap = sorted(enumerate(self.cubes), key=lambda it: it[1]["z"])
            for idx, c in cubes_snap:
                xm, ym = c["x"] - ox, c["y"] - oy
                cx, cy = xm * PX_PER_MM, ym * PX_PER_MM
                tex = self.cube_textures[idx]
                M = cv2.getRotationMatrix2D((side_px / 2.0, side_px / 2.0), -c["angle"], 1.0)
                M[0, 2] += cx - side_px / 2.0
                M[1, 2] += cy - side_px / 2.0
                warped_cube = cv2.warpAffine(tex, M, (self.W_mat, self.H_mat), borderValue=(0, 0, 0))
                mask = cv2.warpAffine(np.full((side_px, side_px), 255, np.uint8), M, (self.W_mat, self.H_mat))
                top[mask > 127] = warped_cube[mask > 127]
        bg = np.full((self.cam_size[1], self.cam_size[0], 3), (38, 42, 46), np.uint8)
        warped = cv2.warpPerspective(top, self.H_matpx_to_cam, self.cam_size)
        mask = cv2.warpPerspective(np.full((self.H_mat, self.W_mat), 255, np.uint8), self.H_matpx_to_cam, self.cam_size)
        bg[mask > 127] = warped[mask > 127]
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
            for idx, c in enumerate(self.cubes):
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
            if kind == "joint":
                q_end = list(target)
                dur = max(0.08, max(abs(a - b) for a, b in zip(q_end, q_start)) / (1.2 * speed * self.sim_speed))
                n = max(4, int(dur / 0.025))
                steps = [[a + (b - a) * (k / n) for a, b in zip(q_start, q_end)] for k in range(1, n + 1)]
            elif kind == "movj_pose":
                q_end = self.kin.ik(target, q_near=q_start)
                if q_end is not None:
                    dur = max(0.08, max(abs(a - b) for a, b in zip(q_end, q_start)) / (1.2 * speed * self.sim_speed))
                    n = max(4, int(dur / 0.025))
                    steps = [[a + (b - a) * (k / n) for a, b in zip(q_start, q_end)] for k in range(1, n + 1)]
            elif kind == "movl_pose":
                p_start = self.kin.fk(q_start, include_tool=True)
                dist = float(np.linalg.norm(np.array(target[:3]) - np.array(p_start[:3])))
                dur = max(0.06, dist / (4.0 * speed * self.sim_speed))
                n = max(4, int(dur / 0.025))
                q_prev = q_start
                for k in range(1, n + 1):
                    t = k / n
                    p_k = [p_start[i] + (target[i] - p_start[i]) * t for i in range(6)]
                    q_k = self.kin.ik(p_k, q_near=q_prev)
                    if q_k is None:
                        break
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
                    if len(self.trail) > 300:
                        self.trail.pop(0)
                time.sleep(0.015)

            with self.lock:
                self.current_cmd_id = cid
                if self.cmd_q.empty():
                    self.robot_mode = 5 if self.enabled else 4

    def stacked_count(self) -> int:
        tx, ty = mat_to_robot_xy(*self.cfg["target_center_mat_mm"], self.cfg)
        hs = self.cfg["target_square_mm"] / 2.0
        with self.lock:
            return sum(1 for c in self.cubes if abs(c["x"] - tx) <= hs and abs(c["y"] - ty) <= hs)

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
            nums = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", args_s)]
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
            nums = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", args_s)]
            if len(nums) < 6:
                return f"-20000,{{}},{cmd};"
            # tool=0 devuelve brida (Link6), coherente con check_dh_firmware()
            tool_idx = int(nums[7]) if len(nums) >= 8 else 0
            p = self.kin.fk(nums[:6], include_tool=(tool_idx != 0))
            return ok(",".join(f"{v:.2f}" for v in p))
        if low == "inversekin":
            nums = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+", args_s)]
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
                vals = [float(v) for v in mj.group(1).split(",")]
                return ok(str(self.enqueue_motion("joint", vals[:6])))
            if mp:
                vals = [float(v) for v in mp.group(1).split(",")]
                return ok(str(self.enqueue_motion("movj_pose" if low == "movj" else "movl_pose", vals[:6])))
            return f"-20000,{{}},{cmd};"
        if low in ("tooldo", "tooldoinstant", "do", "doinstant"):
            nums = [int(float(x)) for x in re.findall(r"[-+]?\d*\.?\d+", args_s)]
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
    W3, H3, WR = 760, 640, 480
    canvas = np.full((H3, W3 + WR, 3), (24, 27, 32), np.uint8)
    v3d = canvas[:, :W3]

    # Plancha de corte y cuadrado objetivo 4x4 cm en 3D
    w_mm, h_mm = twin.cfg["mat_size_mm"]
    ox, oy = twin.cfg["mat_origin_robot_mm"]
    z0 = float(twin.cfg["z_table_mm"])
    mat_3d = np.array([[ox, oy, z0], [ox + w_mm, oy, z0], [ox + w_mm, oy + h_mm, z0], [ox, oy + h_mm, z0]])
    cv2.fillConvexPoly(v3d, _project_pts(mat_3d, yaw, pitch, dist, (W3, H3)), (52, 92, 46))
    cv2.polylines(v3d, [_project_pts(mat_3d, yaw, pitch, dist, (W3, H3))], True, (110, 175, 100), 2, cv2.LINE_AA)

    tx, ty = mat_to_robot_xy(*twin.cfg["target_center_mat_mm"], twin.cfg)
    hs = twin.cfg["target_square_mm"] / 2.0
    tgt_3d = np.array([[tx - hs, ty - hs, z0 + 0.5], [tx + hs, ty - hs, z0 + 0.5], [tx + hs, ty + hs, z0 + 0.5], [tx - hs, ty + hs, z0 + 0.5]])
    cv2.polylines(v3d, [_project_pts(tgt_3d, yaw, pitch, dist, (W3, H3))], True, (80, 90, 240), 2, cv2.LINE_AA)

    # Ejes base del robot
    axes = _project_pts(np.array([[0, 0, 0], [80, 0, 0], [0, 80, 0], [0, 0, 80]], float), yaw, pitch, dist, (W3, H3))
    for k, col in enumerate(((60, 60, 230), (60, 220, 60), (230, 140, 60)), 1):
        cv2.line(v3d, tuple(axes[0]), tuple(axes[k]), col, 2, cv2.LINE_AA)

    # Cubos 20x20x20 mm en 3D
    s = float(twin.cfg["block_mm"]) / 2.0
    cube_cols = [(55, 175, 235), (75, 145, 225), (145, 195, 230)]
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
        "[Drag: rotar | r: reset | s: foto | q: salir]",
    ]
    for i, txt in enumerate(lines):
        col = (90, 235, 160) if i == 0 else ((180, 185, 195) if i < 8 else (130, 140, 150))
        cv2.putText(canvas, txt, (W3 + 16, 385 + i * 27), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    return canvas


def main() -> None:
    ap = argparse.ArgumentParser(description="Gemelo Digital TCP/IP + 3D del Dobot Magician E6")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=29999)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--sim-speed", type=float, default=2.5, help="Aceleracion de la animacion (default 2.5x)")
    ap.add_argument("--headless", action="store_true", help="Sin ventana OpenCV (para tests automaticos)")
    args = ap.parse_args()

    twin = DigitalTwin(CFG, seed=args.seed, sim_speed=args.sim_speed)
    server = DobotV4Server(args.host, args.port, twin)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[GEMELO] Servidor Dobot V4 activo en {args.host}:{args.port} | assets={ASSETS_DIR}")
    print(f"[GEMELO] Camara virtual exportada: virtual_cam.png, virtual_bg.png, virtual_calibration.json")

    try:
        if args.headless:
            while True:
                time.sleep(0.2)
        else:
            win = "Gemelo Digital - Dobot Magician E6"
            cam_state = {"yaw": -40.0, "pitch": 30.0, "drag": False, "x": 0, "y": 0}

            def on_mouse(ev: int, x: int, y: int, _f: int, _p: Any) -> None:
                if ev == cv2.EVENT_LBUTTONDOWN:
                    cam_state.update(drag=True, x=x, y=y)
                elif ev == cv2.EVENT_LBUTTONUP:
                    cam_state["drag"] = False
                elif ev == cv2.EVENT_MOUSEMOVE and cam_state["drag"]:
                    cam_state["yaw"] -= (x - cam_state["x"]) * 0.4
                    cam_state["pitch"] = float(np.clip(cam_state["pitch"] + (y - cam_state["y"]) * 0.3, 5.0, 85.0))
                    cam_state["x"], cam_state["y"] = x, y

            cv2.namedWindow(win)
            cv2.setMouseCallback(win, on_mouse)
            while True:
                cv2.imshow(win, render_dashboard(twin, cam_state["yaw"], cam_state["pitch"]))
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    twin.reset_cubes()
                    twin.export_virtual_camera_files()
                if key == ord("s"):
                    twin.export_virtual_camera_files()
                    cv2.imwrite(str(BASE_DIR / "gemelo_snapshot.png"), render_dashboard(twin, cam_state["yaw"], cam_state["pitch"]))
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
