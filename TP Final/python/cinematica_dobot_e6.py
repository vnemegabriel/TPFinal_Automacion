"""
cinematica_dobot_e6.py — Cinematica directa (FK) e inversa (IK) del Dobot
Magician E6 (6 GDL, DH estandar UR-style, Euler XYZ fijo).
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

DEFAULT_DH_MM: Dict[str, float] = {
    "d1": 167.0,
    "a2": -189.0,
    "a3": -167.0,
    "d4": 101.0,
    "d5": 86.0,
    "d6": 65.0,
}

JOINT_LIMITS_DEG: List[Tuple[float, float]] = [
    (-360.0, 360.0),
    (-135.0, 135.0),
    (-154.0, 154.0),
    (-160.0, 160.0),
    (-173.0, 173.0),
    (-360.0, 360.0),
]

ALPHAS_RAD = (math.pi / 2.0, 0.0, 0.0, math.pi / 2.0, -math.pi / 2.0, 0.0)


def dh_standard(theta_rad: float, d: float, a: float, alpha_rad: float) -> np.ndarray:
    ct, st = math.cos(theta_rad), math.sin(theta_rad)
    ca, sa = math.cos(alpha_rad), math.sin(alpha_rad)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def euler_xyz_deg_to_rot(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """R = Rz(rz) @ Ry(ry) @ Rx(rx) (convencion oficial Dobot V4)."""
    cx, sx = math.cos(math.radians(rx_deg)), math.sin(math.radians(rx_deg))
    cy, sy = math.cos(math.radians(ry_deg)), math.sin(math.radians(ry_deg))
    cz, sz = math.cos(math.radians(rz_deg)), math.sin(math.radians(rz_deg))
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def rot_to_euler_xyz_deg(R: np.ndarray) -> Tuple[float, float, float]:
    sy = max(-1.0, min(1.0, -float(R[2, 0])))
    ry = math.asin(sy)
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = 0.0
        rz = math.atan2(-float(R[0, 1]), float(R[1, 1]))
    return (math.degrees(rx), math.degrees(ry), math.degrees(rz))


def _rot_error_vec(R_cur: np.ndarray, R_tgt: np.ndarray) -> np.ndarray:
    R_err = R_tgt @ R_cur.T
    cos_a = max(-1.0, min(1.0, (float(np.trace(R_err)) - 1.0) * 0.5))
    ang = math.acos(cos_a)
    if ang < 1e-9:
        return np.zeros(3)
    if abs(math.pi - ang) < 1e-5:
        axis = np.sqrt(np.maximum(0.0, (np.diag(R_err) + 1.0) * 0.5))
        n = float(np.linalg.norm(axis))
        return (axis / n) * ang if n > 1e-9 else np.array([ang, 0.0, 0.0])
    skew = np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    return skew * (ang / (2.0 * math.sin(ang)))


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class DobotE6Kinematics:
    """FK, Jacobiano geometrico e IK por minimos cuadrados amortiguados (DLS)."""

    def __init__(self, dh_params: Optional[Dict[str, float]] = None, tool_z_mm: float = 0.0) -> None:
        self.dh = {**DEFAULT_DH_MM, **(dh_params or {})}
        self.tool_z_mm = float(tool_z_mm)

    def fk_frames(self, q_deg: Sequence[float], include_tool: bool = True) -> List[np.ndarray]:
        ds = (self.dh["d1"], 0.0, 0.0, self.dh["d4"], self.dh["d5"], self.dh["d6"])
        as_ = (0.0, self.dh["a2"], self.dh["a3"], 0.0, 0.0, 0.0)
        T = np.eye(4)
        frames = [T.copy()]
        for i in range(6):
            T = T @ dh_standard(math.radians(float(q_deg[i])), ds[i], as_[i], ALPHAS_RAD[i])
            frames.append(T.copy())
        if include_tool and abs(self.tool_z_mm) > 1e-9:
            T_tool = np.eye(4)
            T_tool[2, 3] = self.tool_z_mm
            frames.append(T @ T_tool)
        return frames

    def fk(self, q_deg: Sequence[float], include_tool: bool = True) -> Tuple[float, float, float, float, float, float]:
        T = self.fk_frames(q_deg, include_tool=include_tool)[-1]
        rx, ry, rz = rot_to_euler_xyz_deg(T[:3, :3])
        return (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), rx, ry, rz)

    def jacobian(self, q_deg: Sequence[float], include_tool: bool = True) -> np.ndarray:
        frames = self.fk_frames(q_deg, include_tool=include_tool)
        p_e = frames[-1][:3, 3]
        J = np.zeros((6, 6))
        for i in range(6):
            z_i, p_i = frames[i][:3, 2], frames[i][:3, 3]
            J[:3, i] = np.cross(z_i, p_e - p_i)
            J[3:, i] = z_i
        return J

    def _clamp(self, q: np.ndarray) -> np.ndarray:
        out = q.copy()
        for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG):
            v = _wrap_deg(float(out[i]))
            out[i] = v if lo <= -360.0 else float(np.clip(v, lo, hi))
        return out

    def _solve_dls(
        self, p_tgt: np.ndarray, R_tgt: np.ndarray, q_init: Sequence[float], include_tool: bool
    ) -> Tuple[np.ndarray, float, float, bool]:
        q = np.array(q_init, dtype=np.float64)
        rot_scale, lam = 180.0, 1.0
        for _ in range(70):
            T = self.fk_frames(q, include_tool=include_tool)[-1]
            e_p, e_r = p_tgt - T[:3, 3], _rot_error_vec(T[:3, :3], R_tgt)
            pe, re = float(np.linalg.norm(e_p)), float(np.linalg.norm(e_r))
            if pe <= 0.05 and re <= 1e-3:
                return q, pe, re, True
            J = self.jacobian(q, include_tool=include_tool)
            J[3:, :] *= rot_scale
            e = np.concatenate([e_p, e_r * rot_scale])
            dq = np.degrees(np.linalg.solve(J.T @ J + (lam ** 2) * np.eye(6), J.T @ e))
            max_step = float(np.max(np.abs(dq)))
            if max_step > 25.0:
                dq *= 25.0 / max_step
            q_c = self._clamp(q + dq)
            T_c = self.fk_frames(q_c, include_tool=include_tool)[-1]
            err_c = float(np.linalg.norm(p_tgt - T_c[:3, 3])) + float(
                np.linalg.norm(_rot_error_vec(T_c[:3, :3], R_tgt))
            ) * rot_scale
            if err_c < pe + re * rot_scale:
                q, lam = q_c, max(0.05, lam * 0.6)
            else:
                lam = min(50.0, lam * 2.2)
        T = self.fk_frames(q, include_tool=include_tool)[-1]
        pe = float(np.linalg.norm(p_tgt - T[:3, 3]))
        re = float(np.linalg.norm(_rot_error_vec(T[:3, :3], R_tgt)))
        return q, pe, re, (pe <= 0.2 and re <= 5e-3)

    def ik(
        self,
        pose_mm_deg: Sequence[float],
        q_near_deg: Optional[Sequence[float]] = None,
        include_tool: bool = True,
    ) -> Optional[List[float]]:
        x, y, z, rx, ry, rz = [float(v) for v in pose_mm_deg]
        p_tgt = np.array([x, y, z], dtype=np.float64)
        R_tgt = euler_xyz_deg_to_rot(rx, ry, rz)
        r_xy = math.hypot(x, y)
        az = math.degrees(math.atan2(y, x)) if r_xy > 1e-3 else 0.0
        d4_shift = math.degrees(math.asin(min(0.95, abs(self.dh["d4"]) / max(r_xy, 1.0))))

        seeds: List[Sequence[float]] = []
        if q_near_deg is not None:
            seeds.append(q_near_deg)
        j1_a = _wrap_deg(az + 180.0 - d4_shift)
        j1_b = _wrap_deg(az + d4_shift)
        seeds.extend(
            [
                (j1_a, -30.0, -110.0, 50.0, -90.0, _wrap_deg(rz + 90.0)),
                (j1_a, -15.0, -140.0, 65.0, -90.0, _wrap_deg(rz + 90.0)),
                (j1_a, -120.0, 140.0, -110.0, -90.0, _wrap_deg(rz + 90.0)),
                (j1_a, -70.0, -70.0, 50.0, -90.0, _wrap_deg(rz + 90.0)),
                (j1_a, -110.0, 110.0, -90.0, -90.0, _wrap_deg(rz + 90.0)),
                (j1_b, 30.0, 110.0, -50.0, 90.0, _wrap_deg(rz + 90.0)),
                (j1_b, -120.0, 90.0, -60.0, -90.0, _wrap_deg(rz - 90.0)),
            ]
        )

        best_q, best_score = None, float("inf")
        for idx, seed in enumerate(seeds):
            q_sol, pe, re, ok = self._solve_dls(p_tgt, R_tgt, seed, include_tool)
            if not ok:
                continue
            if idx == 0 and q_near_deg is not None:
                return [float(v) for v in q_sol]
            elbow_z = float(self.fk_frames(q_sol, include_tool)[3][2, 3])
            score = pe + math.degrees(re) + max(0.0, 120.0 - elbow_z) * 0.02
            if score < best_score:
                best_q, best_score = q_sol, score
        return [float(v) for v in best_q] if best_q is not None else None
