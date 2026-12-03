"""
identificar_dh_robot.py — Identificacion y verificacion de parametros DH
(d1, a2, a3, d4, d5, d6) del Dobot Magician E6 mediante consultas `PositiveKin`
al firmware del controlador SIN mover fisicamente el robot.

Uso:
  - Simulacion offline (--dry-run):
      python identificar_dh_robot.py --dry-run
  - En el laboratorio conectado al Dobot Magician E6 (sin movimiento fisico):
      python identificar_dh_robot.py --ip 192.168.5.1 --port 29999

Salida:
  - Tabla de posturas cartesianas {x, y, z, rx, ry, rz} en configuraciones canonicas.
  - Estimacion geometrica y ajuste por minimos cuadrados (Gauss-Newton) de
    (d1, a2, a3, d4, d5, d6) en mm + error residual medio/maximo.
  - Bloque listo para copiar y pegar en `TP Final/matlab/config_dobot_e6.m`.
  - Archivo JSON `dh_identificacion.json` con todas las mediciones.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from DobotTCP import Dobot

import config

# Parametros nominales de referencia (estilo UR 6-DOF, alcance ~450 mm)
# usados unicamente en --dry-run y como semilla inicial del ajuste.
NOMINAL_DH_MM: Dict[str, float] = {
    "d1": 167.0,
    "a2": -189.0,
    "a3": -167.0,
    "d4": 101.0,
    "d5": 86.0,
    "d6": 65.0,
}

# Configuraciones articulares canonicas (grados) que desacoplan cada eslabon
CANONICAL_POSES_DEG: List[Tuple[str, Tuple[float, float, float, float, float, float]]] = [
    ("home_zeros", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
    ("j1_90", (90.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
    ("j2_neg90", (0.0, -90.0, 0.0, 0.0, 0.0, 0.0)),
    ("j2_pos45", (0.0, 45.0, 0.0, 0.0, 0.0, 0.0)),
    ("j3_pos90", (0.0, 0.0, 90.0, 0.0, 0.0, 0.0)),
    ("j3_neg90", (0.0, 0.0, -90.0, 0.0, 0.0, 0.0)),
    ("j4_pos90", (0.0, 0.0, 0.0, 90.0, 0.0, 0.0)),
    ("j4_neg90", (0.0, 0.0, 0.0, -90.0, 0.0, 0.0)),
    ("j5_pos90", (0.0, 0.0, 0.0, 0.0, 90.0, 0.0)),
    ("j5_neg90", (0.0, 0.0, 0.0, 0.0, -90.0, 0.0)),
    ("j2_neg90_j3_90", (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)),
    ("general_mix", (30.0, -45.0, 60.0, -30.0, 45.0, 0.0)),
]


def _dh_standard(theta_rad: float, d: float, a: float, alpha_rad: float) -> np.ndarray:
    """Matriz de transformacion homogenea DH estandar (4x4)."""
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


def _rot_to_euler_xyz_fixed_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """
    Extrae angulos de Euler XYZ fijos (R = Rz(rz) * Ry(ry) * Rx(rx)),
    convencion oficial del controlador Dobot V4 / Magician E6.
    """
    sy = -float(R[2, 0])
    sy = max(-1.0, min(1.0, sy))
    ry = math.asin(sy)
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = 0.0
        rz = math.atan2(-float(R[0, 1]), float(R[1, 1]))
    return (math.degrees(rx), math.degrees(ry), math.degrees(rz))


def fk_ur_standard_dh(
    q_deg: Sequence[float],
    params: Sequence[float],
    q_offset_deg: Sequence[float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
) -> Tuple[np.ndarray, Tuple[float, float, float]]:
    """
    Cinematica directa UR-style (DH estandar):
      params = [d1, a2, a3, d4, d5, d6] (mm)
      alpha  = [+pi/2, 0, 0, +pi/2, -pi/2, 0]
    """
    d1, a2, a3, d4, d5, d6 = [float(v) for v in params]
    alphas = [math.pi / 2.0, 0.0, 0.0, math.pi / 2.0, -math.pi / 2.0, 0.0]
    ds = [d1, 0.0, 0.0, d4, d5, d6]
    as_ = [0.0, a2, a3, 0.0, 0.0, 0.0]

    T = np.eye(4, dtype=np.float64)
    for i in range(6):
        th = math.radians(float(q_deg[i]) + float(q_offset_deg[i]))
        T = T @ _dh_standard(th, ds[i], as_[i], alphas[i])

    pos = T[:3, 3].copy()
    euler = _rot_to_euler_xyz_fixed_deg(T[:3, :3])
    return pos, euler


def _parse_pose_response(rsp: str) -> Tuple[float, float, float, float, float, float]:
    """Parsea la respuesta de PositiveKin ('{x,y,z,rx,ry,rz}' o 'x,y,z,rx,ry,rz')."""
    cleaned = rsp.strip().strip("{}").strip()
    parts = [float(v.strip()) for v in cleaned.split(",") if v.strip()]
    if len(parts) < 6:
        raise ValueError(f"Respuesta inesperada de PositiveKin: '{rsp}'")
    return (parts[0], parts[1], parts[2], parts[3], parts[4], parts[5])


def probe_robot_kinematics(
    ip: str,
    port: int,
    dry_run: bool,
    user: int = 0,
    tool: int = 0,
    sim_params: Optional[Dict[str, float]] = None,
) -> List[Dict[str, Any]]:
    """Consulta `PositiveKin` en las configuraciones canonicas (sin mover el brazo)."""
    results: List[Dict[str, Any]] = []

    if dry_run:
        p = sim_params or NOMINAL_DH_MM
        p_vec = [p["d1"], p["a2"], p["a3"], p["d4"], p["d5"], p["d6"]]
        for label, q in CANONICAL_POSES_DEG:
            pos, (rx, ry, rz) = fk_ur_standard_dh(q, p_vec)
            results.append(
                {
                    "label": label,
                    "joints_deg": list(q),
                    "pose_mm_deg": [float(pos[0]), float(pos[1]), float(pos[2]), rx, ry, rz],
                }
            )
        return results

    robot = Dobot(ip=ip, port=port)
    robot.SetDebugLevel(0)
    robot.SetRaiseOnError(True)
    robot.Connect()
    try:
        # No se llama a EnableRobot() ni a comandos de movimiento: solo lectura FK
        for label, q in CANONICAL_POSES_DEG:
            _err, rsp, _cmd = robot.PositiveKin(
                q[0], q[1], q[2], q[3], q[4], q[5], user=user, tool=tool
            )
            pose = _parse_pose_response(rsp)
            results.append(
                {
                    "label": label,
                    "joints_deg": list(q),
                    "pose_mm_deg": list(pose),
                }
            )
    finally:
        robot.Disconnect()

    return results


def estimate_dh_gauss_newton(
    samples: List[Dict[str, Any]],
    initial_guess: Optional[Sequence[float]] = None,
    max_iter: int = 40,
) -> Tuple[Dict[str, float], float, float]:
    """
    Ajusta [d1, a2, a3, d4, d5, d6] por Gauss-Newton amortiguado (Levenberg-Marquardt)
    minimizando el error de posicion 3D contra las respuestas de `PositiveKin`.

    Returns:
        (dh_dict, mean_err_mm, max_err_mm)
    """
    names = ["d1", "a2", "a3", "d4", "d5", "d6"]
    if initial_guess is None:
        theta = np.array([NOMINAL_DH_MM[k] for k in names], dtype=np.float64)
    else:
        theta = np.array(initial_guess, dtype=np.float64)

    qs = [s["joints_deg"] for s in samples]
    p_obs = np.array([s["pose_mm_deg"][:3] for s in samples], dtype=np.float64)

    def _residuals(vec: np.ndarray) -> np.ndarray:
        preds = np.array([fk_ur_standard_dh(q, vec)[0] for q in qs], dtype=np.float64)
        return (preds - p_obs).reshape(-1)

    eps = 1e-4
    lam = 1e-3
    for _ in range(max_iter):
        r = _residuals(theta)
        cost = float(np.dot(r, r))
        if cost < 1e-12:
            break

        # Jacobiano numerico (3N x 6)
        J = np.zeros((len(r), 6), dtype=np.float64)
        for j in range(6):
            step = np.zeros(6, dtype=np.float64)
            step[j] = eps
            J[:, j] = (_residuals(theta + step) - r) / eps

        A = J.T @ J + lam * np.eye(6)
        b = -J.T @ r
        try:
            delta = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            lam *= 10.0
            continue

        cand = theta + delta
        cand_cost = float(np.dot(_residuals(cand), _residuals(cand)))
        if cand_cost < cost:
            theta = cand
            lam = max(1e-7, lam * 0.3)
            if float(np.linalg.norm(delta)) < 1e-7:
                break
        else:
            lam *= 5.0

    final_r = _residuals(theta).reshape(-1, 3)
    per_pose_err = np.linalg.norm(final_r, axis=1)
    dh_dict = {name: float(val) for name, val in zip(names, theta)}
    return dh_dict, float(np.mean(per_pose_err)), float(np.max(per_pose_err))


def geometric_quick_checks(samples: List[Dict[str, Any]]) -> Dict[str, float]:
    """Calcula estimaciones geometricas directas (invariantes al signo) para verificacion cruzada."""
    by_label = {s["label"]: np.array(s["pose_mm_deg"][:3], dtype=np.float64) for s in samples}
    checks: Dict[str, float] = {}
    if "j5_pos90" in by_label and "j5_neg90" in by_label:
        # Rotar solo J5 +/-90 deg recorre un diametro 2*|d6|
        checks["abs_d6_from_J5"] = float(np.linalg.norm(by_label["j5_pos90"] - by_label["j5_neg90"]) / 2.0)
    if "j3_pos90" in by_label and "j3_neg90" in by_label:
        checks["span_J3_pm90"] = float(np.linalg.norm(by_label["j3_pos90"] - by_label["j3_neg90"]))
    if "home_zeros" in by_label and "j1_90" in by_label:
        checks["z_at_home"] = float(by_label["home_zeros"][2])
    return checks


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Identifica parametros DH del Dobot Magician E6 via PositiveKin (sin mover el robot)."
    )
    parser.add_argument("--dry-run", action="store_true", help="Simula PositiveKin con DH nominales.")
    parser.add_argument("--ip", type=str, default=config.ROBOT_IP, help=f"IP del robot (default: {config.ROBOT_IP}).")
    parser.add_argument("--port", type=int, default=config.ROBOT_PORT, help=f"Puerto TCP (default: {config.ROBOT_PORT}).")
    parser.add_argument("--user", type=int, default=0, help="Indice de User Frame (default: 0).")
    parser.add_argument("--tool", type=int, default=0, help="Indice de Tool Frame (default: 0 = brida).")
    parser.add_argument(
        "--output",
        type=str,
        default=str(config.BASE_DIR / "dh_identificacion.json"),
        help="Archivo JSON donde guardar mediciones y parametros estimados.",
    )
    args = parser.parse_args(argv)

    mode_str = "DRY-RUN (DH nominales)" if args.dry_run else f"LIVE ({args.ip}:{args.port}, sin movimiento)"
    print("=" * 72)
    print(f"IDENTIFICACION DH DOBOT MAGICIAN E6 (PositiveKin) — {mode_str}")
    print("=" * 72)

    samples = probe_robot_kinematics(
        ip=args.ip, port=args.port, dry_run=args.dry_run, user=args.user, tool=args.tool
    )

    print("\n--- Posturas reportadas por PositiveKin (user={}, tool={}) ---".format(args.user, args.tool))
    for s in samples:
        q = s["joints_deg"]
        p = s["pose_mm_deg"]
        print(
            f"  {s['label']:16s} | q=[{q[0]:5.0f},{q[1]:5.0f},{q[2]:5.0f},{q[3]:5.0f},{q[4]:5.0f},{q[5]:5.0f}] -> "
            f"xyz=({p[0]:7.2f}, {p[1]:7.2f}, {p[2]:7.2f}) mm | rpy=({p[3]:6.1f}, {p[4]:6.1f}, {p[5]:6.1f}) deg"
        )

    # Semilla perturbada ligeramente en dry-run para demostrar convergencia real del estimador
    init_guess = [NOMINAL_DH_MM[k] * 0.92 for k in ("d1", "a2", "a3", "d4", "d5", "d6")]
    dh_est, mean_err, max_err = estimate_dh_gauss_newton(samples, initial_guess=init_guess)
    checks = geometric_quick_checks(samples)

    print("\n--- Parametros DH estimados (modelo UR-style estandar) ---")
    for k in ("d1", "a2", "a3", "d4", "d5", "d6"):
        print(f"  {k:3s} = {dh_est[k]:8.3f} mm")
    print(f"  Error residual medio: {mean_err:.5f} mm | maximo: {max_err:.5f} mm")
    if checks:
        print(f"  Chequeo geometrico  : |d6| (via J5 +-90) = {checks.get('abs_d6_from_J5', 0.0):.3f} mm")

    print("\n--- Bloque listo para MATLAB (TP Final/matlab/config_dobot_e6.m) ---")
    print(f"cfg.d1 = {dh_est['d1']:.3f};  % mm")
    print(f"cfg.a2 = {dh_est['a2']:.3f};  % mm")
    print(f"cfg.a3 = {dh_est['a3']:.3f};  % mm")
    print(f"cfg.d4 = {dh_est['d4']:.3f};  % mm")
    print(f"cfg.d5 = {dh_est['d5']:.3f};  % mm")
    print(f"cfg.d6 = {dh_est['d6']:.3f};  % mm")

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "mode": "dry_run" if args.dry_run else "live",
        "ip": args.ip,
        "port": args.port,
        "user": args.user,
        "tool": args.tool,
        "dh_estimated_mm": dh_est,
        "residual_mean_mm": mean_err,
        "residual_max_mm": max_err,
        "geometric_checks_mm": checks,
        "samples": samples,
    }
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\n[OK] Resultados guardados en: {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
