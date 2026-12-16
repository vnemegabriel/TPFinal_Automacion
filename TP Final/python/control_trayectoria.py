"""Control de trayectoria con replanificacion ante un obstaculo (Parte 2) - version Python.

Es la MISMA simulacion que `matlab/parte2_control.m` (mismos datos, misma ley de control),
escrita con roboticstoolbox-python para poder verificar los numeros sin MATLAB.

1. Modelo dinamico del E6: DH de la Parte 1 + masas, centros de masa e inercias del URDF
   oficial (pasados a los sistemas DH).
2. Referencia: tramos rectos cartesianos con polinomio de 5to orden (clase de trayectorias),
   IK en cada punto y derivadas -> q_d(t), qd_d(t), qdd_d(t).
3. Control por par calculado (clase de control): tau = M(q)(qdd_d + Kv e' + Kp e) + C(q,q')q' + G(q),
   implementado con Newton-Euler inverso (rne) del modelo nominal.
4. Planta = robot "real" con masas 20 % mas grandes y una pieza de 10 g no modelada.
5. A mitad del traslado aparece un obstaculo (lo ve la camara): se replanifica desde el estado
   actual (posicion y velocidad) con un punto de paso en una esquina del obstaculo inflado.
6. Se compara con PD + compensacion de gravedad.

Uso: python control_trayectoria.py   (requiere roboticstoolbox-python, scipy y matplotlib)
"""
from __future__ import annotations

import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import roboticstoolbox as rtb
from scipy.interpolate import CubicSpline
from spatialmath import SE3

FIG_DIR = Path(__file__).resolve().parent.parent / "matlab" / "figuras"

# Masa [kg], centro de masa [m] e inercia [kg m^2] de cada eslabon EN EL SISTEMA DH
# (URDF me6_robot.urdf transformado; mismos valores que dobot_e6_dinamica.m)
DIN = [
    (0.09055, [-0.00017, -0.01269, 0.00830], [[106.77, 0.294, 0.383], [0.294, 110.95, -26.111], [0.383, -26.111, 126.00]]),
    (0.26214, [-0.10113, 0.00000, 0.08483], [[184.65, 0.091, 5.920], [0.091, 1517.05, 0.023], [5.920, 0.023, 1602.56]]),
    (0.16578, [-0.08834, -0.00029, 0.00188], [[136.36, -2.818, 33.487], [-2.818, 830.43, 0.947], [33.487, 0.947, 875.01]]),
    (0.05133, [-0.00000, -0.00832, 0.00868], [[40.10, 0.004, 0.001], [0.004, 47.97, -10.011], [0.001, -10.011, 45.29]]),
    (0.06987, [0.00000, 0.00779, -0.01055], [[54.48, -0.003, 0.008], [-0.003, 62.70, 8.257], [0.008, 8.257, 56.01]]),
    (0.02004, [0.00001, -0.00203, 0.01111], [[7.30, 0.003, -0.000], [0.003, 6.84, 0.031], [-0.000, 0.031, 12.91]]),
]  # inercias en kg mm^2 (se pasan a kg m^2 abajo)


def modelo(escala_masa: float = 1.0, carga_kg: float = 0.0) -> rtb.DHRobot:
    """Robot con dinamica. escala_masa y carga_kg se usan para armar la planta "real"."""
    d1, a2, a3, d4, d5, d6, lt = 0.1668, 0.18906, 0.160, 0.086, 0.101, 0.047, 0.065
    L = [rtb.RevoluteDH(d=d1, a=0, alpha=np.pi / 2, offset=-np.pi / 2),
         rtb.RevoluteDH(d=0, a=a2, alpha=0, offset=np.pi / 2),
         rtb.RevoluteDH(d=0, a=a3, alpha=0, offset=0),
         rtb.RevoluteDH(d=d4, a=0, alpha=np.pi / 2, offset=np.pi / 2),
         rtb.RevoluteDH(d=d5, a=0, alpha=-np.pi / 2, offset=0),
         rtb.RevoluteDH(d=d6, a=0, alpha=0, offset=0)]
    for link, (m, r, I) in zip(L, DIN):
        link.m = m * escala_masa
        link.r = np.array(r)
        link.I = np.array(I) * 1e-6 * escala_masa
    if carga_kg > 0:  # pieza en la ventosa: masa puntual en la punta, se suma al eslabon 6
        m6, r6, rc = L[5].m, L[5].r, np.array([0, 0, lt])
        L[5].r = (m6 * r6 + carga_kg * rc) / (m6 + carga_kg)
        L[5].m = m6 + carga_kg
    R = rtb.DHRobot(L, name="Dobot E6", gravity=[0, 0, -9.81])
    R.tool = SE3(0, 0, lt)
    return R


# ---------------------------------------------------------------------------
# Trayectoria: polinomio de 5to orden con condiciones de borde (posicion, velocidad, aceleracion = 0)
# ---------------------------------------------------------------------------
def quintico(p0, v0, p1, v1, tf, t):
    p0, v0, p1, v1 = map(np.asarray, (p0, v0, p1, v1))
    a3 = (20 * (p1 - p0) - (8 * v1 + 12 * v0) * tf) / (2 * tf ** 3)
    a4 = (30 * (p0 - p1) + (14 * v1 + 16 * v0) * tf) / (2 * tf ** 4)
    a5 = (12 * (p1 - p0) - 6 * (v1 + v0) * tf) / (2 * tf ** 5)
    t = np.asarray(t)[:, None]
    p = p0 + v0 * t + a3 * t ** 3 + a4 * t ** 4 + a5 * t ** 5
    v = v0 + 3 * a3 * t ** 2 + 4 * a4 * t ** 3 + 5 * a5 * t ** 4
    return p, v


DT, DT_IK, V_MEDIA = 0.002, 0.02, 120.0   # s, s, mm/s


def tramos(t0, p0, v0, puntos):
    """Puntos de paso (mm) -> muestras p(t), v(t). Se frena en cada punto de paso."""
    ts, ps, vs, fines = [], [], [], []
    t, pa, va = t0, np.asarray(p0, float), np.asarray(v0, float)
    for pb in puntos:
        tf = max(0.6, np.linalg.norm(np.subtract(pb, pa)) / V_MEDIA)
        tt = np.arange(0, tf, DT)
        p, v = quintico(pa, va, pb, np.zeros(3), tf, tt)
        ts.append(t + tt), ps.append(p), vs.append(v)
        t, pa, va = t + tf, np.asarray(pb, float), np.zeros(3)
        fines.append(t)
    ts.append([t]), ps.append(pa[None]), vs.append(np.zeros((1, 3)))
    return np.concatenate(ts), np.vstack(ps), np.vstack(vs), fines


def referencia_articular(robot, R_abajo, ts, ps, q0):
    """IK cada 20 ms y spline cubica -> q_d, qd_d, qdd_d cada 2 ms."""
    idx = np.unique(np.r_[np.arange(0, len(ts), int(DT_IK / DT)), len(ts) - 1])
    Q, q = [], q0
    for i in idx:
        q = robot.ikine_LM(SE3.Rt(R_abajo, ps[i] / 1000), q0=q, ilimit=200, slimit=1, tol=1e-12).q
        Q.append(q)
    cs = CubicSpline(ts[idx], np.array(Q), axis=0)
    return cs(ts), cs(ts, 1), cs(ts, 2)


# ---------------------------------------------------------------------------
# Obstaculo y replanificacion (misma idea que planificador.py, con una caja)
# ---------------------------------------------------------------------------
def segmento_libre(a, b, caja):
    for s in np.linspace(0, 1, 200):
        m = a + s * (b - a)
        if caja[0] <= m[0] <= caja[1] and caja[2] <= m[1] <= caja[3]:
            return False
    return True


def punto_de_paso(p_actual, destino, obs, margen, z_safe):
    """Esquina de la caja inflada que da el camino libre mas corto (o ninguna si la recta es libre)."""
    inf = obs[:4] + np.array([-margen, margen, -margen, margen])
    if segmento_libre(p_actual[:2], destino[:2], inf):
        return []
    esquinas = [np.array([x, y]) for x in (inf[0] - 2, inf[1] + 2) for y in (inf[2] - 2, inf[3] + 2)]
    validas = [(np.linalg.norm(e - p_actual[:2]) + np.linalg.norm(destino[:2] - e), tuple(e)) for e in esquinas
               if segmento_libre(p_actual[:2], e, inf) and segmento_libre(e, destino[:2], inf)]
    e = np.array(min(validas)[1])
    return [np.r_[e, z_safe]]


# ---------------------------------------------------------------------------
# Simulacion
# ---------------------------------------------------------------------------
def simular(nom, planta, ts, Qd, QDd, QDDd, ley, wn):
    Kp, Kv = wn ** 2, 2 * wn          # error criticamente amortiguado: e'' + 2 wn e' + wn^2 e = 0
    q, qd = Qd[0].copy(), np.zeros(6)
    M0 = nom.inertia(Qd[0])
    N = len(ts)
    Q, TAU = np.zeros((N, 6)), np.zeros((N, 6))
    for k in range(N):
        e, ed = Qd[k] - q, QDd[k] - qd
        if ley == "par_calculado":
            tau = nom.rne(q, qd, QDDd[k] + Kv * ed + Kp * e)     # M(q) v + C(q,q')q' + G(q)
        else:
            tau = M0 @ (Kp * e + Kv * ed) + nom.gravload(q)     # PD + gravedad
        Q[k], TAU[k] = q, tau
        qdd = planta.accel(q, qd, tau)                           # dinamica directa de la planta
        dt = ts[k + 1] - ts[k] if k + 1 < N else DT
        qd = qd + qdd * dt                                       # Euler semi-implicito
        q = q + qd * dt
    return Q, TAU


def main() -> None:
    nom = modelo()
    planta = modelo(1.2, 0.010)
    q_home = np.deg2rad([90, -25, -85, 20, 90, 0])
    T_home = nom.fkine(q_home)
    R_abajo = T_home.R
    z_safe = 130.0
    pieza = np.array([200.0, 70.0, 20.0])
    pila = np.array([325.0, -105.0, 40.0])
    obs = np.array([235.0, 285.0, -45.0, 5.0, 0.0, 150.0])   # caja [x1 x2 y1 y2 z1 z2] mm
    margen = 25.0
    wn = 30.0

    # Plan original (sin obstaculo)
    puntos = [np.r_[pieza[:2], z_safe], pieza, np.r_[pieza[:2], z_safe],
              np.r_[pila[:2], z_safe], pila, np.r_[pila[:2], z_safe]]
    ts0, ps0, vs0, fines = tramos(0.0, T_home.t * 1000, np.zeros(3), puntos)
    # La camara ve el obstaculo 0.3 s despues de empezar el traslado hacia la pila
    t_det = fines[2] + 0.3
    i = int(np.searchsorted(ts0, t_det))
    via = punto_de_paso(ps0[i], puntos[3], obs, margen, z_safe)
    ts1, ps1, _, _ = tramos(ts0[i], ps0[i], vs0[i], via + puntos[3:])
    ts, ps = np.r_[ts0[:i], ts1], np.vstack([ps0[:i], ps1])
    print(f"Obstaculo detectado en t={t_det:.2f} s con el TCP en {ps0[i].round(1)} mm "
          f"(v={vs0[i].round(0)} mm/s) -> punto de paso {via[0].round(0) if via else 'ninguno'}")

    t0 = time.time()
    Qd, QDd, QDDd = referencia_articular(nom, R_abajo, ts, ps, q_home)
    print(f"Referencia: {len(ts)} muestras, {ts[-1]:.2f} s (IK en {time.time() - t0:.1f} s)")

    res = {}
    for ley in ("par_calculado", "pd_gravedad"):
        Q, TAU = simular(nom, planta, ts, Qd, QDd, QDDd, ley, wn)
        P = np.array([planta.fkine(q).t * 1000 for q in Q])
        e_tcp = np.linalg.norm(P - ps, axis=1)
        # Distancia (en planta) del TCP al obstaculo, desde que el obstaculo existe
        desde = ts >= t_det
        dx = np.maximum(np.maximum(obs[0] - P[desde, 0], P[desde, 0] - obs[1]), 0)
        dy = np.maximum(np.maximum(obs[2] - P[desde, 1], P[desde, 1] - obs[3]), 0)
        dist = np.hypot(dx, dy)
        dentro_xy = (dist == 0) & (P[desde, 2] < obs[5] + 20.0)   # la pieza cuelga ~20 mm bajo el TCP
        res[ley] = (Q, TAU, P)
        print(f"{ley:14s} error articular max = {np.rad2deg(np.abs(Qd - Q)).max():.2f} deg | "
              f"error TCP max = {e_tcp.max():.1f} mm | distancia minima al obstaculo = {dist.min():.1f} mm | "
              f"colision = {'SI' if dentro_xy.any() else 'NO'} | tau max = {np.abs(TAU).max(0).round(2)} N m")

    # Figuras
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    a = ax[0]
    a.add_patch(plt.Rectangle((obs[0] - margen, obs[2] - margen), obs[1] - obs[0] + 2 * margen, obs[3] - obs[2] + 2 * margen,
                              fc="none", ec="tab:red", ls="--", label="obstaculo + margen"))
    a.add_patch(plt.Rectangle((obs[0], obs[2]), obs[1] - obs[0], obs[3] - obs[2], fc="tab:red", alpha=0.35, label="obstaculo"))
    a.plot(ps0[:, 0], ps0[:, 1], color="0.6", ls=":", label="plan original")
    a.plot(ps[:, 0], ps[:, 1], "k--", label="plan replanificado")
    a.plot(*res["par_calculado"][2][:, :2].T, color="tab:blue", label="TCP (par calculado)")
    a.plot(*res["pd_gravedad"][2][:, :2].T, color="tab:orange", alpha=0.8, label="TCP (PD + gravedad)")
    a.plot(*ps0[i, :2], "r*", ms=12, label="deteccion")
    a.set_aspect("equal"), a.set_xlabel("x [mm]"), a.set_ylabel("y [mm]"), a.set_title("Vista superior")
    a.legend(fontsize=7, loc="lower left")
    for k, ley in enumerate(("par_calculado", "pd_gravedad"), 1):
        a = ax[k]
        a.plot(ts, np.rad2deg(Qd - res[ley][0]))
        a.axvline(t_det, color="r", ls=":")
        a.set_title("Error articular: " + ("par calculado" if ley == "par_calculado" else "PD + gravedad"))
        a.set_xlabel("t [s]"), a.set_ylabel("e [deg]"), a.grid(alpha=0.3)
        a.legend([f"J{j}" for j in range(1, 7)], fontsize=7, ncol=3)
    lim = max(abs(v) for a in ax[1:] for v in a.get_ylim())
    for a in ax[1:]:
        a.set_ylim(-lim, lim)   # misma escala para comparar
    fig.tight_layout()
    out = FIG_DIR / "parte2_control_py.png"
    fig.savefig(out, dpi=140)
    print(f"Figura: {out}")


if __name__ == "__main__":
    main()
