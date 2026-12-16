"""Escenas de prueba para la vision, con camara en perspectiva y piezas con altura.

Genera fotos sinteticas "como las del laboratorio" para probar los casos dificiles sin
robot: piezas (discos blancos) tocandose, objetos extranos de color y un objeto blanco que
no es pieza. A diferencia de una imagen plana, las piezas tienen altura, asi que se ven los
costados y la cara de arriba aparece corrida por paralaje, igual que en la camara real.

Uso:  python escenas_prueba.py            -> corre todas las escenas y muestra el error
      python escenas_prueba.py --guardar  -> ademas guarda cada foto y su debug en pruebas/
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

from calibracion import homografia, mat_to_robot_xy
from config import CFG

BASE_DIR = Path(__file__).resolve().parent
TEX_PX_PER_MM = 4.0


# ---------------------------------------------------------------------------
# Camara pinhole
# ---------------------------------------------------------------------------
class Camara:
    """Camara mirando hacia abajo, con una leve inclinacion, a `altura` mm sobre la plancha."""

    def __init__(self, centro_xy=(150.0, 200.0), altura=470.0, tilt_deg=(4.0, -3.0), f=905.0, size=(1280, 720)):
        self.size = size
        self.K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]])
        R0 = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])  # x imagen ~ y plancha (plancha "acostada")
        ax, ay = np.radians(tilt_deg)
        Rx = np.array([[1, 0, 0], [0, math.cos(ax), -math.sin(ax)], [0, math.sin(ax), math.cos(ax)]])
        Ry = np.array([[math.cos(ay), 0, math.sin(ay)], [0, 1, 0], [-math.sin(ay), 0, math.cos(ay)]])
        self.R = Rx @ Ry @ R0
        self.C = np.array([centro_xy[0], centro_xy[1], altura], dtype=np.float64)
        self.t = -self.R @ self.C

    def proyectar(self, P: np.ndarray) -> np.ndarray:
        P = np.atleast_2d(P).astype(np.float64)
        pc = (self.R @ P.T).T + self.t
        uv = (self.K @ pc.T).T
        return uv[:, :2] / uv[:, 2:3]

    def H_plano(self, z: float = 0.0) -> np.ndarray:
        """Homografia de (x, y) mm en el plano z -> pixeles."""
        M = self.K @ np.c_[self.R[:, 0], self.R[:, 1], self.R[:, 2] * z + self.t]
        return M / M[2, 2]


# ---------------------------------------------------------------------------
# Texturas
# ---------------------------------------------------------------------------
def _textura_plancha(w_mm: float, h_mm: float, rng) -> np.ndarray:
    W, H = int(w_mm * TEX_PX_PER_MM), int(h_mm * TEX_PX_PER_MM)
    mat = np.zeros((H, W, 3), np.float32)
    mat[:] = (72, 84, 48)  # verde oscuro de la plancha (BGR, muestreado de las fotos)
    mat += rng.normal(0, 5, mat.shape).astype(np.float32)
    linea = np.array((112, 124, 96), np.float32)  # verde menta de las lineas
    for g in np.arange(0, w_mm + 0.1, 10.0):
        x = int(round(g * TEX_PX_PER_MM))
        cv2.line(mat, (x, 0), (x, H), linea.tolist(), 2 if int(g) % 50 == 0 else 1)
    for g in np.arange(0, h_mm + 0.1, 10.0):
        y = int(round(g * TEX_PX_PER_MM))
        cv2.line(mat, (0, y), (W, y), linea.tolist(), 2 if int(g) % 50 == 0 else 1)
    return np.clip(mat, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------------------
# Render
# ---------------------------------------------------------------------------
def _circulo(cx, cy, r, z, n=40):
    """Puntos del borde de un circulo de radio r a la altura z."""
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.stack([cx + r * np.cos(t), cy + r * np.sin(t), np.full(n, z)], 1)


def render(cam: Camara, cfg: dict, piezas: list[dict], objetos: list[dict], rng, ruido: float = 3.0) -> np.ndarray:
    w_mm, h_mm = cfg["mat_size_mm"]
    W, H = cam.size
    img = np.full((H, W, 3), (165, 170, 172), np.uint8)  # mesa gris clara alrededor de la plancha
    tex = _textura_plancha(w_mm, h_mm, rng)
    Ht = cam.H_plano(0.0) @ np.diag([1 / TEX_PX_PER_MM, 1 / TEX_PX_PER_MM, 1.0])
    warped = cv2.warpPerspective(tex, Ht, (W, H))
    mask = cv2.warpPerspective(np.full(tex.shape[:2], 255, np.uint8), Ht, (W, H)) > 0
    img[mask] = warped[mask]

    R = cfg["pieza_diametro_mm"] / 2
    # Todos los prismas (piezas y objetos), del mas bajo al mas alto y del mas lejano al mas cercano
    prismas = []
    for i, p in enumerate(piezas):
        prismas.append(("pieza", p, i))
    for o in objetos:
        prismas.append(("objeto", o, 0))
    prismas.sort(key=lambda it: (it[1].get("z0", 0.0), -math.hypot(it[1]["x"] - cam.C[0], it[1]["y"] - cam.C[1])))

    for tipo, p, i in prismas:
        z0 = p.get("z0", 0.0)
        alto = cfg["block_mm"] if tipo == "pieza" else p["alto"]
        if tipo == "pieza":
            base = _circulo(p["x"], p["y"], R, z0)
        elif p.get("forma") == "cilindro":
            base = _circulo(p["x"], p["y"], p["r"], z0, 28)
        else:
            a = math.radians(p.get("ang", 0.0))
            c, s = math.cos(a), math.sin(a)
            hw, hh = p["w"] / 2, p["h"] / 2
            base = np.array([[p["x"] + c * u - s * v, p["y"] + s * u + c * v, z0]
                             for u, v in [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]])
        tope = base.copy()
        tope[:, 2] += alto
        pb, pt = cam.proyectar(base), cam.proyectar(tope)
        col_lado = (190, 200, 196) if tipo == "pieza" else tuple(int(v * 0.7) for v in p["color"])
        n = len(base)
        caras = []
        for k in range(n):
            j = (k + 1) % n
            mid = (base[k] + base[j]) / 2
            caras.append((-math.hypot(mid[0] - cam.C[0], mid[1] - cam.C[1]), k, j))
        for _, k, j in sorted(caras):
            poly = np.round(np.array([pb[k], pb[j], pt[j], pt[k]]) * 16).astype(np.int32)
            cv2.fillConvexPoly(img, poly, col_lado, lineType=cv2.LINE_AA, shift=4)
        if tipo == "pieza":
            cv2.fillPoly(img, [np.round(pt * 16).astype(np.int32)], (215, 225, 220), lineType=cv2.LINE_AA, shift=4)
            cv2.polylines(img, [np.round(pt * 16).astype(np.int32)], True, (150, 165, 160), 1, cv2.LINE_AA, shift=4)  # arista de la cara superior
        else:
            cv2.fillPoly(img, [np.round(pt * 16).astype(np.int32)], p["color"], lineType=cv2.LINE_AA, shift=4)

    img = img.astype(np.float32)
    yy, xx = np.mgrid[0:H, 0:W]
    img *= (1.0 + 0.10 * (xx / W - 0.5))[..., None]  # gradiente de iluminacion
    img += rng.normal(0, ruido, img.shape)
    img = cv2.GaussianBlur(np.clip(img, 0, 255).astype(np.uint8), (3, 3), 0)
    return img


# ---------------------------------------------------------------------------
# Escenas
# ---------------------------------------------------------------------------
def escenas(cfg: dict) -> dict[str, dict]:
    """Casos de prueba en una plancha de 300 x 410 mm. x, y = centro de la cara de arriba en mm de la plancha."""
    D = cfg["pieza_diametro_mm"]
    rojo, azul, blanco = (40, 40, 200), (200, 80, 30), (225, 230, 228)
    return {
        "separadas": {"piezas": [dict(x=95, y=150), dict(x=200, y=250), dict(x=90, y=320)], "objetos": []},
        "dos_tocandose": {"piezas": [dict(x=100, y=200), dict(x=100 + D, y=200), dict(x=200, y=330)], "objetos": []},
        "fila_de_tres": {"piezas": [dict(x=80, y=250), dict(x=80 + D, y=250.5), dict(x=80 + 2 * D, y=251)], "objetos": []},
        "triangulo": {"piezas": [dict(x=120, y=230), dict(x=120 + D, y=230), dict(x=120 + D / 2, y=230 + D * 0.866)], "objetos": []},
        "mesa_vacia": {"piezas": [], "objetos": []},
        # mesa azul baja (se pasa por arriba) y escalera roja (se rodea), una pieza pegada a la escalera
        "mesa_y_escalera": {"piezas": [dict(x=95, y=330), dict(x=210, y=330), dict(x=90, y=170)],
                            "objetos": [dict(x=170, y=240, r=22.5, alto=80, forma="cilindro", color=rojo),
                                        dict(x=150, y=110, r=27.5, alto=10, forma="cilindro", color=azul)]},
        # escalera roja y mesa azul PEGADAS: tienen que salir como dos objetos distintos
        "escalera_y_mesa_juntas": {"piezas": [dict(x=80, y=330), dict(x=230, y=330), dict(x=90, y=150)],
                                   "objetos": [dict(x=150, y=230, r=22.5, alto=80, forma="cilindro", color=rojo),
                                               dict(x=150 + 22.5 + 27.5, y=245, r=27.5, alto=10, forma="cilindro", color=azul)]},
        # objeto BLANCO que no es una pieza (como un vaso): no se tiene que tomar como pieza
        "objeto_blanco": {"piezas": [dict(x=90, y=140), dict(x=210, y=340), dict(x=80, y=330)],
                          "objetos": [dict(x=190, y=210, w=80, h=45, ang=20, alto=60, color=blanco)]},
    }


def geometria_prueba(cfg: dict) -> dict:
    """Ubicacion plancha -> robot para las pruebas: todas las piezas de las escenas y la zona objetivo
    quedan al alcance del robot (r entre 225 y 430 mm). (En el laboratorio se usa el ajuste medido.)"""
    cfg = dict(cfg)
    # Las escenas de prueba estan dibujadas en una plancha de 300 x 410 mm
    cfg.update(mat_size_mm=(300.0, 410.0), regla_offset_mm=(0.0, 0.0), target_center_mat_mm=(225.0, 45.0),
               camara_altura_mm=470.0, camara_nadir_mat_mm=(150.0, 200.0), H_plancha_robot=None,
               calib_pts_mm=[(x, y) for y in (0.0, 200.0, 410.0) for x in (0.0, 150.0, 300.0)])
    a = math.radians(15.0)
    cfg["mat_to_robot_fit"] = {"A": [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]], "t": [-380.0, -360.0]}
    return cfg


def generar(nombre: str, cfg: dict | None = None, seed: int = 0, cam: Camara | None = None) -> dict:
    """Genera la foto, la calibracion (clics simulados con error de 0.7 px) y la verdad."""
    cfg = dict(CFG) if cfg is None else cfg
    rng = np.random.default_rng(seed)
    cam = cam or Camara()
    esc = escenas(cfg)[nombre]
    img = render(cam, cfg, esc["piezas"], esc["objetos"], rng)
    mat_pts = np.array(cfg["calib_pts_mm"], np.float64)
    clicks = cam.proyectar(np.c_[mat_pts, np.zeros(len(mat_pts))]) + rng.normal(0, 0.7, (len(mat_pts), 2))
    calib = {"H": homografia(clicks, mat_pts)}
    verdad = []
    for p in esc["piezas"]:
        xr, yr = mat_to_robot_xy(p["x"], p["y"], cfg)
        verdad.append({"x_mat_mm": p["x"], "y_mat_mm": p["y"], "x_mm": xr, "y_mm": yr})
    return {"img": img, "calib": calib, "verdad": verdad, "objetos": esc["objetos"], "camara": cam}


# ---------------------------------------------------------------------------
# Mundo simulado (para --dry-run): la escena cambia a medida que el robot mueve piezas
# ---------------------------------------------------------------------------
class MundoSimulado:
    """Escena que reacciona al robot: la ventosa levanta la pieza que esta debajo y la suelta
    donde el robot la deja. Registra un choque si la ventosa (o la pieza que cuelga de ella)
    pasa por encima de un objeto extrano a menos altura que la del objeto."""

    def __init__(self, nombre: str, cfg: dict, seed: int = 0):
        self.cfg = cfg
        base = generar(nombre, cfg, seed)
        esc = escenas(cfg)[nombre]
        self.piezas = [dict(p) for p in esc["piezas"]]
        self.objetos = [dict(o) for o in esc["objetos"]]
        self.cam, self.calib = base["camara"], base["calib"]
        self.rng = np.random.default_rng(seed + 100)
        self.colisiones: list[str] = []
        self.tomada: dict | None = None
        self.pos = np.array([250.0, 0.0, 180.0])
        self.bot_ref = None
        self.recorrido: list[tuple[float, float, float]] = []   # (x, y, z) del TCP en mm de la plancha
        self.piezas_iniciales = [dict(p) for p in self.piezas]

    def foto(self) -> np.ndarray:
        return render(self.cam, self.cfg, self.piezas, self.objetos, self.rng)

    def bot(self):
        self.bot_ref = _BotMundo(self)
        return self.bot_ref

    # --- eventos del robot ---
    def _mat(self, x, y):
        from calibracion import robot_to_mat_xy
        return robot_to_mat_xy(x, y, self.cfg)

    def mover(self, nuevo: np.ndarray) -> None:
        for o in self.objetos:
            poly = _huella(o)
            n = max(2, int(np.linalg.norm(nuevo[:2] - self.pos[:2]) / 1.0) + 1)
            for t in np.linspace(0, 1, n):
                m = self.pos + t * (nuevo - self.pos)
                xm, ym = self._mat(m[0], m[1])
                # parte mas baja de lo que lleva la ventosa (la pieza cuelga block_mm por debajo)
                z_bajo = m[2] - self.cfg["z_table_mm"] - (self.cfg["block_mm"] if self.tomada else 0.0)
                # la pieza agarrada es un disco alrededor de la ventosa: choca si su borde toca el objeto
                borde = self.cfg["pieza_diametro_mm"] / 2 if self.tomada else 0.0
                if cv2.pointPolygonTest(poly, (float(xm), float(ym)), True) >= -borde and z_bajo < o["alto"]:
                    self.colisiones.append(f"objeto en ({o['x']:.0f},{o['y']:.0f}) a z={m[2]:.0f}")
                    break
        self.pos = nuevo.copy()
        xm, ym = self._mat(nuevo[0], nuevo[1])
        self.recorrido.append((xm, ym, float(nuevo[2])))

    def dibujar(self, path) -> None:
        """Vista superior de la plancha con el recorrido del TCP durante los traslados."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        w, h = self.cfg["mat_size_mm"]
        tcx, tcy = self.cfg["target_center_mat_mm"]
        R = self.cfg["pieza_diametro_mm"] / 2
        fig, ax = plt.subplots(figsize=(5, 6.5))
        ax.add_patch(plt.Rectangle((0, 0), w, h, fc=(0.28, 0.33, 0.19), alpha=0.25, ec="k"))
        sx, sy = self.cfg["target_size_mm"]
        ax.add_patch(plt.Rectangle((tcx - sx / 2, tcy - sy / 2), sx, sy, fc="none", ec="tab:red", lw=2, label="zona objetivo"))
        for o in self.objetos:
            ax.add_patch(plt.Polygon(_huella(o), fc="tab:gray", alpha=0.7))
        for p in self.piezas_iniciales:
            if not p.get("pila"):
                ax.add_patch(plt.Circle((p["x"], p["y"]), R, fc="w", ec="k"))
        r = np.array(self.recorrido).reshape(-1, 3)
        alto = r[:, 2] >= self.cfg["z_table_mm"] + 2 * self.cfg["block_mm"]   # traslados (no bajadas)
        for i in range(1, len(r)):
            if alto[i] and alto[i - 1]:
                ax.plot(r[i - 1:i + 1, 0], r[i - 1:i + 1, 1], color="tab:blue", lw=1.5)
        ax.plot([], [], color="tab:blue", label="traslados")
        ax.add_patch(plt.Rectangle((0, 0), 0, 0, fc="tab:gray", alpha=0.7, label="objetos extranos"))
        ax.set_xlim(-10, w + 10), ax.set_ylim(h + 10, -10)
        ax.set_aspect("equal"), ax.set_xlabel("x plancha [mm]"), ax.set_ylabel("y plancha [mm]")
        ax.legend(fontsize=7, loc="lower right")
        fig.tight_layout()
        fig.savefig(path, dpi=130)
        plt.close(fig)

    def ventosa(self, on: bool) -> None:
        h = self.cfg["block_mm"]
        xm, ym = self._mat(self.pos[0], self.pos[1])
        z_tcp = self.pos[2] - self.cfg["z_table_mm"]
        if on and self.tomada is None:
            cand = [p for p in self.piezas if math.hypot(p["x"] - xm, p["y"] - ym) < 0.35 * self.cfg["pieza_diametro_mm"]
                    and abs(p.get("z0", 0.0) + h - z_tcp) < 0.6 * h]
            if cand:
                self.tomada = max(cand, key=lambda p: p.get("z0", 0.0))
                self.piezas.remove(self.tomada)
        elif not on and self.tomada is not None:
            p = self.tomada
            debajo = [q for q in self.piezas if math.hypot(q["x"] - xm, q["y"] - ym) < self.cfg["pieza_diametro_mm"]]
            p.update(x=xm, y=ym, z0=max([q.get("z0", 0.0) + h for q in debajo], default=0.0))
            self.piezas.append(p)
            self.tomada = None


def _huella(o: dict) -> np.ndarray:
    if o.get("forma") == "cilindro":
        t = np.linspace(0, 2 * math.pi, 28, endpoint=False)
        return np.stack([o["x"] + o["r"] * np.cos(t), o["y"] + o["r"] * np.sin(t)], 1).astype(np.float32)
    a = math.radians(o.get("ang", 0.0))
    c, s = math.cos(a), math.sin(a)
    hw, hh = o["w"] / 2, o["h"] / 2
    return np.array([[o["x"] + c * u - s * v, o["y"] + s * u + c * v] for u, v in [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]], np.float32)


class _BotMundo:
    """Robot simulado conectado al mundo: misma interfaz que DobotTCP.Dobot."""

    def __init__(self, mundo: MundoSimulado):
        from robot import MockDobot
        self._mock = MockDobot()
        self.mundo = mundo
        self.log = self._mock.log

    def __getattr__(self, name):
        return getattr(self._mock, name)

    def _pose(self, target: str):
        import re
        m = re.match(r"pose=\{([^}]*)\}", target)
        if m:
            v = [float(t) for t in m.group(1).split(",")]
            self.mundo.mover(np.array(v[:3]))

    def MovL(self, target):
        self._pose(target)
        return self._mock.MovL(target)

    def MovJ(self, target):
        if target.startswith("joint"):
            # posturas fijas (home/park): se asumen fuera de la zona de trabajo, a z segura
            self.mundo.pos = np.array([self.mundo.pos[0], self.mundo.pos[1], self.mundo.cfg["z_safe_mm"]])
        else:
            self._pose(target)
        return self._mock.MovJ(target)

    def ToolDO(self, idx, val):
        self.mundo.ventosa(bool(val))
        return self._mock.ToolDO(idx, val)

    def DO(self, idx, val):
        self.mundo.ventosa(bool(val))
        return self._mock.DO(idx, val)

    def GetPose(self, user=0, tool=0):
        p = self.mundo.pos
        return ("No error", f"{p[0]:.2f},{p[1]:.2f},{p[2]:.2f},180,0,0", "GetPose()")


def main() -> None:
    from vision import detect_scene

    ap = argparse.ArgumentParser(description="Prueba la vision con escenas sinteticas en perspectiva")
    ap.add_argument("--guardar", action="store_true", help="Guardar fotos y debug en pruebas/")
    ap.add_argument("--escena", type=str, default=None)
    args = ap.parse_args()
    cfg = geometria_prueba(dict(CFG))
    out = BASE_DIR / "pruebas"
    if args.guardar:
        out.mkdir(exist_ok=True)
    nombres = [args.escena] if args.escena else list(escenas(cfg).keys())
    total_ok = 0
    for nombre in nombres:
        g = generar(nombre, cfg)
        dbg = (out / f"{nombre}_debug.png") if args.guardar else None
        if args.guardar:
            cv2.imwrite(str(out / f"{nombre}.png"), g["img"])
        esc = detect_scene(g["img"], g["calib"], cfg, save_debug=dbg)
        errs, faltan = [], 0
        for v in g["verdad"]:
            d = [math.hypot(p["x_mat_mm"] - v["x_mat_mm"], p["y_mat_mm"] - v["y_mat_mm"]) for p in esc["piezas"]]
            if d and min(d) < 10.0:
                errs.append(min(d))
            else:
                faltan += 1
        sobran = len(esc["piezas"]) - len(errs)
        tol = 2.0   # la copa de la ventosa tolera un par de mm sobre una pieza de 50 mm
        ok = faltan == 0 and sobran == 0 and len(esc["obstaculos"]) == len(g["objetos"]) and (not errs or max(errs) < tol)
        total_ok += ok
        e_txt = f"error max {max(errs):.2f} mm" if errs else "sin piezas"
        print(f"{'OK ' if ok else 'MAL'} {nombre:20s} piezas {len(esc['piezas'])}/{len(g['verdad'])}, {e_txt}, "
              f"objetos {len(esc['obstaculos'])}/{len(g['objetos'])}")
    print(f"\n{total_ok}/{len(nombres)} escenas correctas")


if __name__ == "__main__":
    main()
