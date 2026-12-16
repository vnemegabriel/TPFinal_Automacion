"""Planificador de trayectorias con puntos via (Parte 2 y 3).

No habla con el robot ni con la camara: recibe posiciones en mm del robot y devuelve la lista
de puntos por los que tiene que pasar la ventosa (`Waypoint`).

Idea (clase de trayectorias: puntos via + tramos rectos en cartesiano = MovL):
 1. Altura de traslado: la minima que deja pasar por encima de las otras piezas, de la pila y de
    los objetos bajos (como mucho z_safe).
 2. Cada objeto que no se puede pasar por arriba es un CIRCULO prohibido: el circulo que lo encierra
    agrandado el radio de la pieza (la pieza cuelga alrededor de la ventosa) + `margen_objetos_mm`.
 3. Si la recta entre dos puntos corta un circulo, se agrega un punto via al costado del circulo
    (por el lado mas corto) y se revisan de nuevo los dos tramos nuevos.
 4. Tomar y soltar son movimientos verticales sobre la pieza y sobre la pila.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Waypoint:
    x: float
    y: float
    z: float
    rz: float = 0.0           # giro de la muneca (grados); con piezas redondas siempre 0
    modo: str = "L"           # "L" = MovL (recta), "J" = MovJ
    accion: str = "mover"     # "mover", "tomar" (bajar + vacio + subir) o "soltar" (bajar + soltar + subir)
    nivel: int = 1
    etiqueta: str = ""


# ---------------------------------------------------------------------------
# Objetos: pasar por arriba o rodear
# ---------------------------------------------------------------------------
def se_puede_pasar_por_arriba(ob: dict, cfg: dict) -> bool:
    """Objeto bajo que se puede pasar por arriba, con la pieza colgando y el margen, sin superar z_safe.
    Los objetos marcados "rodear" (la escalera) y los de color desconocido nunca se pasan por arriba."""
    if ob.get("alto_mm") is None or ob.get("rodear"):
        return False
    libre = cfg["z_safe_mm"] - cfg["z_table_mm"] - cfg["block_mm"] - cfg["margen_altura_mm"]
    return ob["alto_mm"] <= libre


def objetos_debajo(obstaculos: list[dict], camino, cfg: dict, con_pieza: bool = True) -> list[dict]:
    """Objetos bajos que quedan debajo del camino. Con la pieza agarrada, lo que pasa por arriba es un
    disco (radio de la pieza + margen) alrededor de la ventosa; sin pieza (yendo a buscarla), solo la
    ventosa + margen."""
    ancho = (cfg["pieza_diametro_mm"] / 2 if con_pieza else 0.0) + cfg["margen_objetos_mm"]
    debajo = []
    for ob in obstaculos:
        if not se_puede_pasar_por_arriba(ob, cfg):
            continue
        c, r = ob["centro_robot_mm"], ob["radio_mm"] + ancho
        if any(distancia_a_segmento(c, a, b) <= r for a, b in zip(camino[:-1], camino[1:])):
            debajo.append(ob)
    return debajo


def altura_traslado(obstaculos: list[dict], nivel_pila: int, cfg: dict, ida=None, vuelta=None) -> float:
    """z de traslado: plancha + lo mas alto a pasar + pieza colgando + margen. Lo mas alto a pasar es
    el mayor de: otra pieza (1 alto), la pila antes de soltar (nivel_pila - 1 altos) y los objetos
    bajos que quedan DEBAJO del camino de ida (sin pieza) o de vuelta (con la pieza).
    Sin caminos, cuentan todos los objetos bajos."""
    h = cfg["block_mm"]
    alto = max(h, (nivel_pila - 1) * h)
    if ida is None:
        bajos = [ob for ob in obstaculos if se_puede_pasar_por_arriba(ob, cfg)]
    else:
        bajos = objetos_debajo(obstaculos, ida, cfg, con_pieza=False) + objetos_debajo(obstaculos, vuelta, cfg)
    for ob in bajos:
        alto = max(alto, ob["alto_mm"])
    z = cfg["z_table_mm"] + alto + h + cfg["margen_altura_mm"]
    return min(z, cfg["z_safe_mm"])


def circulos_prohibidos(obstaculos: list[dict], cfg: dict) -> list[tuple[float, float, float]]:
    """(x, y, radio) en mm del robot de cada objeto que hay que rodear, y la base del robot."""
    agrandar = cfg["pieza_diametro_mm"] / 2 + cfg["margen_objetos_mm"]   # la pieza cuelga alrededor de la ventosa
    circulos = [(ob["centro_robot_mm"][0], ob["centro_robot_mm"][1], ob["radio_mm"] + agrandar)
                for ob in obstaculos if not se_puede_pasar_por_arriba(ob, cfg)]
    circulos.append((0.0, 0.0, cfg["r_min_mm"] + 20.0))   # alrededor de la base no se puede pasar
    return circulos


# ---------------------------------------------------------------------------
# Puntos via
# ---------------------------------------------------------------------------
def distancia_a_segmento(c, a, b) -> float:
    """Distancia del punto c al segmento a-b (proyeccion del punto sobre la recta, recortada al segmento)."""
    a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(c, float)
    ab = b - a
    t = 0.0 if not ab.any() else float(np.clip(np.dot(c - a, ab) / np.dot(ab, ab), 0.0, 1.0))
    return float(np.linalg.norm(a + t * ab - c))


def salir_del_circulo(p, circulos):
    """Si p esta dentro de un circulo (pieza pegada a un objeto), el punto donde se sale de el
    alejandose en linea recta del centro. Si no, devuelve p."""
    for cx, cy, R in circulos[:-1]:                       # la base no cuenta
        d = math.hypot(p[0] - cx, p[1] - cy)
        if d < R:
            u = ((p[0] - cx) / max(d, 1e-6), (p[1] - cy) / max(d, 1e-6))
            return (cx + u[0] * (R + 5), cy + u[1] * (R + 5))
    return p


def camino(a, b, circulos, profundidad: int = 0) -> list | None:
    """Lista de puntos [a, ..., b] (en el plano) que no corta ningun circulo.
    Si la recta a-b corta un circulo, se agrega un punto via al costado y se revisa cada mitad."""
    for cx, cy, R in circulos:
        if distancia_a_segmento((cx, cy), a, b) < R and math.hypot(a[0] - cx, a[1] - cy) > R - 1 \
                and math.hypot(b[0] - cx, b[1] - cy) > R - 1:
            if profundidad > 6:
                return None
            # Punto via: desde el centro, perpendicular a la recta, por el lado del que pasa la recta
            d = np.array(b, float) - np.array(a, float)
            n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-9)
            lado = 1.0 if np.dot(np.array(a, float) - (cx, cy), n) >= 0 else -1.0
            via = None
            for l in (lado, -lado):                    # primero el lado corto; si no sirve, el otro
                v = (float(cx + l * n[0] * R * 1.15), float(cy + l * n[1] * R * 1.15))
                if not any(math.hypot(v[0] - ox, v[1] - oy) < oR for ox, oy, oR in circulos):
                    via = v
                    break
            if via is None:
                return None
            ida = camino(a, via, circulos, profundidad + 1)
            vuelta = camino(via, b, circulos, profundidad + 1)
            if ida is None or vuelta is None:
                return None
            return ida + vuelta[1:]
    return [tuple(a), tuple(b)]


def camino_con_salidas(a, b, circulos) -> list | None:
    """Como `camino`, pero si a o b estan pegados a un objeto, primero se sale (o se entra) en linea recta."""
    sa, sb = salir_del_circulo(a, circulos), salir_del_circulo(b, circulos)
    medio = camino(sa, sb, circulos)
    if medio is None:
        return None
    return ([tuple(a)] if sa != a else []) + medio + ([tuple(b)] if sb != b else [])


# ---------------------------------------------------------------------------
# Plan de una pieza
# ---------------------------------------------------------------------------
def z_toma(cfg: dict) -> float:
    return cfg["z_table_mm"] + cfg["block_mm"] - cfg["z_pick_offset_mm"]


def z_entrega(cfg: dict, nivel_pila: int) -> float:
    """Altura de la ventosa para dejar la pieza numero `nivel_pila` (1, 2, 3...) de la pila."""
    return cfg["z_table_mm"] + nivel_pila * cfg["block_mm"] + cfg["z_place_clearance_mm"]


def plan_pick_place(desde_xy, pieza: dict, destino_xy, nivel_pila: int, obstaculos: list[dict], cfg: dict) -> list[Waypoint]:
    """Puntos de paso para llevar una pieza hasta la pila. Lanza ValueError si no hay camino."""
    circulos = circulos_prohibidos(obstaculos, cfg)
    p = (pieza["x_mm"], pieza["y_mm"])
    t = tuple(destino_xy)

    ida = camino_con_salidas(tuple(desde_xy), p, circulos)
    vuelta = camino_con_salidas(p, t, circulos)
    if ida is None or vuelta is None:
        raise ValueError("No hay camino libre: un objeto extrano bloquea el paso.")
    # la altura se elige despues del camino en planta: solo cuentan los objetos bajos que quedan debajo
    z = altura_traslado(obstaculos, nivel_pila, cfg, ida=list(ida), vuelta=list(vuelta))

    plan = [Waypoint(desde_xy[0], desde_xy[1], z, 0.0, etiqueta="subir")]
    plan += [Waypoint(x, y, z, 0.0, etiqueta=f"via_ida_{i}") for i, (x, y) in enumerate(ida[1:-1], 1)]
    plan.append(Waypoint(p[0], p[1], z, 0.0, etiqueta="sobre_pieza"))
    plan.append(Waypoint(p[0], p[1], z_toma(cfg), 0.0, accion="tomar", etiqueta="tomar"))
    plan += [Waypoint(x, y, z, 0.0, etiqueta=f"via_vuelta_{i}") for i, (x, y) in enumerate(vuelta[1:-1], 1)]
    plan.append(Waypoint(t[0], t[1], z, 0.0, etiqueta="sobre_pila"))
    plan.append(Waypoint(t[0], t[1], z_entrega(cfg, nivel_pila), 0.0, accion="soltar", etiqueta="soltar"))
    return plan


def validar_plan(plan: list[Waypoint], cfg: dict) -> list[str]:
    """Limites seguros de la Parte 1 en todos los puntos. Devuelve la lista de problemas (vacia = OK)."""
    errores = []
    for wp in plan:
        r = math.hypot(wp.x, wp.y)
        if not (cfg["r_min_mm"] <= r <= cfg["r_max_mm"]):
            errores.append(f"{wp.etiqueta}: r={r:.0f} mm fuera de [{cfg['r_min_mm']}, {cfg['r_max_mm']}]")
        if wp.z < cfg["z_min_mm"] and cfg["z_min_mm"] > cfg["z_table_mm"]:
            errores.append(f"{wp.etiqueta}: z={wp.z:.1f} mm < z_min")
        if wp.accion in ("tomar", "soltar") and r < cfg["r_pick_min_mm"]:
            errores.append(f"{wp.etiqueta}: r={r:.0f} mm < r_pick_min (no llega con la ventosa vertical)")
    return errores
