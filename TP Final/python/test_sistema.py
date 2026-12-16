"""Pruebas automaticas de todo el programa, sin robot ni camara.

    python test_sistema.py

1. Calibracion: la homografia plancha -> robot recupera una transformacion conocida y un punto
   mal marcado se nota en el error.
2. Planificador: rodea un objeto alto que corta la recta, pasa por arriba de uno bajo, y sale
   bien de una pieza pegada a un objeto.
3. Programa completo (dry-run) en todas las escenas: tiene que apilar todas las piezas, una arriba
   de la otra, sin chocar ningun objeto.
"""
from __future__ import annotations

import contextlib
import io
import math

import numpy as np

from calibracion import ajuste_plancha_robot
from config import CFG
from dobot_pick_place import correr
from escenas_prueba import MundoSimulado, escenas, geometria_prueba
from planificador import circulos_prohibidos, distancia_a_segmento, plan_pick_place
from robot import DobotController

resultados = []


def chequear(nombre: str, ok: bool, detalle: str = "") -> None:
    resultados.append(ok)
    print(f"{'OK ' if ok else 'MAL'} {nombre}" + (f"  ({detalle})" if detalle else ""))


# 1. Calibracion plancha -> robot
rng = np.random.default_rng(0)
mat = np.array([(50, 50), (300, 50), (300, 150), (50, 150), (175, 100)], float)
a = math.radians(178.5)
R = np.array([[math.cos(a), math.sin(a)], [math.sin(a), -math.cos(a)]])     # rotacion con espejo
rob = mat @ R.T + [97.8, 200.0] + rng.normal(0, 0.15, mat.shape)
aj = ajuste_plancha_robot(mat, rob)
chequear("homografia plancha->robot con ruido de 0.15 mm", aj["max_mm"] < 0.5, f"error max {aj['max_mm']:.2f} mm")
rob[4] += [3.0, 0.0]
chequear("un punto corrido 3 mm se nota en el error", ajuste_plancha_robot(mat, rob)["max_mm"] > 1.0)

# 2. Planificador (en mm del robot, sin pasar por la plancha)
cfg = dict(CFG, H_plancha_robot=np.eye(3).tolist())
pieza = {"x_mm": 150.0, "y_mm": 300.0}
alto = {"tipo": "escalera", "alto_mm": 80.0, "rodear": True, "centro_robot_mm": (0.0, 330.0), "radio_mm": 22.5}
bajo = dict(alto, tipo="mesa", alto_mm=10.0, rodear=False, radio_mm=27.5)


def pasa_lejos(plan, ob, dist):
    return all(distancia_a_segmento(ob["centro_robot_mm"], (a.x, a.y), (b.x, b.y)) >= dist for a, b in zip(plan, plan[1:]))


plan = plan_pick_place((150.0, 300.0), pieza, (-150.0, 300.0), 1, [alto], cfg)
vias = [w for w in plan if w.etiqueta.startswith("via")]
chequear("rodea un objeto alto que corta la recta", vias and pasa_lejos(plan, alto, alto["radio_mm"] + 40),
         f"{len(vias)} punto(s) via")
plan = plan_pick_place((150.0, 300.0), pieza, (-150.0, 300.0), 1, [bajo], cfg)
chequear("pasa por arriba de un objeto bajo", not any(w.etiqueta.startswith("via") for w in plan)
         and plan[0].z >= cfg["z_table_mm"] + 10 + cfg["block_mm"], f"traslado a z={plan[0].z:.0f}")
pegado = dict(alto, centro_robot_mm=(150.0, 360.0))   # objeto a 3 cm de la pieza
plan = plan_pick_place((300.0, 100.0), pieza, (-150.0, 300.0), 1, [pegado], cfg)
tramos = list(zip(plan, plan[1:]))
lejos = all(distancia_a_segmento(pegado["centro_robot_mm"], (a.x, a.y), (b.x, b.y)) >= pegado["radio_mm"] + 25
            for a, b in tramos if a.accion == "mover" and b.accion == "mover" and (a.x, a.y) != (pieza["x_mm"], pieza["y_mm"])
            and (b.x, b.y) != (pieza["x_mm"], pieza["y_mm"]))
chequear("pieza pegada a un objeto: entra y sale alejandose", lejos)

# 3. Programa completo en el mundo simulado
cfg = geometria_prueba(dict(CFG))
for nombre in escenas(cfg):
    if nombre == "mesa_vacia":
        continue
    mundo = MundoSimulado(nombre, cfg)
    with contextlib.redirect_stdout(io.StringIO()):
        with DobotController(cfg, dry_run=True, bot=mundo.bot()) as ctrl:
            n = correr(ctrl, mundo.foto, mundo.calib, cfg)
    tcx, tcy = cfg["target_center_mat_mm"]
    en_pila = [p for p in mundo.piezas if math.hypot(p["x"] - tcx, p["y"] - tcy) < 5]
    niveles = sorted(round(p.get("z0", 0.0) / cfg["block_mm"]) for p in en_pila)
    total = len(escenas(cfg)[nombre]["piezas"])
    ok = n == total and niveles == list(range(total)) and not mundo.colisiones
    chequear(f"dry-run {nombre}", ok, f"pila={n}/{total}, choques={len(mundo.colisiones)}")

print(f"\n{sum(resultados)}/{len(resultados)} pruebas correctas")
raise SystemExit(0 if all(resultados) else 1)
