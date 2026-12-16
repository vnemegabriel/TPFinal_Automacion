"""Control manual del Dobot E6 desde la terminal (sin DobotStudio).

Uso:   python control_manual.py            (robot del laboratorio, 192.168.5.1)
       python control_manual.py --ip 127.0.0.1   (gemelo digital)

Comandos (escribirlos y Enter):
  pose                  muestra la posicion actual (x y z rx ry rz)
  articulaciones        muestra los angulos J1..J6
  vel 10                velocidad en % (empezar con 10)
  ir X Y Z              mueve en linea recta (MovL) a X Y Z en mm, ventosa vertical
  vertical              endereza la ventosa (apuntando hacia abajo) sin moverse de lugar
  subir                 sube en vertical hasta z segura (mantiene la orientacion)
  mover dx dy dz        se corre dx dy dz mm desde donde esta (ej: mover 0 0 -10)
  home                  sube y va a la postura de reposo
  ventosa on|off        prende / apaga el vacio
  vacio                 lee el sensor de vacio (1 = agarro una pieza)
  estado                dice si el robot esta habilitado, moviendose o con alarma

Calibracion (sin DobotStudio):
  arrastre on|off       on = el brazo se puede mover con la mano; off = vuelve a quedar firme
  mesa                  con la ventosa apoyada en la plancha, guarda la z actual como altura de la mesa
  punto RX RY           con la ventosa apoyada en un cruce, anota lo que dicen las reglas en cm
                        (regla de abajo, regla del costado; ej: punto 5 15) junto con la pose del robot
  ajuste                con 4 puntos o mas: calcula plancha -> robot, muestra el error y lo guarda
  borrar                borra los puntos anotados
  error                 borra un error / alarma del robot
  ayuda                 muestra esta lista
  salir                 apaga la ventosa, deshabilita y desconecta

Antes de cada movimiento se chequean los limites seguros (z minima, radio).
Tener SIEMPRE a mano la parada de emergencia.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import socket
import sys
from pathlib import Path

from DobotTCP import Dobot

from calibracion import ajuste_plancha_robot

LAB_CFG = Path(__file__).resolve().parent / "lab_config.json"   # lo lee el programa principal


def cfg_guardada() -> dict:
    try:
        return json.loads(LAB_CFG.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def guardar(**valores) -> None:
    d = cfg_guardada()
    d.update(valores)
    LAB_CFG.write_text(json.dumps(d, indent=2), encoding="utf-8")


Z_MESA = float(cfg_guardada().get("z_table_mm", 73.2))   # z con la ventosa apoyada en la plancha
Z_MIN = Z_MESA - 4.0   # se permite apoyar la ventosa (la goma se comprime), nunca mas abajo
Z_SEGURA = 180.0
R_MIN, R_MAX = 80.0, 470.0
RPY = (180.0, 0.0, 0.0)            # ventosa vertical hacia abajo
Q_HOME = (90, -25, -85, 20, 90, 0)


def numeros(texto) -> list[float]:
    return [float(v) for v in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", str(texto))]


def leer_pose(bot) -> list[float]:
    r = bot.GetPose()
    return numeros(r[1] if isinstance(r, tuple) else r)[:6]


def chequear(x, y, z) -> str | None:
    r = math.hypot(x, y)
    if z < Z_MIN:
        return f"z={z:.1f} esta por debajo de z minima ({Z_MIN:.1f} mm)"
    if not R_MIN <= r <= R_MAX:
        return f"radio {r:.0f} mm fuera de [{R_MIN:.0f}, {R_MAX:.0f}] mm"
    return None


def mover_lineal(bot, x, y, z, rpy=None) -> None:
    """MovL a (x, y, z). Por defecto la ventosa queda vertical (rx=180, ry=0) y se MANTIENE el giro
    actual de la muneca (rz), asi la muneca no da vueltas grandes ni enrosca la manguera."""
    problema = chequear(x, y, z)
    if problema:
        print("  NO se mueve:", problema)
        return
    if rpy is None:
        rpy = (RPY[0], RPY[1], leer_pose(bot)[5])
    rx, ry, rz = rpy
    bot.MovL(f"pose={{{x:.2f},{y:.2f},{z:.2f},{rx:.2f},{ry:.2f},{rz:.2f}}}")
    print(f"  -> ({x:.1f}, {y:.1f}, {z:.1f})")


def main() -> None:
    global Z_MESA, Z_MIN
    ap = argparse.ArgumentParser(description="Control manual del Dobot E6 por TCP/IP")
    ap.add_argument("--ip", default="192.168.5.1")
    ap.add_argument("--port", type=int, default=29999)
    args = ap.parse_args()

    # 1) Antes de nada: ¿el robot acepta conexiones en ese puerto? (corta a los 5 s)
    print(f"Probando {args.ip}:{args.port} ...")
    try:
        socket.create_connection((args.ip, args.port), timeout=5).close()
    except OSError as e:
        print(f"\nNO se pudo conectar ({e}).")
        print("Revisar: robot prendido y en modo TCP/IP, DobotStudio CERRADA, cable e IP 192.168.5.10.")
        sys.exit(1)

    # 2) Si el robot no contesta un comando en 15 s, se corta con un error (en vez de quedarse colgado)
    socket.setdefaulttimeout(15)
    bot = Dobot(args.ip, args.port)
    try:
        bot.Connect()
        bot.SetWaitForMotion(True)       # cada movimiento espera a terminar antes del siguiente
        bot.ClearError()
        bot.EnableRobot()
        bot.SpeedFactor(10)
    except (OSError, socket.timeout) as e:
        print(f"\nEl robot no respondio ({e}).")
        print("Lo mas comun: DobotStudio sigue conectada (cerrarla del todo) o la parada de emergencia esta apretada.")
        try:
            bot.Disconnect()
        except Exception:
            pass
        sys.exit(1)
    print("Conectado y habilitado a 10 % de velocidad. Escribi 'ayuda' para ver los comandos.")
    print(f"Altura de mesa en uso: {Z_MESA:.2f} mm (no baja de {Z_MIN:.2f} mm)")

    puntos: list[tuple[tuple[float, float], tuple[float, float]]] = []   # ((x, y) plancha mm, (x, y) robot mm)
    try:
        while True:
            try:
                linea = input("dobot> ").strip().lower()
            except EOFError:
                break
            if not linea:
                continue
            cmd, *resto = linea.split()
            v = numeros(" ".join(resto))
            try:
                if cmd == "salir":
                    break
                elif cmd == "ayuda":
                    print(__doc__.split("Comandos")[1].split("Antes")[0])
                elif cmd == "pose":
                    p = leer_pose(bot)
                    print("  x={:.2f} y={:.2f} z={:.2f} rx={:.1f} ry={:.1f} rz={:.1f}".format(*p),
                          f"  (radio {math.hypot(p[0], p[1]):.0f} mm)")
                elif cmd == "articulaciones":
                    r = bot.GetAngle()
                    print("  J1..J6 =", numeros(r[1] if isinstance(r, tuple) else r)[:6])
                elif cmd == "vel" and len(v) == 1:
                    bot.SpeedFactor(int(max(1, min(100, v[0]))))
                    print(f"  velocidad {int(v[0])} %")
                elif cmd == "ir" and len(v) == 3:
                    mover_lineal(bot, *v)
                elif cmd == "mover" and len(v) == 3:
                    p = leer_pose(bot)        # relativo: mantiene la orientacion que tiene ahora
                    mover_lineal(bot, p[0] + v[0], p[1] + v[1], p[2] + v[2], rpy=p[3:6])
                elif cmd == "subir":
                    p = leer_pose(bot)
                    mover_lineal(bot, p[0], p[1], max(p[2], Z_SEGURA), rpy=p[3:6])
                elif cmd == "vertical":
                    p = leer_pose(bot)        # endereza la ventosa sin moverse de lugar
                    mover_lineal(bot, p[0], p[1], p[2])
                elif cmd == "home":
                    x, y, z = leer_pose(bot)[:3]
                    if z < Z_SEGURA - 5:
                        mover_lineal(bot, x, y, Z_SEGURA)
                    bot.MovJ("joint={" + ",".join(str(q) for q in Q_HOME) + "}")
                    print("  -> home")
                elif cmd == "ventosa" and resto and resto[0] in ("on", "off"):
                    bot.ToolDO(1, 1 if resto[0] == "on" else 0)
                    print(f"  ventosa {resto[0]}")
                elif cmd == "vacio":
                    r = bot.ToolDI(1)
                    print("  sensor de vacio =", r[1] if isinstance(r, tuple) else r)
                elif cmd == "estado":
                    r = bot.RobotMode()
                    modo = str(r[1] if isinstance(r, tuple) else r).strip("{} ")
                    nombres = {"4": "deshabilitado", "5": "habilitado y quieto", "7": "moviendose",
                               "9": "con ALARMA (usar 'error')", "11": "detenido por colision"}
                    print(f"  RobotMode = {modo} ({nombres.get(modo, 'ver manual')})")
                elif cmd == "mesa":
                    z = leer_pose(bot)[2]
                    Z_MESA, Z_MIN = z, z - 4.0
                    guardar(z_table_mm=round(z, 2))
                    print(f"  Altura de mesa guardada: z_table_mm = {z:.2f} mm (en {LAB_CFG.name})")
                elif cmd == "arrastre" and resto and resto[0] in ("on", "off"):
                    if resto[0] == "on":
                        bot.StartDrag()
                        print("  modo arrastre: mover el brazo con la mano (despacio). 'arrastre off' para terminar")
                    else:
                        bot.StopDrag()
                        print("  modo arrastre apagado: el brazo queda firme")
                elif cmd == "punto" and len(v) == 2:
                    ox, oy = cfg_guardada().get("regla_offset_mm", (0.0, 100.0))
                    plancha = (v[0] * 10 - ox, v[1] * 10 - oy)     # reglas (cm) -> mm del area de trabajo
                    x, y = leer_pose(bot)[:2]
                    puntos.append((plancha, (x, y)))
                    print(f"  punto {len(puntos)}: reglas ({v[0]:g}, {v[1]:g}) cm -> robot ({x:.2f}, {y:.2f}) mm")
                elif cmd == "ajuste":
                    if len(puntos) < 4:
                        print(f"  hay {len(puntos)} punto(s); hacen falta 4 o mas")
                    else:
                        aj = ajuste_plancha_robot([p for p, _ in puntos], [r for _, r in puntos])
                        print("  error de cada punto (mm):", ", ".join(f"{e:.2f}" for e in aj["errores_mm"]),
                              f"| escala {aj['escala']:.3f} (tiene que dar ~1.00)")
                        if aj["max_mm"] > 1.5:
                            print("  OJO: algun error > 1.5 mm. Conviene 'borrar' y repetir ese punto.")
                        guardar(H_plancha_robot=aj["H"])
                        print(f"  ajuste guardado en {LAB_CFG.name}")
                elif cmd == "borrar":
                    puntos.clear()
                    print("  puntos borrados")
                elif cmd == "error":
                    bot.ClearError()
                    bot.EnableRobot()
                    print("  errores borrados")
                else:
                    print("  comando no reconocido (escribi 'ayuda')")
            except Exception as e:      # un error del robot no cierra el programa
                print("  ERROR del robot:", e)
                print("  Revisar el robot; con 'error' se borra la alarma.")
    finally:
        # Cada paso por separado: si uno falla, igual se hacen los demas
        for paso in (bot.StopDrag, lambda: bot.ToolDO(1, 0), bot.DisableRobot):
            try:
                paso()
            except Exception as e:
                print("  (aviso al cerrar:", e, ")")
        try:
            bot.Disconnect()
        except Exception:
            pass
        print("Desconectado. Mirar la luz: azul = deshabilitado.")


if __name__ == "__main__":
    main()
