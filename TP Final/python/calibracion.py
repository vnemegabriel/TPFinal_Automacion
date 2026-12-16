"""Calibracion: pasar de pixeles de la foto a mm de la plancha, y de mm de la plancha a mm del robot.

Las dos cosas se hacen con lo mismo que vimos en clase: una HOMOGRAFIA (transformacion entre dos
planos) calculada con puntos conocidos.

1. Camara -> plancha:  se hace clic en 9 cruces de la grilla de la plancha en la foto.
   Con esos 9 pares (pixel, mm) se calcula la homografia por minimos cuadrados.
2. Plancha -> robot:   se apoya la ventosa en 4 cruces de la grilla y se lee GetPose().
   Con esos 4 pares (mm de la plancha, mm del robot) se calcula otra homografia.

Con mas puntos que los 4 minimos se puede medir el error de cada punto: si uno da mucho mas
que los demas, ese punto se marco mal.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

PX_PER_MM = 4.0   # resolucion de la vista desde arriba de la plancha (4 pixeles por mm)


# ---------------------------------------------------------------------------
# Homografia (la misma funcion sirve para camara->plancha y plancha->robot)
# ---------------------------------------------------------------------------
def homografia(origen, destino) -> np.ndarray:
    """Homografia H (3x3) que lleva los puntos `origen` a los puntos `destino` (minimos cuadrados)."""
    H, _ = cv2.findHomography(np.asarray(origen, np.float64), np.asarray(destino, np.float64), 0)
    if H is None:
        raise ValueError("No se pudo calcular la homografia: revisar los puntos.")
    return H


def aplicar(H: np.ndarray, pts) -> np.ndarray:
    """Aplica la homografia a una lista de puntos (x, y). Coordenadas homogeneas: (x, y, 1) -> dividir por w."""
    p = np.c_[np.asarray(pts, np.float64).reshape(-1, 2), np.ones(len(np.asarray(pts).reshape(-1, 2)))]
    q = p @ H.T
    return q[:, :2] / q[:, 2:3]


def errores(H: np.ndarray, origen, destino) -> np.ndarray:
    """Distancia entre cada punto destino y donde lo pone la homografia (mm)."""
    return np.linalg.norm(aplicar(H, origen) - np.asarray(destino, np.float64), axis=1)


# ---------------------------------------------------------------------------
# Plancha -> robot
# ---------------------------------------------------------------------------
def H_plancha_robot(cfg: dict) -> np.ndarray:
    """Homografia plancha -> robot guardada por lab_gui. Acepta el formato anterior (rotacion A + traslacion t)."""
    if cfg.get("H_plancha_robot") is not None:
        return np.asarray(cfg["H_plancha_robot"], np.float64)
    fit = cfg.get("mat_to_robot_fit")
    if fit:
        A, t = np.asarray(fit["A"], float), np.asarray(fit["t"], float)
        return np.array([[A[0, 0], A[0, 1], t[0]], [A[1, 0], A[1, 1], t[1]], [0.0, 0.0, 1.0]])
    raise ValueError("Falta calibrar plancha -> robot (lab_gui: 4 puntos + 'Calcular ajuste').")


def mat_to_robot_xy(x_mat: float, y_mat: float, cfg: dict) -> tuple[float, float]:
    """mm de la plancha -> mm del robot."""
    p = aplicar(H_plancha_robot(cfg), [(x_mat, y_mat)])[0]
    return float(p[0]), float(p[1])


def robot_to_mat_xy(xr: float, yr: float, cfg: dict) -> tuple[float, float]:
    """mm del robot -> mm de la plancha (homografia inversa)."""
    p = aplicar(np.linalg.inv(H_plancha_robot(cfg)), [(xr, yr)])[0]
    return float(p[0]), float(p[1])


def ajuste_plancha_robot(pts_plancha, pts_robot) -> dict:
    """Plancha -> robot con N >= 4 puntos tocados con la ventosa.
    La plancha es un plano rigido: para el robot solo esta girada, corrida (y espejada). Por eso se ajusta
    una transformacion AFIN por minimos cuadrados:  x_r = a*x + b*y + c,  y_r = d*x + e*y + f.
    Con 4 puntos hay 8 ecuaciones y 6 incognitas, asi que el error de cada punto dice si alguno se marco mal.
    (Una homografia tiene 8 incognitas: con 4 puntos pasa justo por todos y un punto mal marcado no se nota.)"""
    P = np.asarray(pts_plancha, np.float64)
    R = np.asarray(pts_robot, np.float64)
    M = np.c_[P, np.ones(len(P))]                     # filas [x, y, 1]
    coef, *_ = np.linalg.lstsq(M, R, rcond=None)      # 3 x 2
    H = np.vstack([coef.T, [0.0, 0.0, 1.0]])
    e = errores(H, P, R)
    escala = np.sqrt(abs(np.linalg.det(H[:2, :2])))   # tendria que dar ~1 (1 mm de plancha = 1 mm del robot)
    return {"H": H.tolist(), "errores_mm": e.tolist(), "max_mm": float(e.max()), "escala": float(escala)}


# ---------------------------------------------------------------------------
# Camara -> plancha: guardar / cargar / ventana de clics
# ---------------------------------------------------------------------------
def guardar_calibracion(H: np.ndarray, img_pts, mat_pts, path: Path) -> dict:
    e = errores(H, img_pts, mat_pts)
    data = {"H_px_to_mat": H.tolist(), "img_pts": np.asarray(img_pts).tolist(),
            "mat_pts_mm": np.asarray(mat_pts).tolist(), "errores_mm": e.tolist()}
    Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")
    return data


def load_calibration(path: Path) -> dict:
    """Carga calibration.json y devuelve {"H": homografia pixel -> mm de la plancha, ...}."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    data["H"] = np.array(data["H_px_to_mat"], dtype=np.float64)
    return data


def calibrate_interactive(image: np.ndarray, cfg: dict, save_path: Path) -> dict:
    """Ventana para hacer clic en los cruces de la grilla (en el orden de calib_pts_mm).
    Z = deshacer el ultimo clic, ESC = cancelar. Al terminar calcula la homografia y el error."""
    mat_pts = np.array(cfg["calib_pts_mm"], np.float64)
    ox, oy = cfg.get("regla_offset_mm", (0.0, 0.0))
    # Lo que se lee en las reglas impresas de la plancha (cm), para saber donde hacer clic
    nombres = [f"P{i + 1}: regla abajo {(p[0] + ox) / 10:g}, regla costado {(p[1] + oy) / 10:g}" for i, p in enumerate(mat_pts)]
    clics: list[tuple[float, float]] = []
    ventana = "Calibracion: clic en cada cruce | Z: deshacer | ESC: cancelar"

    def dibujar():
        img = image.copy()
        for i, (x, y) in enumerate(clics):
            cv2.circle(img, (int(x), int(y)), 5, (0, 0, 255), -1)
            cv2.putText(img, f"P{i + 1}", (int(x) + 8, int(y) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        if len(clics) < len(mat_pts):
            cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
            cv2.putText(img, "Clic en " + nombres[len(clics)], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(ventana, img)

    def mouse(evento, x, y, _flags, _param):
        if evento == cv2.EVENT_LBUTTONDOWN and len(clics) < len(mat_pts):
            clics.append((float(x), float(y)))
            dibujar()

    cv2.namedWindow(ventana, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(ventana, mouse)
    dibujar()
    try:
        while len(clics) < len(mat_pts):
            tecla = cv2.waitKey(30) & 0xFF
            if tecla == 27 or cv2.getWindowProperty(ventana, cv2.WND_PROP_VISIBLE) < 1:
                raise RuntimeError("Calibracion cancelada.")
            if tecla in (ord("z"), ord("Z")) and clics:
                clics.pop()
                dibujar()
    finally:
        cv2.destroyAllWindows()

    H = homografia(clics, mat_pts)
    data = guardar_calibracion(H, clics, mat_pts, save_path)
    e = np.array(data["errores_mm"])
    print(f"Homografia con {len(clics)} puntos: error maximo {e.max():.2f} mm (limite {cfg['max_reproj_err_mm']} mm)")
    for nombre, err in zip(nombres, e):
        print(f"  {nombre}: error {err:.2f} mm")
    data["H"] = H
    return data
