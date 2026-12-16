"""Vision: encuentra las piezas y los objetos extranos en la foto de la camara cenital.

Cada paso es una herramienta de las clases de Vision:
 1. Homografia (homwarp): la foto se endereza a una vista desde arriba de la plancha, 4 pixeles por mm.
 2. Umbral de Otsu sobre min(R, G, B): las piezas son blancas -> mascara binaria.
 3. Morfologia: apertura (borra las lineas de la grilla) y cierre (tapa huecos).
 4. Blobs: cada mancha blanca. Las piezas son DISCOS (50 mm de diametro): no tienen orientacion.
      - del tamano y la forma de 1 pieza -> centro con MOMENTOS (centroide);
      - del tamano de 2-3 piezas (se tocan) -> TEMPLATE MATCHING con un circulo del tamano de la pieza;
      - otra cosa (otro tamano o no es redonda, p. ej. un vaso blanco) -> objeto extrano.
 5. Paralaje: la cara de arriba de la pieza esta 1 cm mas cerca de la camara y se ve un poco corrida
    hacia afuera; se corrige con semejanza de triangulos.
 6. Objetos extranos: resta con la foto de la mesa vacia (funcion diadica), menos las piezas.
    Cada objeto se representa con el circulo que lo encierra y su tipo se reconoce por el color (canal H de HSV):
    cada pixel con color "vota" por el tipo cuyo rango de tono lo contiene.
"""
from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

from calibracion import PX_PER_MM, load_calibration, mat_to_robot_xy  # noqa: F401


# ---------------------------------------------------------------------------
# Pasos
# ---------------------------------------------------------------------------
def vista_desde_arriba(foto: np.ndarray, calib: dict, cfg: dict) -> np.ndarray:
    """Paso 1: homografia pixel -> mm, escalada a PX_PER_MM pixeles por mm."""
    w, h = cfg["mat_size_mm"]
    S = np.diag([PX_PER_MM, PX_PER_MM, 1.0])
    return cv2.warpPerspective(foto, S @ calib["H"], (int(w * PX_PER_MM), int(h * PX_PER_MM)))


def mascara_blanco(vista: np.ndarray, cfg: dict) -> np.ndarray:
    """Pasos 2 y 3: Otsu sobre el canal mas oscuro (lo blanco es claro en los 3 canales) + morfologia."""
    gris = cv2.GaussianBlur(vista.min(axis=2), (5, 5), 0)
    t, _ = cv2.threshold(gris, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    t = max(t, float(cfg["min_white_level"]))   # si no hay piezas, Otsu partiria el ruido de la plancha
    m = (gris > t).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))    # borra la grilla
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))   # tapa huecos
    return m


def mascara_objetos(vista: np.ndarray, vista_vacia: np.ndarray | None, cfg: dict) -> np.ndarray:
    """Paso 6: lo que cambio respecto de la mesa vacia. Sin esa foto: lo que no tiene el color de la plancha."""
    if vista_vacia is not None:
        # diferencia en el canal que mas cambio; umbral FIJO (con Otsu, las piezas blancas y la escalera
        # roja cambian tanto que el umbral queda alto y la mesa azul, que cambia menos, se perdia)
        dif = cv2.absdiff(vista, vista_vacia).max(axis=2)
        dif = cv2.GaussianBlur(dif, (5, 5), 0)
        m = (dif > cfg["umbral_objetos"]).astype(np.uint8) * 255
    else:
        plancha = np.median(vista.reshape(-1, 3), axis=0)
        dist = np.linalg.norm(vista.astype(np.float32) - plancha, axis=2)
        m = (dist > cfg["mat_color_dist"]).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return m


def radio_pieza_px(cfg: dict) -> float:
    """Radio de la pieza en pixeles de la vista desde arriba."""
    return cfg["pieza_diametro_mm"] / 2 * PX_PER_MM


def es_una_pieza(contorno: np.ndarray, r: float) -> bool:
    """Mancha del tamano de una pieza Y redonda: el circulo que la encierra no es mucho mas grande que
    la pieza y la mancha llena ese circulo (un vaso o un papel blanco no cumplen)."""
    (_, _), r_enc = cv2.minEnclosingCircle(contorno)
    lleno = cv2.contourArea(contorno) / (math.pi * r_enc ** 2)
    return r_enc <= 1.25 * r and lleno >= 0.75


def pieza_por_momentos(contorno: np.ndarray) -> dict:
    """Paso 4 (1 pieza): centro = centroide (momentos de orden 0 y 1)."""
    M = cv2.moments(contorno)
    return {"x": M["m10"] / M["m00"], "y": M["m01"] / M["m00"]}


def piezas_por_template(bordes: np.ndarray, mancha: np.ndarray, n: int, r: float) -> list[dict]:
    """Paso 4 (varias piezas tocandose): TEMPLATE MATCHING sobre la imagen de BORDES (Sobel) con el
    contorno de un circulo del tamano de la pieza. Se usan los bordes y no la mancha porque la union
    entre dos piezas pegadas solo se ve como un borde. Se toma el mejor lugar, se borra esa pieza y se
    repite n veces. Se trabaja a mitad de resolucion (mas rapido)."""
    esc = 0.5
    b = bordes * (cv2.dilate(mancha, np.ones((15, 15), np.uint8)) > 0)
    b = np.minimum(b, 0.3 * b.max())        # se recortan los bordes fuertes: la union entre piezas es un borde debil
    b = cv2.resize(b.astype(np.float32), None, fx=esc, fy=esc)
    b = cv2.copyMakeBorder(b, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=0)
    rr = r * esc
    lado = int(2 * rr) + 9
    t = np.zeros((lado, lado), np.float32)
    cv2.circle(t, (lado // 2, lado // 2), int(round(rr)), 1.0, 3)          # el template: un circulo
    piezas = []
    for _ in range(n):
        res = cv2.matchTemplate(b, t, cv2.TM_CCORR)    # suma de borde que cae sobre el circulo
        _, _, _, (x, y) = cv2.minMaxLoc(res)
        x, y = x + lado // 2, y + lado // 2
        piezas.append({"x": (x - 40) / esc, "y": (y - 40) / esc})
        cv2.circle(b, (x, y), int(rr) + 3, 0.0, -1)  # borrar la pieza encontrada (con su contorno)
    return piezas


def son_piezas(piezas: list[dict], mancha: np.ndarray, r: float) -> bool:
    """Control del template matching: los discos encontrados tienen que cubrir la mancha y caer adentro
    de ella (si la mancha es un rectangulo blanco, sobran esquinas sin cubrir)."""
    discos = np.zeros_like(mancha)
    for p in piezas:
        cv2.circle(discos, (int(p["x"]), int(p["y"])), int(r), 255, -1)
    cubierto = np.count_nonzero(discos & mancha) / max(1, np.count_nonzero(mancha))
    adentro = np.count_nonzero(discos & mancha) / max(1, np.count_nonzero(discos))
    return cubierto >= 0.85 and adentro >= 0.85


def corregir_paralaje(x_px: float, y_px: float, cfg: dict) -> tuple[float, float]:
    """Paso 5: semejanza de triangulos. La camara (a altura Hc) ve la pieza (alto h) estirada hacia afuera
    desde el punto justo debajo de ella (nadir N). La mancha incluye la cara de arriba y los costados,
    asi que su centro se corre hacia afuera la mitad: factor 1 + h / (2 (Hc - h))."""
    Hc = cfg.get("camara_altura_mm")
    if not Hc:
        return x_px / PX_PER_MM, y_px / PX_PER_MM
    h = float(cfg["block_mm"])
    N = np.array(cfg["camara_nadir_mat_mm"], float)
    p = np.array([x_px, y_px]) / PX_PER_MM
    p = N + (p - N) / (1.0 + h / (2.0 * (Hc - h)))
    return float(p[0]), float(p[1])


def tipo_objeto(vista: np.ndarray, mascara: np.ndarray, cfg: dict) -> dict:
    """Paso 6: tipo de objeto por color. Cada pixel con color vota por el tipo cuyo rango de tono (H)
    lo contiene; gana el tipo con mas de la mitad de los votos. (No se usa el promedio del tono porque
    el rojo esta en los dos extremos de la escala, 0 y 180, y el promedio daria cualquier cosa.)"""
    hsv = cv2.cvtColor(vista, cv2.COLOR_BGR2HSV)
    pix = hsv[mascara > 0]
    tonos = pix[pix[:, 1] >= cfg["min_saturacion_color"], 0]
    desconocido = {"nombre": "objeto", "alto_mm": None, "rodear": True}
    if len(tonos) < 0.2 * max(1, len(pix)):
        return dict(desconocido, color=f"sin color ({len(tonos) / max(1, len(pix)):.0%} con color)")
    for t in cfg["tipos_objeto"]:
        votos = sum(((lo <= tonos) & (tonos <= hi)).sum() for lo, hi in t["tono"]) / len(tonos)
        if votos > 0.5:
            return dict(t, color=f"{votos:.0%} de los pixeles con su color")
    return dict(desconocido, color="color no reconocido")


# ---------------------------------------------------------------------------
# Todo junto
# ---------------------------------------------------------------------------
def detect_scene(foto: np.ndarray, calib: dict, cfg: dict, bg_image: np.ndarray | None = None,
                 save_debug: Path | None = None) -> dict:
    """Devuelve {"piezas": [...], "obstaculos": [...]} en mm de la plancha y del robot."""
    vista = vista_desde_arriba(foto, calib, cfg)
    vacia = vista_desde_arriba(bg_image, calib, cfg) if bg_image is not None else None
    alto_img, ancho_img = vista.shape[:2]

    # Solo se mira adentro del area de trabajo (sin el borde)
    zona = np.zeros((alto_img, ancho_img), np.uint8)
    b = int(cfg["border_margin_mm"] * PX_PER_MM)
    zona[b:alto_img - b, b:ancho_img - b] = 255

    blanco = mascara_blanco(vista, cfg) & zona
    gris = cv2.GaussianBlur(vista.min(axis=2).astype(np.float32), (5, 5), 0)
    bordes = cv2.magnitude(cv2.Sobel(gris, cv2.CV_32F, 1, 0), cv2.Sobel(gris, cv2.CV_32F, 0, 1))   # Sobel
    r = radio_pieza_px(cfg)
    area_pieza = math.pi * r ** 2

    piezas_px = []
    no_piezas = np.zeros_like(blanco)
    contornos, _ = cv2.findContours(blanco, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contornos:
        n = cv2.contourArea(c) / area_pieza          # cuantas piezas entran en la mancha
        if 0.75 <= n < 1.4 and es_una_pieza(c, r):
            piezas_px.append(pieza_por_momentos(c))
        elif 1.4 <= n < 3.5:
            mancha = np.zeros_like(blanco)
            cv2.drawContours(mancha, [c], -1, 255, -1)
            encontradas = piezas_por_template(bordes, mancha, round(n), r)
            if son_piezas(encontradas, mancha, r):
                piezas_px += encontradas
            else:
                cv2.drawContours(no_piezas, [c], -1, 255, -1)   # mancha blanca grande que no son discos
        elif n >= 0.05:
            cv2.drawContours(no_piezas, [c], -1, 255, -1)  # blanco pero no es pieza: objeto extrano

    # Piezas en mm (con correccion de paralaje) y en ejes del robot
    piezas = []
    ocupado = np.zeros_like(blanco)
    for p in piezas_px:
        cv2.circle(ocupado, (int(p["x"]), int(p["y"])), int(r), 255, -1)
        xm, ym = corregir_paralaje(p["x"], p["y"], cfg)
        xr, yr = mat_to_robot_xy(xm, ym, cfg)
        piezas.append({"x_mat_mm": xm, "y_mat_mm": ym, "x_mm": xr, "y_mm": yr})

    # Objetos extranos: lo que cambio respecto de la mesa vacia, menos las piezas (con sus costados)
    obj = (mascara_objetos(vista, vacia, cfg) | no_piezas) & zona
    obj &= cv2.bitwise_not(cv2.dilate(ocupado, np.ones((int(8 * PX_PER_MM),) * 2, np.uint8)))
    obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, np.ones((11, 11), np.uint8))
    # Se separan por COLOR: cada tipo (mesa azul, escalera roja) se busca por su lado, asi dos objetos
    # pegados de distinto color quedan como dos objetos. Lo que queda sin color conocido es "objeto".
    hsv = cv2.cvtColor(vista, cv2.COLOR_BGR2HSV)
    con_color = hsv[..., 1] >= cfg["min_saturacion_color"]
    usado = np.zeros_like(obj)
    obstaculos = []
    for t in cfg["tipos_objeto"]:
        en_rango = np.zeros(obj.shape, bool)
        for lo, hi in t["tono"]:
            en_rango |= (hsv[..., 0] >= lo) & (hsv[..., 0] <= hi)
        m = ((en_rango & con_color).astype(np.uint8) * 255) & obj
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        usado |= m
        for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            agregar_objeto(obstaculos, c, dict(t, color="por color"), cfg)
    resto = obj & cv2.bitwise_not(cv2.dilate(usado, np.ones((21, 21), np.uint8)))
    resto = cv2.morphologyEx(resto, cv2.MORPH_OPEN, np.ones((11, 11), np.uint8))
    for c in cv2.findContours(resto, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        sola = np.zeros_like(obj)
        cv2.drawContours(sola, [c], -1, 255, -1)
        agregar_objeto(obstaculos, c, tipo_objeto(vista, sola, cfg), cfg)

    escena = {"piezas": piezas, "obstaculos": obstaculos}
    if save_debug is not None:
        guardar_debug(vista, escena, cfg, save_debug)
    return escena


def agregar_objeto(obstaculos: list, contorno, t: dict, cfg: dict) -> None:
    """Agrega un objeto extrano (si no es una mancha chica): circulo que lo encierra, tipo y altura."""
    if cv2.contourArea(contorno) < cfg["min_obstacle_area_mm2"] * PX_PER_MM ** 2:
        return
    (cx, cy), r = cv2.minEnclosingCircle(contorno)
    xm, ym = cx / PX_PER_MM, cy / PX_PER_MM
    xr, yr = mat_to_robot_xy(xm, ym, cfg)
    obstaculos.append({"tipo": t["nombre"], "alto_mm": t["alto_mm"], "rodear": t["rodear"], "color": t["color"],
                       "centro_mat_mm": (xm, ym), "centro_robot_mm": (xr, yr), "radio_mm": r / PX_PER_MM})


def detect_blocks(foto, H, cfg, **_kw) -> list[dict]:
    """Version corta para el gemelo digital: solo la lista de piezas."""
    return detect_scene(foto, {"H": np.asarray(H)}, cfg)["piezas"]


def texto(img: np.ndarray, txt: str, x: int, y: int) -> None:
    """Texto negro con borde blanco: se lee sobre cualquier color."""
    for color, grosor in (((255, 255, 255), 5), ((0, 0, 0), 2)):
        cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, grosor, cv2.LINE_AA)


def guardar_debug(vista: np.ndarray, escena: dict, cfg: dict, path: Path) -> None:
    """Imagen de control: piezas en azul, objetos en rojo con su tipo, zona objetivo en rojo."""
    img = vista.copy()
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(img, f"Piezas {len(escena['piezas'])} | objetos {len(escena['obstaculos'])}", (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    (tcx, tcy), (tl, tw) = cfg["target_center_mat_mm"], cfg["target_size_mm"]
    cv2.rectangle(img, (int((tcx - tl / 2) * PX_PER_MM), int((tcy - tw / 2) * PX_PER_MM)),
                  (int((tcx + tl / 2) * PX_PER_MM), int((tcy + tw / 2) * PX_PER_MM)), (0, 0, 255), 2)
    r = int(radio_pieza_px(cfg))
    for i, p in enumerate(escena["piezas"], 1):
        c = (p["x_mat_mm"] * PX_PER_MM, p["y_mat_mm"] * PX_PER_MM)
        cv2.circle(img, (int(c[0]), int(c[1])), r, (255, 120, 0), 2)
        cv2.drawMarker(img, (int(c[0]), int(c[1])), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        texto(img, f"P{i}", int(c[0]) - 15, int(c[1]) - 20)
    for o in escena["obstaculos"]:
        c = (int(o["centro_mat_mm"][0] * PX_PER_MM), int(o["centro_mat_mm"][1] * PX_PER_MM))
        cv2.circle(img, c, int(o["radio_mm"] * PX_PER_MM), (0, 0, 255), 3)
        texto(img, o["tipo"].upper(), c[0] - 60, c[1])
    cv2.imwrite(str(path), img)
