"""Modulo compacto de calibracion por homografia y deteccion de 3 cubos (2x2x2 cm)."""
from __future__ import annotations
import json
from pathlib import Path
import cv2
import numpy as np

PX_PER_MM = 4.0  # Resolucion de la vista ortorrectificada de la mesa de corte


def compute_homography(img_pts: np.ndarray, mat_pts_mm: np.ndarray) -> np.ndarray:
    H, _ = cv2.findHomography(np.asarray(img_pts, np.float64), np.asarray(mat_pts_mm, np.float64))
    if H is None:
        raise ValueError("No se pudo calcular la homografia con los 4 puntos dados.")
    return H


def mat_to_robot_xy(x_mat: float, y_mat: float, cfg: dict) -> tuple[float, float]:
    ang = np.deg2rad(cfg["mat_rot_deg"])
    c, s = np.cos(ang), np.sin(ang)
    ox, oy = cfg["mat_origin_robot_mm"]
    return float(ox + c * x_mat - s * y_mat), float(oy + s * x_mat + c * y_mat)


def calibrate_interactive(image: np.ndarray, cfg: dict, save_path: Path) -> dict:
    """Click en las 4 esquinas de referencia de la mesa (orden: TL, TR, BR, BL)."""
    w, h = cfg["mat_size_mm"]
    mat_pts = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float64)
    clicks: list[list[float]] = []
    disp = image.copy()

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append([float(x), float(y)])
            cv2.circle(disp, (x, y), 6, (0, 0, 255), -1)
            cv2.putText(disp, f"P{len(clicks)}", (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.imshow("Calibracion (4 esquinas: TL, TR, BR, BL)", disp)

    cv2.imshow("Calibracion (4 esquinas: TL, TR, BR, BL)", disp)
    cv2.setMouseCallback("Calibracion (4 esquinas: TL, TR, BR, BL)", on_mouse)
    while len(clicks) < 4:
        if cv2.waitKey(30) & 0xFF == 27:
            cv2.destroyAllWindows()
            raise RuntimeError("Calibracion cancelada por el usuario.")
    cv2.destroyAllWindows()

    H = compute_homography(np.array(clicks), mat_pts)
    data = {"H_px_to_mat": H.tolist(), "img_pts": clicks, "mat_pts_mm": mat_pts.tolist()}
    save_path.write_text(json.dumps(data, indent=2), encoding="utf-8")
    return data


def load_calibration(path: Path) -> np.ndarray:
    return np.array(json.loads(path.read_text(encoding="utf-8"))["H_px_to_mat"], dtype=np.float64)


def detect_blocks(
    image: np.ndarray,
    H_px_to_mat: np.ndarray,
    cfg: dict,
    method: str = "adaptive_contour",
    bg_image: np.ndarray | None = None,
    save_debug: Path | None = None,
) -> list[dict]:
    """Ortorrectifica la mesa y detecta los 3 cubos (20x20 mm) excluyendo la zona 40x40 mm."""
    w_mm, h_mm = cfg["mat_size_mm"]
    W, H_px = int(w_mm * PX_PER_MM), int(h_mm * PX_PER_MM)
    S = np.diag([PX_PER_MM, PX_PER_MM, 1.0])
    warp = cv2.warpPerspective(image, S @ H_px_to_mat, (W, H_px))

    if method == "background_diff" and bg_image is not None:
        bg_warp = cv2.warpPerspective(bg_image, S @ H_px_to_mat, (W, H_px))
        diff = cv2.cvtColor(cv2.absdiff(warp, bg_warp), cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(cv2.GaussianBlur(diff, (5, 5), 0), 25, 255, cv2.THRESH_BINARY)
    elif method == "hsv_color":
        hsv = cv2.cvtColor(cv2.GaussianBlur(warp, (5, 5), 0), cv2.COLOR_BGR2HSV)
        lo, hi = np.array(cfg["hsv_lower"], np.uint8), np.array(cfg["hsv_upper"], np.uint8)
        mask = cv2.inRange(hsv, lo, hi)
    else:  # adaptive_contour: contraste en espacio Lab contra color mediano de la mesa
        lab = cv2.cvtColor(cv2.GaussianBlur(warp, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
        bg_med = np.median(lab.reshape(-1, 3), axis=0)
        dist = np.linalg.norm(lab - bg_med, axis=2)
        _, mask = cv2.threshold(np.clip(dist, 0, 255).astype(np.uint8), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    k = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)

    # Excluir cuadrado objetivo 4x4 cm y bordes de la mesa
    tcx, tcy = cfg["target_center_mat_mm"]
    hs = cfg["target_square_mm"] / 2.0 + 4.0
    x1, x2 = max(0, int((tcx - hs) * PX_PER_MM)), min(W, int((tcx + hs) * PX_PER_MM))
    y1, y2 = max(0, int((tcy - hs) * PX_PER_MM)), min(H_px, int((tcy + hs) * PX_PER_MM))
    mask[y1:y2, x1:x2] = 0

    side = cfg["block_mm"]
    expected_area = side * side
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    dbg = warp.copy()
    cv2.rectangle(dbg, (x1, y1), (x2, y2), (0, 0, 255), 2)

    for cnt in contours:
        area_mm2 = cv2.contourArea(cnt) / (PX_PER_MM ** 2)
        if not (0.55 * expected_area <= area_mm2 <= 1.65 * expected_area):
            continue
        rect = cv2.minAreaRect(cnt)
        (cx_px, cy_px), (rw_px, rh_px), angle = rect
        rw, rh = rw_px / PX_PER_MM, rh_px / PX_PER_MM
        if min(rw, rh) < 0.65 * side or max(rw, rh) / max(min(rw, rh), 1e-6) > 1.45:
            continue
        xm, ym = cx_px / PX_PER_MM, cy_px / PX_PER_MM
        xr, yr = mat_to_robot_xy(xm, ym, cfg)
        found.append({
            "x_mat_mm": xm, "y_mat_mm": ym, "x_mm": xr, "y_mm": yr,
            "angle_deg": float(angle), "area_mm2": float(area_mm2),
        })
        box = np.int32(cv2.boxPoints(rect))
        cv2.drawContours(dbg, [box], 0, (0, 255, 0), 2)
        cv2.circle(dbg, (int(cx_px), int(cy_px)), 4, (255, 0, 0), -1)

    found.sort(key=lambda b: (b["x_mm"], b["y_mm"]))
    for i, b in enumerate(found, 1):
        cv2.putText(
            dbg, f"B{i} ({b['x_mm']:.0f},{b['y_mm']:.0f})",
            (int(b["x_mat_mm"] * PX_PER_MM) - 35, int(b["y_mat_mm"] * PX_PER_MM) - 14),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1, cv2.LINE_AA,
        )
    if save_debug is not None:
        cv2.imwrite(str(save_debug), dbg)
    return found[:3]


def make_synthetic_scene(cfg: dict, seed: int = 42) -> tuple[np.ndarray, np.ndarray, list[dict]]:
    """Genera una foto sintetica con camara inclinada y 3 cubos 20x20 mm + ground truth."""
    rng = np.random.default_rng(seed)
    w_mm, h_mm = cfg["mat_size_mm"]
    W, H_px = int(w_mm * PX_PER_MM), int(h_mm * PX_PER_MM)
    mat = np.full((H_px, W, 3), (65, 115, 55), dtype=np.uint8)
    for g in range(0, int(w_mm) + 1, 10):
        cv2.line(mat, (int(g * PX_PER_MM), 0), (int(g * PX_PER_MM), H_px), (85, 135, 75), 1)
    for g in range(0, int(h_mm) + 1, 10):
        cv2.line(mat, (0, int(g * PX_PER_MM)), (W, int(g * PX_PER_MM)), (85, 135, 75), 1)

    # Zona objetivo 4x4 cm dibujada en la esquina
    tcx, tcy = cfg["target_center_mat_mm"]
    hs = cfg["target_square_mm"] / 2.0
    cv2.rectangle(
        mat, (int((tcx - hs) * PX_PER_MM), int((tcy - hs) * PX_PER_MM)),
        (int((tcx + hs) * PX_PER_MM), int((tcy + hs) * PX_PER_MM)), (70, 70, 180), 2,
    )

    gt = []
    colors = [(40, 210, 240), (50, 120, 245), (235, 235, 235)]
    side_px = cfg["block_mm"] * PX_PER_MM
    while len(gt) < 3:
        xm, ym = float(rng.uniform(25, w_mm - 25)), float(rng.uniform(25, h_mm - 25))
        if abs(xm - tcx) < hs + 22 and abs(ym - tcy) < hs + 22:
            continue
        if any(np.hypot(xm - g["x_mat_mm"], ym - g["y_mat_mm"]) < 38 for g in gt):
            continue
        ang = float(rng.uniform(-45, 45))
        box = np.int32(cv2.boxPoints(((xm * PX_PER_MM, ym * PX_PER_MM), (side_px, side_px), ang)))
        cv2.fillConvexPoly(mat, box, colors[len(gt)])
        xr, yr = mat_to_robot_xy(xm, ym, cfg)
        gt.append({"x_mat_mm": xm, "y_mat_mm": ym, "x_mm": xr, "y_mm": yr, "angle_deg": ang})

    # Perspectiva de camara superior ligeramente inclinada
    src = np.array([[0, 0], [W, 0], [W, H_px], [0, H_px]], dtype=np.float32)
    dst = np.array([[90, 55], [885, 80], [920, 710], [60, 690]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src, dst)
    cam_img = cv2.warpPerspective(mat, M, (980, 760), borderValue=(35, 35, 35))
    H_px_to_mat = compute_homography(dst, np.array([[0, 0], [w_mm, 0], [w_mm, h_mm], [0, h_mm]], np.float64))
    gt.sort(key=lambda b: (b["x_mm"], b["y_mm"]))
    return cam_img, H_px_to_mat, gt
