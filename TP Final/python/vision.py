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
    yf = -y_mat if cfg.get("mat_y_flip", False) else y_mat
    return float(ox + c * x_mat - s * yf), float(oy + s * x_mat + c * yf)


def calibrate_interactive(image: np.ndarray, cfg: dict, save_path: Path) -> dict:
    """Click en 4 puntos conocidos de la grilla con zoom (rueda/+/-), pan (clic der) y lupa."""
    w, h = cfg["mat_size_mm"]
    default_pts = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]
    mat_pts = np.array(cfg.get("calib_pts_mm", default_pts), dtype=np.float64)
    labels = [f"P{i+1} ({int(p[0])}x{int(p[1])}mm)" for i, p in enumerate(mat_pts)]
    clicks: list[list[float]] = []
    win = "Calibracion (Rueda/+/-: zoom | Clic der: mover | Z: deshacer | ESC: salir)"

    img_h, img_w = image.shape[:2]
    view_w, view_h = min(1280, max(960, img_w)), min(720, max(600, img_h))
    state = {
        "zoom": 1.0,
        "cx": img_w / 2.0,
        "cy": img_h / 2.0,
        "mx": img_w / 2.0,
        "my": img_h / 2.0,
        "panning": False,
        "pan_start": (0, 0),
        "pan_center": (img_w / 2.0, img_h / 2.0),
    }

    def clamp_center() -> None:
        half_w = (img_w / state["zoom"]) / 2.0
        half_h = (img_h / state["zoom"]) / 2.0
        state["cx"] = float(np.clip(state["cx"], half_w, img_w - half_w))
        state["cy"] = float(np.clip(state["cy"], half_h, img_h - half_h))

    def view_to_img(vx: int, vy: int) -> tuple[float, float]:
        roi_w, roi_h = img_w / state["zoom"], img_h / state["zoom"]
        x0, y0 = state["cx"] - roi_w / 2.0, state["cy"] - roi_h / 2.0
        return x0 + (vx / view_w) * roi_w, y0 + (vy / view_h) * roi_h

    def img_to_view(ix: float, iy: float) -> tuple[int, int]:
        roi_w, roi_h = img_w / state["zoom"], img_h / state["zoom"]
        x0, y0 = state["cx"] - roi_w / 2.0, state["cy"] - roi_h / 2.0
        return int((ix - x0) / roi_w * view_w), int((iy - y0) / roi_h * view_h)

    def render() -> np.ndarray:
        clamp_center()
        roi_w, roi_h = img_w / state["zoom"], img_h / state["zoom"]
        x0, y0 = int(round(state["cx"] - roi_w / 2.0)), int(round(state["cy"] - roi_h / 2.0))
        x1, y1 = min(img_w, max(x0 + 1, int(round(x0 + roi_w)))), min(img_h, max(y0 + 1, int(round(y0 + roi_h))))
        x0, y0 = max(0, x0), max(0, y0)
        crop = image[y0:y1, x0:x1]
        disp = cv2.resize(crop, (view_w, view_h), interpolation=cv2.INTER_LINEAR)

        for i, (cx, cy) in enumerate(clicks):
            vx, vy = img_to_view(cx, cy)
            if 0 <= vx < view_w and 0 <= vy < view_h:
                cv2.circle(disp, (vx, vy), 6, (0, 0, 255), -1)
                cv2.putText(disp, f"P{i+1}", (vx + 8, vy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Lupa 4x en esquina superior derecha siguiendo el cursor
        mx, my = int(round(state["mx"])), int(round(state["my"]))
        rad, loupe_sz = 24, 180
        lx0, ly0 = max(0, mx - rad), max(0, my - rad)
        lx1, ly1 = min(img_w, mx + rad), min(img_h, my + rad)
        if lx1 > lx0 and ly1 > ly0:
            patch = cv2.resize(image[ly0:ly1, lx0:lx1], (loupe_sz, loupe_sz), interpolation=cv2.INTER_NEAREST)
            mid = loupe_sz // 2
            cv2.line(patch, (mid - 14, mid), (mid + 14, mid), (0, 255, 255), 1)
            cv2.line(patch, (mid, mid - 14), (mid, mid + 14), (0, 255, 255), 1)
            cv2.rectangle(patch, (0, 0), (loupe_sz - 1, loupe_sz - 1), (0, 255, 255), 2)
            disp[40:40 + loupe_sz, view_w - loupe_sz - 10:view_w - 10] = patch

        if len(clicks) < 4:
            msg = f"Click {labels[len(clicks)]} | Zoom {state['zoom']:.1f}x (Rueda/+/-, ClicDer mover, Z deshacer)"
            cv2.rectangle(disp, (0, 0), (view_w, 34), (0, 0, 0), -1)
            cv2.putText(disp, msg, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 2, cv2.LINE_AA)
        return disp

    def on_mouse(event, x, y, flags, _param):
        ix, iy = view_to_img(x, y)
        state["mx"], state["my"] = ix, iy
        if event == cv2.EVENT_MOUSEWHEEL:
            factor = 1.35 if flags > 0 else (1.0 / 1.35)
            new_zoom = float(np.clip(state["zoom"] * factor, 1.0, 8.0))
            state["cx"] = ix - (ix - state["cx"]) * (state["zoom"] / new_zoom)
            state["cy"] = iy - (iy - state["cy"]) * (state["zoom"] / new_zoom)
            state["zoom"] = new_zoom
        elif event == cv2.EVENT_RBUTTONDOWN:
            state["panning"] = True
            state["pan_start"] = (x, y)
            state["pan_center"] = (state["cx"], state["cy"])
        elif event == cv2.EVENT_RBUTTONUP:
            state["panning"] = False
        elif event == cv2.EVENT_MOUSEMOVE and state["panning"]:
            dx = (x - state["pan_start"][0]) * (img_w / state["zoom"]) / view_w
            dy = (y - state["pan_start"][1]) * (img_h / state["zoom"]) / view_h
            state["cx"] = state["pan_center"][0] - dx
            state["cy"] = state["pan_center"][1] - dy
        elif event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append([float(ix), float(iy)])
        cv2.imshow(win, render())

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, view_w, view_h)
    cv2.imshow(win, render())
    cv2.setMouseCallback(win, on_mouse)
    while len(clicks) < 4:
        key = cv2.waitKey(30) & 0xFF
        if key == 27:
            cv2.destroyAllWindows()
            raise RuntimeError("Calibracion cancelada por el usuario.")
        elif key in (ord("+"), ord("=")):
            state["zoom"] = min(8.0, state["zoom"] * 1.35)
            cv2.imshow(win, render())
        elif key in (ord("-"), ord("_")):
            state["zoom"] = max(1.0, state["zoom"] / 1.35)
            cv2.imshow(win, render())
        elif key in (ord("r"), ord("R")):
            state["zoom"], state["cx"], state["cy"] = 1.0, img_w / 2.0, img_h / 2.0
            cv2.imshow(win, render())
        elif key in (ord("z"), ord("Z"), 8) and clicks:
            clicks.pop()
            cv2.imshow(win, render())
    cv2.destroyAllWindows()

    H = compute_homography(np.array(clicks), mat_pts)
    data = {"H_px_to_mat": H.tolist(), "img_pts": clicks, "mat_pts_mm": mat_pts.tolist(), "mat_size_mm": [w, h]}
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
    exclude_target: bool = True,
    roi_mat_mm: tuple[float, float, float, float] | None = None,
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

    k = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)

    # Excluir bordes de la mesa (reglas impresas), zona del robot superpuesto y cuadrado objetivo
    margin_px = int(cfg.get("border_margin_mm", 8.0) * PX_PER_MM)
    if margin_px > 0:
        mask[:margin_px, :] = 0
        mask[-margin_px:, :] = 0
        mask[:, :margin_px] = 0
        mask[:, -margin_px:] = 0

    occ = cfg.get("robot_occlusion_box_mm")
    occ_px = None
    if occ is not None:
        ox1, oy1, ox2, oy2 = [int(v * PX_PER_MM) for v in occ]
        ox1, ox2 = max(0, ox1), min(W, ox2)
        oy1, oy2 = max(0, oy1), min(H_px, oy2)
        mask[oy1:oy2, ox1:ox2] = 0
        occ_px = (ox1, oy1, ox2, oy2)

    tcx, tcy = cfg["target_center_mat_mm"]
    hs = cfg["target_square_mm"] / 2.0 + 4.0
    x1, x2 = max(0, int((tcx - hs) * PX_PER_MM)), min(W, int((tcx + hs) * PX_PER_MM))
    y1, y2 = max(0, int((tcy - hs) * PX_PER_MM)), min(H_px, int((tcy + hs) * PX_PER_MM))
    if exclude_target:
        mask[y1:y2, x1:x2] = 0

    roi_px = None
    if roi_mat_mm is not None:
        rx1, ry1, rx2, ry2 = [int(v * PX_PER_MM) for v in roi_mat_mm]
        rx1, rx2 = max(0, rx1), min(W, rx2)
        ry1, ry2 = max(0, ry1), min(H_px, ry2)
        roi_px = (rx1, ry1, rx2, ry2)

    auto_size = cfg.get("auto_detect_size", True)
    nominal_side = float(cfg.get("nominal_piece_mm", cfg["block_mm"]))
    nominal_area = nominal_side * nominal_side
    min_side = float(cfg.get("min_piece_mm", 12.0)) if auto_size else 0.65 * float(cfg["block_mm"])
    max_side = float(cfg.get("max_piece_mm", 85.0)) if auto_size else 1.45 * float(cfg["block_mm"])
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    dbg = warp.copy()
    cv2.rectangle(dbg, (x1, y1), (x2, y2), (0, 0, 255), 2)
    if occ_px is not None:
        cv2.rectangle(dbg, (occ_px[0], occ_px[1]), (occ_px[2], occ_px[3]), (200, 200, 0), 2)
        cv2.putText(dbg, "ROBOT (excluido)", (occ_px[0] + 10, occ_px[1] + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 0), 2)
    if roi_px is not None:
        cv2.rectangle(dbg, (roi_px[0], roi_px[1]), (roi_px[2], roi_px[3]), (255, 255, 0), 2)
        cv2.putText(dbg, "ROI", (roi_px[0] + 6, roi_px[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)

    for cnt in contours:
        area_mm2 = cv2.contourArea(cnt) / (PX_PER_MM ** 2)
        rect = cv2.minAreaRect(cnt)
        (cx_px, cy_px), (rw_px, rh_px), angle = rect
        rw, rh = rw_px / PX_PER_MM, rh_px / PX_PER_MM
        lo_s, hi_s = min(rw, rh), max(rw, rh)
        if lo_s < min_side:
            continue
        aspect = hi_s / max(lo_s, 1e-6)
        fill_ratio = area_mm2 / max(rw * rh, 1e-6)

        # Detectar si son 2+ piezas parcialmente superpuestas o rotadas entre si
        is_single = (hi_s <= max_side) and (aspect <= 1.35) and (fill_ratio >= 0.78) and (area_mm2 <= 1.38 * nominal_area)
        is_overlapped = (
            cfg.get("detect_overlapped", True)
            and not is_single
            and (0.85 * nominal_area <= area_mm2 <= 4.5 * nominal_area)
            and (hi_s <= 2.6 * max_side)
            and (fill_ratio >= 0.42)
        )
        if not is_single and not is_overlapped:
            continue

        clearance_mm = 0.5 * lo_s
        if is_overlapped:
            # Punto de agarre optimo: centro del circulo inscripto maximo (distanceTransform)
            blob_mask = np.zeros((H_px, W), dtype=np.uint8)
            cv2.drawContours(blob_mask, [cnt], -1, 255, -1)
            dist = cv2.distanceTransform(blob_mask, cv2.DIST_L2, 5)
            _, max_val, _, max_loc = cv2.minMaxLoc(dist)
            cx_px, cy_px = float(max_loc[0]), float(max_loc[1])
            clearance_mm = float(max_val / PX_PER_MM)
            if clearance_mm < 6.0:
                continue

        xm, ym = cx_px / PX_PER_MM, cy_px / PX_PER_MM
        if roi_mat_mm is not None:
            rx1_m, ry1_m, rx2_m, ry2_m = roi_mat_mm
            if not (rx1_m <= xm <= rx2_m and ry1_m <= ym <= ry2_m):
                continue
        xr, yr = mat_to_robot_xy(xm, ym, cfg)
        bx_px, by_px, bw_px, bh_px = cv2.boundingRect(cnt)
        in_target = not (bx_px + bw_px < x1 or bx_px > x2 or by_px + bh_px < y1 or by_px > y2)
        found.append({
            "x_mat_mm": xm, "y_mat_mm": ym, "x_mm": xr, "y_mm": yr,
            "width_mm": float(rw), "height_mm": float(rh),
            "size_mm": float(0.5 * (rw + rh)),
            "angle_deg": float(angle), "area_mm2": float(area_mm2),
            "overlapped": bool(is_overlapped),
            "in_target_zone": bool(in_target),
            "clearance_mm": float(clearance_mm),
        })
        box = np.int32(cv2.boxPoints(rect))
        color = (255, 0, 255) if in_target else ((0, 140, 255) if is_overlapped else (0, 255, 0))
        cv2.drawContours(dbg, [box], 0, color, 2)
        cv2.circle(dbg, (int(cx_px), int(cy_px)), 5, (0, 0, 255) if (is_overlapped or in_target) else (255, 0, 0), -1)

    # Prioridad: 1) piezas solapadas con zona objetivo, 2) superpuestas, 3) resto
    found.sort(key=lambda b: (not b["in_target_zone"], not b["overlapped"], b["x_mat_mm"], b["y_mat_mm"]))
    for i, b in enumerate(found, 1):
        if b["in_target_zone"]:
            tag = f"P{i}: EN OBJETIVO ({b['width_mm']:.0f}x{b['height_mm']:.0f}mm)"
            tcol = (255, 80, 255)
        elif b["overlapped"]:
            tag = f"P{i}: SUPERPUESTA ({b['width_mm']:.0f}x{b['height_mm']:.0f}mm)"
            tcol = (0, 165, 255)
        else:
            tag = f"P{i}: {b['width_mm']:.1f}x{b['height_mm']:.1f}mm"
            tcol = (0, 255, 255)
        cv2.putText(
            dbg, tag,
            (int(b["x_mat_mm"] * PX_PER_MM) - 60, int(b["y_mat_mm"] * PX_PER_MM) - 18),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, tcol, 2, cv2.LINE_AA,
        )
    n_ov = sum(1 for b in found if b["overlapped"])
    n_tgt = sum(1 for b in found if b["in_target_zone"])
    singles = [b["size_mm"] for b in found if not b["overlapped"]]
    avg_sz = float(np.mean(singles)) if singles else (float(np.mean([b["size_mm"] for b in found])) if found else 0.0)
    cv2.rectangle(dbg, (0, 0), (min(W, 900), 36), (0, 0, 0), -1)
    cv2.putText(
        dbg, f"Piezas: {len(found)} (superp: {n_ov}, en objetivo: {n_tgt}) | Lado: {avg_sz:.1f} mm",
        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 255, 0), 2, cv2.LINE_AA,
    )
    if save_debug is not None:
        cv2.imwrite(str(save_debug), dbg)
    return found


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
