#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

CALIB_FILE = Path(__file__).with_name("camera_calib.json")
WORLD_VIEW_MM = (-20.0, -300.0, 855.0, 300.0)

PLANE_SPECS = {
    0: {"key": "main_box", "title": "MAIN", "w": 751.5, "h": 180.0, "default_xy": (417.5, -195.0)},
    1: {"key": "box_1",    "title": "RF",   "w": 190.0, "h": 180.0, "default_xy": (110.0,  195.0)},
    2: {"key": "box_2",    "title": "YF",   "w": 190.0, "h": 180.0, "default_xy": (315.0,  195.0)},
    3: {"key": "box_3",    "title": "RV",   "w": 190.0, "h": 180.0, "default_xy": (520.0,  195.0)},
    4: {"key": "box_4",    "title": "YV",   "w": 190.0, "h": 180.0, "default_xy": (725.0,  195.0)},
}


def build_default_homography(width: int = 640, height: int = 480) -> tuple[np.ndarray, np.ndarray]:
    x0, y0, x1, y1 = WORLD_VIEW_MM
    src = np.array([[20.0, 78.0], [width - 20.0, 78.0], [width - 20.0, height - 16.0], [20.0, height - 16.0]], dtype=np.float32)
    dst = np.array([[x0, y1], [x1, y1], [x1, y0], [x0, y0]], dtype=np.float32)
    H, _ = cv2.findHomography(src, dst)
    return H, np.linalg.inv(H)


def px_to_robot(H: np.ndarray, u: float, v: float) -> tuple[float, float]:
    out = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)[0][0]
    return float(out[0]), float(out[1])


def robot_to_px(H_inv: np.ndarray, x: float, y: float) -> tuple[int, int]:
    out = cv2.perspectiveTransform(np.array([[[x, y]]], dtype=np.float32), H_inv)[0][0]
    return int(round(out[0])), int(round(out[1]))


def draw_dashed_line(img: np.ndarray, p1: tuple[int, int], p2: tuple[int, int], color: tuple[int, int, int], thickness: int = 2, dash_len: int = 10):
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    if dist < 1:
        return
    steps = max(1, int(dist / dash_len))
    for i in range(0, steps, 2):
        t0, t1 = i / steps, min(1.0, (i + 1) / steps)
        a = (int(p1[0] + (p2[0] - p1[0]) * t0), int(p1[1] + (p2[1] - p1[1]) * t0))
        b = (int(p1[0] + (p2[0] - p1[0]) * t1), int(p1[1] + (p2[1] - p1[1]) * t1))
        cv2.line(img, a, b, color, thickness)


def draw_alignment_filter(frame: np.ndarray, H: np.ndarray, H_inv: np.ndarray, detector: cv2.aruco.ArucoDetector) -> tuple[np.ndarray, bool, np.ndarray, dict]:
    vis = frame.copy()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    detected_planes: dict[int, tuple[float, float]] = {}

    if ids is not None:
        for c, mid_val in zip(corners, np.asarray(ids).reshape(-1)):
            mid = int(mid_val)
            pts = np.asarray(c).reshape(-1, 2)
            u, v = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
            if mid in PLANE_SPECS:
                detected_planes[mid] = (u, v)
                cv2.polylines(vis, [pts.astype(int)], True, (56, 189, 248), 2)

    r0, r1 = robot_to_px(H_inv, 0.0, 0.0), robot_to_px(H_inv, 835.0, 0.0)
    rail_col = (56, 189, 248)
    draw_dashed_line(vis, r0, r1, rail_col, 2, 10)
    for xm in (0.0, 200.0, 400.0, 600.0, 835.0):
        tx, ty = robot_to_px(H_inv, xm, 0.0)
        cv2.line(vis, (tx, ty - 6), (tx, ty + 6), rail_col, 2)
        cv2.putText(vis, f"{xm/10:.0f}cm", (tx - 14, ty - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.34, rail_col, 1)

    for ky in (-95.0, 95.0):
        draw_dashed_line(vis, robot_to_px(H_inv, 0.0, ky), robot_to_px(H_inv, 835.0, ky), (100, 116, 139), 1, 8)

    plane_xy = {}
    for mid, spec in PLANE_SPECS.items():
        if mid in detected_planes:
            rx, ry = px_to_robot(H, *detected_planes[mid])
        else:
            rx, ry = spec["default_xy"]
        plane_xy[mid] = (rx, ry, mid in detected_planes)

    overlaps = set()
    mids = list(PLANE_SPECS.keys())
    for i in range(len(mids)):
        for j in range(i + 1, len(mids)):
            a, b = mids[i], mids[j]
            ax, ay, a_ok = plane_xy[a]
            bx, by, b_ok = plane_xy[b]
            if a_ok and b_ok:
                wa, ha = PLANE_SPECS[a]["w"], PLANE_SPECS[a]["h"]
                wb, hb = PLANE_SPECS[b]["w"], PLANE_SPECS[b]["h"]
                if abs(ax - bx) < (wa + wb) * 0.48 and abs(ay - by) < (ha + hb) * 0.48:
                    overlaps.add(a); overlaps.add(b)

    for mid, spec in PLANE_SPECS.items():
        rx, ry, seen = plane_xy[mid]
        tl = robot_to_px(H_inv, rx - spec["w"] / 2, ry + spec["h"] / 2)
        br = robot_to_px(H_inv, rx + spec["w"] / 2, ry - spec["h"] / 2)
        if mid in overlaps:
            col = (0, 140, 255)
        elif seen:
            col = (52, 211, 153)
        else:
            col = (148, 163, 184)
        cv2.rectangle(vis, tl, br, col, 2 if seen else 1)
        cv2.putText(vis, f"{spec['title']}", (tl[0] + 5, tl[1] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1)
        sub = "OVERLAP!" if mid in overlaps else ("LOCKED" if seen else "[PLACE HERE]")
        cv2.putText(vis, sub, (tl[0] + 5, tl[1] + 32), cv2.FONT_HERSHEY_SIMPLEX, 0.33, col, 1)

    rail_span_px = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
    height_ok = 360.0 <= rail_span_px <= 620.0
    planes_ok = len(detected_planes) == len(PLANE_SPECS)
    good_to_go = planes_ok and height_ok and not overlaps

    cv2.rectangle(vis, (0, 0), (640, 48), (15, 23, 42), -1)
    s1 = f"Boxes (ID 0-4): {len(detected_planes)}/5 | Overlaps: {len(overlaps)}"
    s2 = "Framing: OK" if height_ok else ("Move camera HIGHER (rail too wide)" if rail_span_px > 620 else "Move camera LOWER (rail too small)")
    cv2.putText(vis, s1, (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (226, 232, 240), 1)
    cv2.putText(vis, s2 + " | Keys: [S] Save & Exit  [Q] Quit", (10, 39), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (56, 189, 248), 1)

    if good_to_go:
        cv2.rectangle(vis, (120, 205), (520, 275), (16, 185, 129), -1)
        cv2.rectangle(vis, (120, 205), (520, 275), (255, 255, 255), 3)
        cv2.putText(vis, "GOOD TO GO!", (215, 242), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 3)
        cv2.putText(vis, "Press 'S' to save lock & launch Vision Master", (148, 265), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (236, 253, 245), 1)

    saved_planes = {PLANE_SPECS[m]["key"]: {"x": round(plane_xy[m][0], 1), "y": round(plane_xy[m][1], 1)} for m in PLANE_SPECS}
    return vis, good_to_go, H, {"planes_seen": len(detected_planes), "overlaps": len(overlaps), "height_ok": height_ok, "planes": saved_planes}


def render_sim_alignment_frame(H_inv: np.ndarray) -> np.ndarray:
    img = np.full((480, 640, 3), (135, 138, 142), dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for mid, spec in PLANE_SPECS.items():
        u, v = robot_to_px(H_inv, *spec["default_xy"])
        m = cv2.cvtColor(cv2.aruco.generateImageMarker(aruco_dict, mid, 26), cv2.COLOR_GRAY2BGR)
        x0, y0 = max(2, min(608, u - 13)), max(2, min(448, v - 13))
        cv2.rectangle(img, (x0 - 2, y0 - 2), (x0 + 28, y0 + 28), (255, 255, 255), -1)
        img[y0:y0 + 26, x0:x0 + 26] = m
    return img


def save_calibration(H: np.ndarray, planes: dict | None = None, out_path: Path = CALIB_FILE):
    out_path.write_text(json.dumps({"H": H.tolist(), "planes": planes or {}}, indent=2), encoding="utf-8")
    print(f"[CALIB] Saved alignment lock -> {out_path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", default="http://192.168.1.101:8080/video")
    ap.add_argument("--sim", action="store_true")
    args = ap.parse_args()

    H, H_inv = build_default_homography(640, 480)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    cap = None
    if not args.sim:
        cap = cv2.VideoCapture(int(args.cam) if str(args.cam).isdigit() else args.cam)
        if not cap.isOpened():
            print(f"[CALIB] Could not open camera {args.cam}; falling back to --sim")
            args.sim = True

    print("[CALIB] Align camera height & ID 0-4 markers until 'GOOD TO GO!' appears, then press S.")
    try:
        while True:
            if args.sim:
                frame = render_sim_alignment_frame(H_inv)
            else:
                ok, frame = cap.read()
                if not ok:
                    continue
                frame = cv2.resize(frame, (640, 480))

            vis, good_to_go, H_cur, cal_info = draw_alignment_filter(frame, H, H_inv, detector)
            cv2.imshow("Team 25 Camera & Rail Alignment Filter", vis)
            k = cv2.waitKey(30) & 0xFF
            if k == ord("s"):
                save_calibration(H_cur, cal_info.get("planes"))
                break
            elif k == ord("q"):
                break
    finally:
        if cap:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()