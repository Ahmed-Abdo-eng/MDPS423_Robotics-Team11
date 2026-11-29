#!/usr/bin/env python3
from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path

import cv2
import numpy as np


CALIB_FILE = Path(__file__).with_name("camera_calib.json")


def default_intrinsics(width: int = 640, height: int = 480) -> tuple[np.ndarray, np.ndarray]:
    fx = float(width) * 1.15
    fy = float(width) * 1.15
    cx = float(width) / 2.0
    cy = float(height) / 2.0
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros((5,), dtype=np.float64)
    return K, D


def calibrate_intrinsics_from_images(
    image_glob: str,
    pattern: tuple[int, int] = (9, 6),
    square_size_mm: float = 25.0,
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray, np.ndarray]:
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square_size_mm

    objpoints, imgpoints = [], []
    img_shape = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)

    for fname in sorted(glob.glob(image_glob)):
        img = cv2.imread(fname)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_shape = gray.shape[::-1]
        ret, corners = cv2.findChessboardCorners(gray, pattern, None)
        if ret:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(corners)

    if not objpoints or img_shape is None:
        raise RuntimeError(f"No valid {pattern} checkerboard found in '{image_glob}'")

    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, img_shape, None, None)
    return K, D, float(rms), objpoints[0], imgpoints[0]


def estimate_extrinsics_pnp(
    obj_pts_mm: np.ndarray,
    img_pts_px: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    ok, rvec, tvec = cv2.solvePnP(
        np.asarray(obj_pts_mm, dtype=np.float64),
        np.asarray(img_pts_px, dtype=np.float64),
        K,
        D,
    )
    if not ok:
        raise RuntimeError("cv2.solvePnP failed")
    R_cb, _ = cv2.Rodrigues(rvec)
    T_cb = np.eye(4, dtype=np.float64)
    T_cb[:3, :3] = R_cb
    T_cb[:3, 3] = tvec.ravel()
    T_bc = np.linalg.inv(T_cb)

    proj, _ = cv2.projectPoints(np.asarray(obj_pts_mm, dtype=np.float64), rvec, tvec, K, D)
    err = np.linalg.norm(proj.reshape(-1, 2) - np.asarray(img_pts_px, dtype=np.float64), axis=1)
    rms_px = float(np.sqrt(np.mean(err**2)))
    return T_bc, T_cb, rvec, rms_px


def pixel_to_robot_3d(
    u: float,
    v: float,
    z_world_mm: float,
    K: np.ndarray,
    D: np.ndarray,
    T_bc: np.ndarray,
) -> np.ndarray:
    pts = np.array([[[u, v]]], dtype=np.float64)
    norm = cv2.undistortPoints(pts, K, D)[0][0]
    ray_cam = np.array([norm[0], norm[1], 1.0], dtype=np.float64)

    R_bc = T_bc[:3, :3]
    t_bc = T_bc[:3, 3]
    ray_world = R_bc @ ray_cam

    if abs(ray_world[2]) < 1e-6:
        raise RuntimeError("Camera ray is parallel to table plane")

    s = (z_world_mm - t_bc[2]) / ray_world[2]
    return t_bc + s * ray_world


def compute_homography_with_error(
    img_pts_px: list[tuple[float, float]],
    world_pts_xy_mm: list[tuple[float, float]],
) -> tuple[np.ndarray, float]:
    src = np.asarray(img_pts_px, dtype=np.float64)
    dst = np.asarray(world_pts_xy_mm, dtype=np.float64)
    H, _ = cv2.findHomography(src, dst)
    H_inv = np.linalg.inv(H)

    ones = np.ones((len(dst), 1), dtype=np.float64)
    dst_h = np.hstack([dst, ones])
    reproj = (H_inv @ dst_h.T).T
    reproj_xy = reproj[:, :2] / reproj[:, 2:3]
    rms_px = float(np.sqrt(np.mean(np.sum((reproj_xy - src) ** 2, axis=1))))
    return H, rms_px


def fit_affine_tuning(
    calc_xy_mm: list[tuple[float, float]],
    real_xy_mm: list[tuple[float, float]],
) -> tuple[np.ndarray, float, float]:
    src = np.asarray(calc_xy_mm, dtype=np.float64)
    dst = np.asarray(real_xy_mm, dtype=np.float64)
    A = np.hstack([src, np.ones((len(src), 1), dtype=np.float64)])
    M, _, _, _ = np.linalg.lstsq(A, dst, rcond=None)
    pred = A @ M
    rmse_before = float(np.sqrt(np.mean(np.sum((src - dst) ** 2, axis=1))))
    rmse_after = float(np.sqrt(np.mean(np.sum((pred - dst) ** 2, axis=1))))
    return M.T, rmse_before, rmse_after


def apply_affine_tuning(x_calc: float, y_calc: float, M_tune: np.ndarray) -> tuple[float, float]:
    v = M_tune @ np.array([x_calc, y_calc, 1.0], dtype=np.float64)
    return float(v[0]), float(v[1])


def save_calibration(
    path: Path,
    K: np.ndarray,
    D: np.ndarray,
    H: np.ndarray,
    T_bc: np.ndarray | None = None,
    M_tune: np.ndarray | None = None,
    rms_px: float = 0.0,
):
    data = {
        "K": K.tolist(),
        "D": D.tolist(),
        "H": H.tolist(),
        "T_bc": T_bc.tolist() if T_bc is not None else None,
        "M_tune": M_tune.tolist() if M_tune is not None else np.array([[1, 0, 0], [0, 1, 0]], dtype=float).tolist(),
        "rms_px": float(rms_px),
    }
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def load_calibration(path: Path = CALIB_FILE) -> dict | None:
    if not path.exists():
        return None
    raw = json.loads(path.read_text(encoding="utf-8"))
    return {
        "K": np.array(raw["K"], dtype=np.float64),
        "D": np.array(raw["D"], dtype=np.float64),
        "H": np.array(raw["H"], dtype=np.float64),
        "T_bc": np.array(raw["T_bc"], dtype=np.float64) if raw.get("T_bc") is not None else None,
        "M_tune": np.array(raw.get("M_tune", [[1, 0, 0], [0, 1, 0]]), dtype=np.float64),
        "rms_px": float(raw.get("rms_px", 0.0)),
    }


def interactive_4corner_calibration(cam_src, roi_mm: tuple[float, float, float, float], out_path: Path = CALIB_FILE):
    src = int(cam_src) if str(cam_src).isdigit() else cam_src
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open camera {cam_src}")

    clicks: list[tuple[float, float]] = []

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((float(x), float(y)))

    cv2.namedWindow("Click 4 Corners: TL -> TR -> BR -> BL")
    cv2.setMouseCallback("Click 4 Corners: TL -> TR -> BR -> BL", on_mouse)

    while len(clicks) < 4:
        ok, frame = cap.read()
        if not ok:
            continue
        frame = cv2.resize(frame, (640, 480))
        for idx, (cx, cy) in enumerate(clicks):
            cv2.circle(frame, (int(cx), int(cy)), 6, (52, 211, 153), -1)
            cv2.putText(frame, str(idx + 1), (int(cx) + 8, int(cy) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (52, 211, 153), 2)
        cv2.putText(frame, f"Click corner {len(clicks)+1}/4 (TL, TR, BR, BL) | R=reset", (12, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (56, 189, 248), 2)
        cv2.imshow("Click 4 Corners: TL -> TR -> BR -> BL", frame)
        k = cv2.waitKey(20) & 0xFF
        if k == ord("r"):
            clicks.clear()
        elif k == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    if len(clicks) != 4:
        raise RuntimeError("Calibration cancelled before 4 corners were selected")

    x0, y0, x1, y1 = roi_mm
    world_pts = [(x0, y1), (x1, y1), (x1, y0), (x0, y0)]
    H, rms_px = compute_homography_with_error(clicks, world_pts)
    K, D = default_intrinsics(640, 480)
    obj_3d = np.array([[x, y, 0.0] for x, y in world_pts], dtype=np.float64)
    T_bc, _, _, pnp_rms = estimate_extrinsics_pnp(obj_3d, np.asarray(clicks), K, D)
    save_calibration(out_path, K, D, H, T_bc=(T_bc if pnp_rms < 5.0 else None), rms_px=rms_px)
    print(f"[CALIB] Saved {out_path} | Homography RMS={rms_px:.3f} px | PnP RMS={pnp_rms:.3f} px")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", default="0")
    ap.add_argument("--checkerboard-glob", default="")
    ap.add_argument("--tune-csv", default="")
    args = ap.parse_args()

    if args.checkerboard_glob:
        K, D, rms, objp, imgp = calibrate_intrinsics_from_images(args.checkerboard_glob)
        T_bc, _, _, pnp_rms = estimate_extrinsics_pnp(objp, imgp, K, D)
        H, h_rms = compute_homography_with_error(imgp.reshape(-1, 2).tolist(), objp[:, :2].tolist())
        save_calibration(CALIB_FILE, K, D, H, T_bc=T_bc, rms_px=rms)
        print(f"[CALIB] Intrinsics RMS={rms:.3f} px | PnP RMS={pnp_rms:.3f} px | H RMS={h_rms:.3f} px")
    else:
        interactive_4corner_calibration(args.cam, (160.0, -295.0, 815.0, -88.0))


if __name__ == "__main__":
    main()