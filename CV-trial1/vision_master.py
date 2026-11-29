#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import threading
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

from camera_calibration import (
    CALIB_FILE,
    apply_affine_tuning,
    compute_homography_with_error,
    default_intrinsics,
    load_calibration,
    pixel_to_robot_3d,
)
from trajectory_planner import PINGPONG_RADIUS_MM, BinManager

NODE_TCP_HOST, NODE_TCP_PORT = "127.0.0.1", 5005
NODE_HTTP_URL = "http://127.0.0.1:8765"
WORLD_BOUNDS_MM = (145.0, -300.0, 825.0, -70.0)
BIG_BOX_ROI_MM = (160.0, -295.0, 815.0, -88.0)

HOVER_Z, PLACE_Z, SAFE_SWING_Z, SAFE_SWING_R = 110.0, 35.0, 125.0, 120.0
JAW_OPEN, JAW_CLOSE, CLOSED_LOOP_KP = 75.0, 22.0, 0.35
HOME_LOOK_POSE = (120.0, 120.0, 125.0, 0.0, JAW_OPEN)


class NodeClient:
    def __init__(self):
        self.sock: socket.socket | None = None
        self.state = {"mode": "manual", "status": "idle", "halted": False, "speed": 0.0, "tip": {"x": 120.0, "y": 120.0, "z": 125.0}}

    def send_cmd(self, payload: dict) -> dict:
        if self.sock is None:
            try:
                self.sock = socket.create_connection((NODE_TCP_HOST, NODE_TCP_PORT), timeout=2.0)
                self.sock.settimeout(2.0)
            except OSError:
                return {"ok": False, "error": "node offline"}
        try:
            self.sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
            buf = b""
            while b"\n" not in buf:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise OSError("EOF")
                buf += chunk
            return json.loads(buf.split(b"\n", 1)[0])
        except OSError:
            if self.sock:
                self.sock.close()
            self.sock = None
            return {"ok": False, "error": "tcp lost"}

    def get_state(self) -> dict:
        try:
            with urllib.request.urlopen(f"{NODE_HTTP_URL}/state", timeout=0.4) as r:
                self.state = json.loads(r.read().decode("utf-8"))
        except Exception:
            pass
        return self.state

    def push_frame(self, frame_bgr: np.ndarray):
        ok, jpg = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if not ok:
            return
        req = urllib.request.Request(f"{NODE_HTTP_URL}/frame", data=jpg.tobytes(), method="POST", headers={"Content-Type": "application/octet-stream"})
        try:
            urllib.request.urlopen(req, timeout=0.3).read()
        except Exception:
            pass

    def push_status(self, vision_state: str, vision_sees: str):
        body = json.dumps({"vision_state": vision_state, "vision_sees": vision_sees}).encode("utf-8")
        req = urllib.request.Request(f"{NODE_HTTP_URL}/vision_status", data=body, method="POST", headers={"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req, timeout=0.3).read()
        except Exception:
            pass

    def move_and_wait(self, x: float, y: float, z: float, jaw: float, vision_state: str = "", vision_sees: str = "", timeout_s: float = 12.0) -> bool:
        msg = {"x": round(x, 1), "y": round(y, 1), "z": round(z, 1), "psi": 0.0, "jaw": round(jaw, 1), "vision_state": vision_state, "vision_sees": vision_sees}
        if not self.send_cmd(msg).get("ok"):
            return False
        t0 = time.monotonic()
        time.sleep(0.06)
        while time.monotonic() - t0 < timeout_s:
            st = self.get_state()
            if st.get("halted"):
                return False
            if st.get("status") == "idle":
                return True
            time.sleep(0.06)
        return True


def robot_to_px(H_inv: np.ndarray, x: float, y: float) -> tuple[int, int]:
    out = cv2.perspectiveTransform(np.array([[[x, y]]], dtype=np.float32), H_inv)[0][0]
    return int(round(out[0])), int(round(out[1]))


def map_pixel_to_robot_xyz(u: float, v: float, z_mm: float, K: np.ndarray, D: np.ndarray, H: np.ndarray, T_bc: np.ndarray | None, M_tune: np.ndarray) -> tuple[float, float, float]:
    if T_bc is not None:
        p = pixel_to_robot_3d(u, v, z_mm, K, D, T_bc)
        rx, ry = float(p[0]), float(p[1])
    else:
        out = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)[0][0]
        rx, ry = float(out[0]), float(out[1])
    tx, ty = apply_affine_tuning(rx, ry, M_tune)
    return tx, ty, float(z_mm)


class EndEffectorTracker:
    def __init__(self):
        self.prev_xyz: tuple[float, float, float] | None = None
        self.prev_t: float | None = None
        self.vel_xyz = (0.0, 0.0, 0.0)
        self.speed_mms = 0.0
        self.pos_xyz = (120.0, 120.0, 125.0)

    def update(self, hsv: np.ndarray, fk_tip: dict, K: np.ndarray, D: np.ndarray, H: np.ndarray, T_bc: np.ndarray | None, M_tune: np.ndarray) -> dict:
        mask = cv2.morphologyEx(cv2.inRange(hsv, np.array([92, 110, 80]), np.array([132, 255, 255])), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        now = time.monotonic()
        if cnts:
            c = max(cnts, key=cv2.contourArea)
            if cv2.contourArea(c) > 60:
                M = cv2.moments(c)
                if M["m00"] > 1e-5:
                    u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
                    rx, ry, rz = map_pixel_to_robot_xyz(u, v, float(fk_tip.get("z", 85.0)), K, D, H, T_bc, M_tune)
                    if self.prev_xyz is not None and self.prev_t is not None:
                        dt = max(1e-3, now - self.prev_t)
                        self.vel_xyz = tuple(0.6 * ov + 0.4 * ((nr - pr) / dt) for ov, nr, pr in zip(self.vel_xyz, (rx, ry, rz), self.prev_xyz))
                        self.speed_mms = math.sqrt(sum(v_i * v_i for v_i in self.vel_xyz))
                    self.prev_xyz, self.prev_t, self.pos_xyz = (rx, ry, rz), now, (rx, ry, rz)
                    return {"detected": True, "u": int(u), "v": int(v), "x": round(rx, 1), "y": round(ry, 1), "z": round(rz, 1),
                            "vx": round(self.vel_xyz[0], 1), "vy": round(self.vel_xyz[1], 1), "vz": round(self.vel_xyz[2], 1), "speed": round(self.speed_mms, 1)}
        return {"detected": False, "x": round(self.pos_xyz[0], 1), "y": round(self.pos_xyz[1], 1), "z": round(self.pos_xyz[2], 1), "vx": 0.0, "vy": 0.0, "vz": 0.0, "speed": 0.0}


class SimWorkspaceCamera:
    def __init__(self, H_inv: np.ndarray):
        self.H_inv = H_inv
        self.items = self._reset()
        self.last_t = time.monotonic()

    def _reset(self):
        return [
            {"x": 280.0, "y": -185.0, "kind": "pingpong_good"},
            {"x": 395.0, "y": -210.0, "kind": "tomato_good"},
            {"x": 510.0, "y": -175.0, "kind": "lemon_good"},
            {"x": 625.0, "y": -215.0, "kind": "lemon_bad"},
            {"x": 735.0, "y": -180.0, "kind": "other"},
        ]

    def remove_nearest(self, x: float, y: float):
        self.items = [it for it in self.items if math.hypot(it["x"] - x, it["y"] - y) > 35.0]
        self.last_t = time.monotonic()

    def render(self, fk_tip: dict) -> np.ndarray:
        if not self.items and time.monotonic() - self.last_t > 3.0:
            self.items = self._reset()
        img = np.full((480, 640, 3), (120, 122, 126), dtype=np.uint8)
        bx0, by0, bx1, by1 = BIG_BOX_ROI_MM
        cv2.rectangle(img, robot_to_px(self.H_inv, bx0, by1), robot_to_px(self.H_inv, bx1, by0), (75, 78, 84), -1)
        for it in self.items:
            u, v = robot_to_px(self.H_inv, it["x"], it["y"])
            k = it["kind"]
            if k == "pingpong_good":
                cv2.circle(img, (u, v), 20, (20, 145, 250), -1)
            elif k == "tomato_good":
                cv2.circle(img, (u, v), 22, (30, 30, 225), -1)
            elif k == "lemon_good":
                cv2.circle(img, (u, v), 21, (45, 200, 115), -1)
            elif k == "lemon_bad":
                cv2.circle(img, (u, v), 21, (45, 200, 115), -1)
                cv2.circle(img, (u, v), 7, (10, 10, 10), -1)
            else:
                cv2.rectangle(img, (u - 28, v - 9), (u + 28, v + 9), (170, 70, 180), -1)
        eu, ev = robot_to_px(self.H_inv, float(fk_tip.get("x", 120.0)), float(fk_tip.get("y", 120.0)))
        cv2.circle(img, (eu, ev), 11, (235, 170, 20), -1)
        return img


def detect_objects(hsv: np.ndarray, gray: np.ndarray, K: np.ndarray, D: np.ndarray, H: np.ndarray, T_bc: np.ndarray | None, M_tune: np.ndarray) -> list[dict]:
    H_inv = np.linalg.inv(H)
    bx0, by0, bx1, by1 = BIG_BOX_ROI_MM
    tl, br = robot_to_px(H_inv, bx0, by1), robot_to_px(H_inv, bx1, by0)
    roi_mask = np.zeros_like(gray)
    cv2.rectangle(roi_mask, (max(0, tl[0]), max(0, tl[1])), (min(gray.shape[1], br[0]), min(gray.shape[0], br[1])), 255, -1)

    m_tomato = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, 120, 70]), np.array([8, 255, 255])),
        cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255])),
    )
    m_pingpong = cv2.inRange(hsv, np.array([9, 135, 85]), np.array([24, 255, 255]))
    m_lemon = cv2.inRange(hsv, np.array([26, 85, 65]), np.array([86, 255, 255]))
    m_ee = cv2.inRange(hsv, np.array([92, 110, 80]), np.array([132, 255, 255]))
    m_black_dot = cv2.inRange(gray, 0, 52)

    local_bg = cv2.GaussianBlur(gray, (101, 101), 0)
    m_other_fg = cv2.bitwise_and(cv2.inRange(cv2.absdiff(gray, local_bg), 36, 255), cv2.dilate(cv2.Canny(gray, 55, 140), np.ones((5, 5), np.uint8)))

    m_all = cv2.bitwise_or(cv2.bitwise_or(m_tomato, m_pingpong), cv2.bitwise_or(m_lemon, m_other_fg))
    m_all = cv2.bitwise_and(m_all, roi_mask)
    m_all = cv2.bitwise_and(m_all, cv2.bitwise_not(cv2.dilate(m_ee, np.ones((9, 9), np.uint8))))
    m_all = cv2.morphologyEx(m_all, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m_all = cv2.morphologyEx(m_all, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))

    cnts, _ = cv2.findContours(m_all, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    items: list[dict] = []

    for c in cnts:
        area = cv2.contourArea(c)
        if area < 260 or area > 12000:
            continue
        M = cv2.moments(c)
        if M["m00"] <= 1e-5:
            continue
        u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
        perim = max(1e-3, cv2.arcLength(c, True))
        circularity = 4.0 * math.pi * area / (perim * perim)
        _, _, bw, bh = cv2.boundingRect(c)
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        _, r_px = cv2.minEnclosingCircle(c)

        rx, ry, rz = map_pixel_to_robot_xyz(u, v, PINGPONG_RADIUS_MM, K, D, H, T_bc, M_tune)
        if not (bx0 - 25.0 <= rx <= bx1 + 25.0 and by0 - 25.0 <= ry <= by1 + 25.0):
            continue

        obj_mask = np.zeros_like(gray)
        cv2.drawContours(obj_mask, [c], -1, 255, -1)
        total_px = max(1, cv2.countNonZero(obj_mask))

        r_pingpong = cv2.countNonZero(cv2.bitwise_and(m_pingpong, obj_mask)) / total_px
        r_tomato = cv2.countNonZero(cv2.bitwise_and(m_tomato, obj_mask)) / total_px
        r_lemon = cv2.countNonZero(cv2.bitwise_and(m_lemon, obj_mask)) / total_px

        inner_mask = np.zeros_like(gray)
        cv2.circle(inner_mask, (int(u), int(v)), max(4, int(r_px * 0.72)), 255, -1)
        is_bad = cv2.countNonZero(cv2.bitwise_and(m_black_dot, inner_mask)) >= 8
        q_str = "bad" if is_bad else "good"

        if circularity >= 0.65 and aspect <= 1.55 and r_pingpong >= 0.45:
            target_bin = "fruits_bad" if is_bad else "fruits_good"
            label = f"PingPong ({q_str.upper()})"
        elif circularity >= 0.65 and aspect <= 1.55 and r_tomato >= 0.45:
            target_bin = "fruits_bad" if is_bad else "fruits_good"
            label = f"Tomato ({q_str.upper()})"
        elif circularity >= 0.60 and aspect <= 1.75 and r_lemon >= 0.45:
            target_bin = "veg_bad" if is_bad else "veg_good"
            label = f"Lemon ({q_str.upper()})"
        else:
            q_str, target_bin, label = "n/a", "others", "Other"

        items.append({"u": float(u), "v": float(v), "r_px": float(r_px),
                      "x": round(max(bx0, min(bx1, rx)), 1), "y": round(max(by0, min(by1, ry)), 1), "z": round(rz, 1),
                      "quality": q_str, "bin": target_bin, "label": label})

    items.sort(key=lambda d: d["x"])
    return items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--cam", default="0")
    ap.add_argument("--mode", default="", choices=["", "manual", "sort"])
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--log-csv", default="vision_eval_log.csv")
    args = ap.parse_args()

    node = NodeClient()
    if args.mode:
        try:
            urllib.request.urlopen(urllib.request.Request(f"{NODE_HTTP_URL}/mode", data=json.dumps({"mode": args.mode}).encode(), method="POST", headers={"Content-Type": "application/json"}), timeout=0.5).read()
        except Exception:
            pass

    cal = load_calibration(CALIB_FILE)
    if cal is not None:
        K, D, H, T_bc, M_tune = cal["K"], cal["D"], cal["H"], cal["T_bc"], cal["M_tune"]
    else:
        K, D = default_intrinsics(640, 480)
        x0, y0, x1, y1 = WORLD_BOUNDS_MM
        H, _ = compute_homography_with_error([(18.0, 28.0), (622.0, 28.0), (622.0, 462.0), (18.0, 462.0)], [(x0, y1), (x1, y1), (x1, y0), (x0, y0)])
        T_bc, M_tune = None, np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)

    H_inv = np.linalg.inv(H)
    sim_cam = SimWorkspaceCamera(H_inv) if args.sim else None
    cap = None
    if not args.sim:
        cap = cv2.VideoCapture(int(args.cam) if str(args.cam).isdigit() else args.cam)
        if not cap.isOpened():
            sim_cam = SimWorkspaceCamera(H_inv)

    ee_tracker, bins, busy_lock, busy = EndEffectorTracker(), BinManager(), threading.Lock(), False
    ee_latest = {"detected": False, "x": 120.0, "y": 120.0, "z": 125.0, "vx": 0.0, "vy": 0.0, "speed": 0.0}
    last_frame_t = last_stat_t = 0.0

    eval_file = Path(args.log_csv).open("w", newline="", encoding="utf-8")
    eval_writer = csv.writer(eval_file)
    eval_writer.writerow(["t", "fk_x", "fk_y", "fk_z", "fk_speed", "cam_x", "cam_y", "cam_z", "cam_vx", "cam_vy", "cam_speed", "err_xy_mm"])

    def cl_move(tx: float, ty: float, tz: float, jaw: float, s_txt: str, sees: str) -> bool:
        ok = node.move_and_wait(tx, ty, tz, jaw, s_txt, sees)
        if ok and ee_latest.get("detected"):
            ex, ey = tx - ee_latest["x"], ty - ee_latest["y"]
            if 2.0 < math.hypot(ex, ey) < 40.0:
                node.move_and_wait(tx + CLOSED_LOOP_KP * ex, ty + CLOSED_LOOP_KP * ey, tz, jaw, f"{s_txt} [CL-Trim]", sees)
        return ok

    def execute_sort(item: dict):
        nonlocal busy
        try:
            px, py, pz, bname = item["x"], item["y"], item["z"], item["bin"]
            bx, by, slot = bins.next_slot_xy(bname)
            sees = f"{item['label']} @ ({px:.0f},{py:.0f},{pz:.0f})mm -> {bname.upper()} #{slot}"
            node.move_and_wait(px, SAFE_SWING_R, SAFE_SWING_Z, JAW_OPEN, f"STEP 1 — Rail to X={px:.0f}", sees)
            if py < 0:
                node.move_and_wait(px, -SAFE_SWING_R, SAFE_SWING_Z, JAW_OPEN, "STEP 2 — Swing to Pick Box", sees)
            cl_move(px, py, HOVER_Z, JAW_OPEN, f"STEP 3 — Hover {item['label']}", sees)
            cl_move(px, py, pz, JAW_OPEN, f"STEP 4 — Lower Z={pz:.0f}", sees)
            node.move_and_wait(px, py, pz, JAW_CLOSE, f"STEP 5 — Grip {item['label']}", sees)
            if sim_cam:
                sim_cam.remove_nearest(px, py)
            node.move_and_wait(px, -SAFE_SWING_R if py < 0 else SAFE_SWING_R, SAFE_SWING_Z, JAW_CLOSE, "STEP 6 — Lift & Retract", sees)
            if (py < 0) != (by < 0):
                node.move_and_wait(px, SAFE_SWING_R if by > 0 else -SAFE_SWING_R, SAFE_SWING_Z, JAW_CLOSE, f"STEP 7 — Swing to {bname.upper()}", sees)
            node.move_and_wait(bx, by, HOVER_Z, JAW_CLOSE, f"STEP 8A — Above {bname.upper()} #{slot}", sees)
            node.move_and_wait(bx, by, PLACE_Z, JAW_CLOSE, f"STEP 8B — Lower into #{slot}", sees)
            node.move_and_wait(bx, by, PLACE_Z, JAW_OPEN, f"STEP 9 — Release in #{slot}", sees)
            node.move_and_wait(bx, by, HOVER_Z, JAW_OPEN, "STEP 9B — Clear", sees)
            node.move_and_wait(*HOME_LOOK_POSE, "IDLE — Ready", "Scanning workspace...")
        finally:
            with busy_lock:
                busy = False

    try:
        while True:
            st = node.get_state()
            mode, halted = st.get("mode", "manual"), st.get("halted", False)
            fk_tip = st.get("tip", {"x": 120.0, "y": 120.0, "z": 125.0})

            if sim_cam:
                frame = sim_cam.render(fk_tip)
            else:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.05)
                    continue
                frame = cv2.resize(frame, (640, 480))

            undist = cv2.undistort(frame, K, D)
            denoised = cv2.GaussianBlur(undist, (5, 5), 0)
            hsv, gray = cv2.cvtColor(denoised, cv2.COLOR_BGR2HSV), cv2.cvtColor(denoised, cv2.COLOR_BGR2GRAY)

            ee_cam = ee_tracker.update(hsv, fk_tip, K, D, H, T_bc, M_tune)
            ee_latest = ee_cam
            items = detect_objects(hsv, gray, K, D, H, T_bc, M_tune)

            err_xy = math.hypot(float(fk_tip["x"]) - ee_cam["x"], float(fk_tip["y"]) - ee_cam["y"]) if ee_cam["detected"] else 0.0
            eval_writer.writerow([round(time.time(), 3), fk_tip["x"], fk_tip["y"], fk_tip["z"], float(st.get("speed", 0.0)),
                                  ee_cam["x"], ee_cam["y"], ee_cam["z"], ee_cam["vx"], ee_cam["vy"], ee_cam["speed"], round(err_xy, 2)])

            vis = denoised.copy()
            bx0, by0, bx1, by1 = BIG_BOX_ROI_MM
            tl, br = robot_to_px(H_inv, bx0, by1), robot_to_px(H_inv, bx1, by0)
            cv2.rectangle(vis, tl, br, (56, 189, 248), 2)
            cv2.putText(vis, "MAIN PICK BOX DESK ZONE", (tl[0] + 8, tl[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (56, 189, 248), 2)

            for it in items:
                col = (52, 211, 153) if it["quality"] == "good" else ((244, 63, 94) if it["quality"] == "bad" else (192, 132, 252))
                u, v = int(it["u"]), int(it["v"])
                cv2.circle(vis, (u, v), int(it["r_px"]) + 3, col, 2)
                cv2.putText(vis, f"{it['label']} ({it['x']:.0f},{it['y']:.0f},{it['z']:.0f})", (u - 55, v - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)

            if ee_cam.get("detected"):
                cv2.circle(vis, (ee_cam["u"], ee_cam["v"]), 13, (56, 189, 248), 2)
                cv2.putText(vis, f"EE_CAM ({ee_cam['x']:.0f},{ee_cam['y']:.0f}) V={ee_cam['speed']:.0f}", (ee_cam["u"] + 12, ee_cam["v"] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (56, 189, 248), 1)

            hud = f"MODE:{mode.upper()} | FK:({fk_tip['x']:.0f},{fk_tip['y']:.0f},{fk_tip['z']:.0f}) | CAM:({ee_cam['x']:.0f},{ee_cam['y']:.0f},{ee_cam['z']:.0f}) V={ee_cam['speed']:.0f} Err={err_xy:.1f}mm"
            cv2.rectangle(vis, (0, 0), (640, 22), (15, 23, 42), -1)
            cv2.putText(vis, hud, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (226, 232, 240), 1)

            if items:
                first = items[0]
                sees_txt = f"{len(items)} obj: {first['label']} @ ({first['x']:.0f},{first['y']:.0f},{first['z']:.0f})mm -> {first['bin'].upper()} | EE_CAM: ({ee_cam['x']:.0f},{ee_cam['y']:.0f})mm, {ee_cam['speed']:.0f}mm/s"
                if mode == "sort":
                    with busy_lock:
                        if not busy and not halted:
                            busy = True
                            threading.Thread(target=execute_sort, args=(first,), daemon=True).start()
            else:
                sees_txt = f"Box empty | EE_CAM: ({ee_cam['x']:.0f},{ee_cam['y']:.0f})mm, {ee_cam['speed']:.0f}mm/s"

            now = time.monotonic()
            if now - last_frame_t >= 0.12:
                last_frame_t = now
                node.push_frame(vis)
            if now - last_stat_t >= 0.30 and not busy:
                last_stat_t = now
                node.push_status(st.get("vision_state", f"MODE: {mode.upper()}"), sees_txt)

            if not args.headless:
                cv2.imshow("Team 25 Vision", vis)
                if (cv2.waitKey(30) & 0xFF) == ord("q"):
                    break
            else:
                time.sleep(0.04)
    except KeyboardInterrupt:
        pass
    finally:
        eval_file.close()
        if cap:
            cap.release()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()