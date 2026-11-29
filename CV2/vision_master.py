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

NODE_TCP_HOST, NODE_TCP_PORT = "127.0.0.1", 5005
NODE_HTTP_URL = "http://127.0.0.1:8765"

WORLD_VIEW_MM = (-20.0, -300.0, 855.0, 300.0)
CAMERA_HEIGHT_MM = 800.0
PICK_Z_MM = 22.0
PLACE_Z_MM = 32.0
HOVER_Z_MM = 110.0
SAFE_SWING_Z = 125.0
SAFE_SWING_R = 120.0
JAW_OPEN, JAW_CLOSE, CLOSED_LOOP_KP = 75.0, 22.0, 0.35
HOME_LOOK_POSE = (120.0, 120.0, 125.0, JAW_OPEN)

PLANE_SPECS = {
    0: {"key": "main_pick",    "title": "MAIN PICK",    "w": 320.0, "h": 180.0, "color": "#38bdf8", "default_xy": (600.0, -195.0)},
    1: {"key": "ripe_fruit",   "title": "RIPE FRUIT",   "w": 190.0, "h": 180.0, "color": "#f43f5e", "default_xy": (110.0,  195.0)},
    2: {"key": "young_fruit",  "title": "YOUNG FRUIT",  "w": 190.0, "h": 180.0, "color": "#a3e635", "default_xy": (315.0,  195.0)},
    3: {"key": "ripe_veggie",  "title": "RIPE VEGGIE",  "w": 190.0, "h": 180.0, "color": "#facc15", "default_xy": (520.0,  195.0)},
    4: {"key": "young_veggie", "title": "YOUNG VEGGIE", "w": 190.0, "h": 180.0, "color": "#22c55e", "default_xy": (725.0,  195.0)},
    5: {"key": "others",       "title": "OTHERS",       "w": 190.0, "h": 180.0, "color": "#c084fc", "default_xy": (140.0, -195.0)},
}
CALIB_FILE = Path(__file__).with_name("camera_calib.json")
SLOT_OFFSETS_MM = [(-45.0, +42.0), (+45.0, +42.0), (-45.0, -42.0), (+45.0, -42.0)]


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
        ok, jpg = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 76])
        if not ok:
            return
        req = urllib.request.Request(f"{NODE_HTTP_URL}/frame", data=jpg.tobytes(), method="POST", headers={"Content-Type": "application/octet-stream"})
        try:
            urllib.request.urlopen(req, timeout=0.3).read()
        except Exception:
            pass

    def push_status(self, vision_state: str, vision_sees: str, planes: dict):
        body = json.dumps({"vision_state": vision_state, "vision_sees": vision_sees, "planes": planes}).encode("utf-8")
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


def build_view_homography(width: int = 640, height: int = 480) -> tuple[np.ndarray, np.ndarray]:
    x0, y0, x1, y1 = WORLD_VIEW_MM
    src = np.array([[16.0, 26.0], [width - 16.0, 26.0], [width - 16.0, height - 16.0], [16.0, height - 16.0]], dtype=np.float32)
    dst = np.array([[x0, y1], [x1, y1], [x1, y0], [x0, y0]], dtype=np.float32)
    H, _ = cv2.findHomography(src, dst)
    return H, np.linalg.inv(H)


def px_to_robot(H: np.ndarray, u: float, v: float) -> tuple[float, float]:
    out = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)[0][0]
    return float(out[0]), float(out[1])


def robot_to_px(H_inv: np.ndarray, x: float, y: float) -> tuple[int, int]:
    out = cv2.perspectiveTransform(np.array([[[x, y]]], dtype=np.float32), H_inv)[0][0]
    return int(round(out[0])), int(round(out[1]))


def clamp_reachable_xy(x: float, y: float) -> tuple[float, float]:
    cx = max(25.0, min(810.0, x))
    if abs(y) < 95.0:
        cy = 135.0 if y >= 0 else -135.0
    else:
        cy = max(-280.0, min(280.0, y))
    return round(cx, 1), round(cy, 1)


class DynamicPlaneTracker:
    def __init__(self):
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.params)
        self.planes: dict[str, dict] = {}
        self.slot_counts: dict[str, int] = {spec["key"]: 0 for spec in PLANE_SPECS.values()}
        for mid, spec in PLANE_SPECS.items():
            cx, cy = spec["default_xy"]
            self.planes[spec["key"]] = {
                "id": mid,
                "key": spec["key"],
                "title": spec["title"],
                "x": cx,
                "y": cy,
                "w": spec["w"],
                "h": spec["h"],
                "color": spec["color"],
                "seen": False,
            }

    def load_saved_planes(self, saved: dict):
        for k, xy in (saved or {}).items():
            if k in self.planes and "x" in xy and "y" in xy:
                self.planes[k]["x"], self.planes[k]["y"] = float(xy["x"]), float(xy["y"])

    def update_from_frame(self, gray: np.ndarray, H: np.ndarray, freeze_positions: bool = False) -> list[tuple[int, int, int, int]]:
        corners, ids, _ = self.detector.detectMarkers(gray)
        marker_boxes_px: list[tuple[int, int, int, int]] = []
        seen_now = set()
        if ids is not None:
            for c, mid_arr in zip(corners, ids):
                mid = int(mid_arr[0])
                pts = c[0]
                x_min, y_min = int(np.min(pts[:, 0])) - 6, int(np.min(pts[:, 1])) - 6
                x_max, y_max = int(np.max(pts[:, 0])) + 6, int(np.max(pts[:, 1])) + 6
                marker_boxes_px.append((x_min, y_min, x_max, y_max))
                if mid in PLANE_SPECS and not freeze_positions:
                    u, v = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
                    rx, ry = px_to_robot(H, u, v)
                    rx, ry = clamp_reachable_xy(rx, ry)
                    key = PLANE_SPECS[mid]["key"]
                    prev = self.planes[key]
                    if not prev["seen"] or math.hypot(rx - prev["x"], ry - prev["y"]) > 25.0:
                        prev["x"], prev["y"] = round(rx, 1), round(ry, 1)
                    else:
                        prev["x"] = round(0.35 * prev["x"] + 0.65 * rx, 1)
                        prev["y"] = round(0.35 * prev["y"] + 0.65 * ry, 1)
                    prev["seen"] = True
                    seen_now.add(key)
        for k, p in self.planes.items():
            if k not in seen_now:
                p["seen"] = False
        return marker_boxes_px

    def next_slot_xy(self, plane_key: str) -> tuple[float, float, int]:
        p = self.planes.get(plane_key, self.planes["others"])
        idx = self.slot_counts[p["key"]] % 4
        self.slot_counts[p["key"]] += 1
        dx, dy = SLOT_OFFSETS_MM[idx]
        tx, ty = clamp_reachable_xy(p["x"] + dx, p["y"] + dy)
        return tx, ty, idx + 1


class EndEffectorTracker:
    def __init__(self):
        self.prev_xyz: tuple[float, float, float] | None = None
        self.prev_t: float | None = None
        self.vel_xyz = (0.0, 0.0, 0.0)
        self.speed_mms = 0.0
        self.pos_xyz = (120.0, 120.0, 125.0)

    def update(self, hsv: np.ndarray, fk_tip: dict, H: np.ndarray) -> dict:
        mask = cv2.morphologyEx(cv2.inRange(hsv, np.array([94, 115, 80]), np.array([130, 255, 255])), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        now = time.monotonic()
        if cnts:
            c = max(cnts, key=cv2.contourArea)
            if cv2.contourArea(c) > 55:
                M = cv2.moments(c)
                if M["m00"] > 1e-5:
                    u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
                    rx, ry = px_to_robot(H, u, v)
                    rz = float(fk_tip.get("z", 85.0))
                    if self.prev_xyz is not None and self.prev_t is not None:
                        dt = max(1e-3, now - self.prev_t)
                        self.vel_xyz = tuple(0.6 * ov + 0.4 * ((nr - pr) / dt) for ov, nr, pr in zip(self.vel_xyz, (rx, ry, rz), self.prev_xyz))
                        self.speed_mms = math.sqrt(sum(v_i * v_i for v_i in self.vel_xyz))
                    self.prev_xyz, self.prev_t, self.pos_xyz = (rx, ry, rz), now, (rx, ry, rz)
                    return {"detected": True, "u": int(u), "v": int(v), "x": round(rx, 1), "y": round(ry, 1), "z": round(rz, 1),
                            "vx": round(self.vel_xyz[0], 1), "vy": round(self.vel_xyz[1], 1), "speed": round(self.speed_mms, 1)}
        return {"detected": False, "x": round(self.pos_xyz[0], 1), "y": round(self.pos_xyz[1], 1), "z": round(self.pos_xyz[2], 1), "vx": 0.0, "vy": 0.0, "speed": 0.0}


class SimArUcoCamera:
    def __init__(self, H_inv: np.ndarray, swapped: bool = False):
        self.H_inv = H_inv
        self.swapped = swapped
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.marker_imgs = {mid: cv2.aruco.generateImageMarker(self.aruco_dict, mid, 26) for mid in range(6)}
        self.items = self._spawn_items()
        self.last_t = time.monotonic()

    def layout_centers(self) -> dict[int, tuple[float, float]]:
        if not self.swapped:
            return {mid: spec["default_xy"] for mid, spec in PLANE_SPECS.items()}
        return {
            0: (220.0, -195.0),
            5: (680.0, -195.0),
            1: (725.0,  195.0),
            2: (520.0,  195.0),
            3: (315.0,  195.0),
            4: (110.0,  195.0),
        }

    def _spawn_items(self):
        cx, cy = self.layout_centers()[0]
        return [
            {"dx": -120.0, "dy": -52.0, "kind": "tomato_ripe"},
            {"dx":    0.0, "dy":  56.0, "kind": "banana_ripe"},
            {"dx":   60.0, "dy": -52.0, "kind": "apple_young"},
            {"dx":  120.0, "dy":  52.0, "kind": "lemon_ripe"},
            {"dx": -120.0, "dy":  52.0, "kind": "pepper_young"},
        ]

    def toggle_swap(self):
        self.swapped = not self.swapped
        self.items = self._spawn_items()

    def remove_nearest(self, x: float, y: float):
        cx, cy = self.layout_centers()[0]
        self.items = [it for it in self.items if math.hypot((cx + it["dx"]) - x, (cy + it["dy"]) - y) > 32.0]
        self.last_t = time.monotonic()

    def render(self, fk_tip: dict) -> np.ndarray:
        if not self.items and time.monotonic() - self.last_t > 3.0:
            self.items = self._spawn_items()
        img = np.full((480, 640, 3), (135, 138, 142), dtype=np.uint8)
        centers = self.layout_centers()

        for mid, (cx, cy) in centers.items():
            spec = PLANE_SPECS[mid]
            tl = robot_to_px(self.H_inv, cx - spec["w"] / 2, cy + spec["h"] / 2)
            br = robot_to_px(self.H_inv, cx + spec["w"] / 2, cy - spec["h"] / 2)
            cv2.rectangle(img, tl, br, (82, 86, 94), -1)
            u, v = robot_to_px(self.H_inv, cx, cy)
            m_img = cv2.cvtColor(self.marker_imgs[mid], cv2.COLOR_GRAY2BGR)
            x0, y0 = max(2, u - 13), max(2, v - 13)
            cv2.rectangle(img, (x0 - 3, y0 - 3), (x0 + 29, y0 + 29), (255, 255, 255), -1)
            img[y0:y0 + 26, x0:x0 + 26] = m_img

        mcx, mcy = centers[0]
        for it in self.items:
            u, v = robot_to_px(self.H_inv, mcx + it["dx"], mcy + it["dy"])
            k = it["kind"]
            if k == "tomato_ripe":
                cv2.circle(img, (u, v), 14, (25, 25, 225), -1)
            elif k == "banana_ripe":
                cv2.ellipse(img, (u, v), (24, 8), 20, 0, 360, (25, 215, 245), -1)
            elif k == "apple_young":
                cv2.circle(img, (u, v), 14, (45, 200, 115), -1)
            elif k == "lemon_ripe":
                cv2.ellipse(img, (u, v), (16, 11), 0, 0, 360, (30, 215, 240), -1)
            elif k == "pepper_young":
                cv2.rectangle(img, (u - 13, v - 13), (u + 13, v + 13), (35, 135, 45), -1)

        r0, r1 = robot_to_px(self.H_inv, 0.0, 0.0), robot_to_px(self.H_inv, 835.0, 0.0)
        cv2.line(img, r0, r1, (65, 75, 90), 7)
        eu, ev = robot_to_px(self.H_inv, float(fk_tip.get("x", 120.0)), float(fk_tip.get("y", 120.0)))
        cv2.circle(img, (eu, ev), 10, (235, 170, 20), -1)
        return img


def detect_produce(hsv: np.ndarray, gray: np.ndarray, H: np.ndarray, planes: dict, marker_boxes_px: list[tuple[int, int, int, int]]) -> list[dict]:
    m_red = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, 115, 65]), np.array([11, 255, 255])),
        cv2.inRange(hsv, np.array([168, 115, 65]), np.array([180, 255, 255])),
    )
    m_yellow = cv2.inRange(hsv, np.array([17, 100, 80]), np.array([34, 255, 255]))
    m_green = cv2.inRange(hsv, np.array([35, 65, 45]), np.array([88, 255, 255]))
    m_ee = cv2.inRange(hsv, np.array([94, 115, 80]), np.array([130, 255, 255]))

    local_bg = cv2.GaussianBlur(gray, (91, 91), 0)
    m_other_fg = cv2.bitwise_and(cv2.inRange(cv2.absdiff(gray, local_bg), 38, 255), cv2.dilate(cv2.Canny(gray, 55, 140), np.ones((5, 5), np.uint8)))

    m_all = cv2.bitwise_or(cv2.bitwise_or(m_red, m_yellow), cv2.bitwise_or(m_green, m_other_fg))
    m_all = cv2.bitwise_and(m_all, cv2.bitwise_not(cv2.dilate(m_ee, np.ones((9, 9), np.uint8))))
    for (x0, y0, x1, y1) in marker_boxes_px:
        cv2.rectangle(m_all, (max(0, x0), max(0, y0)), (min(gray.shape[1], x1), min(gray.shape[0], y1)), 0, -1)

    m_all = cv2.morphologyEx(m_all, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m_all = cv2.morphologyEx(m_all, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))

    cnts, _ = cv2.findContours(m_all, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    mp = planes["main_pick"]
    mx0, mx1 = mp["x"] - mp["w"] / 2.0, mp["x"] + mp["w"] / 2.0
    my0, my1 = mp["y"] - mp["h"] / 2.0, mp["y"] + mp["h"] / 2.0

    items: list[dict] = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 150 or area > 11000:
            continue
        M = cv2.moments(c)
        if M["m00"] <= 1e-5:
            continue
        u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
        rx, ry = px_to_robot(H, u, v)
        if not (mx0 - 15.0 <= rx <= mx1 + 15.0 and my0 - 15.0 <= ry <= my1 + 15.0):
            continue

        perim = max(1e-3, cv2.arcLength(c, True))
        circularity = 4.0 * math.pi * area / (perim * perim)
        rect = cv2.minAreaRect(c)
        rw, rh = rect[1]
        aspect = max(rw, rh) / max(1.0, min(rw, rh))
        _, r_px = cv2.minEnclosingCircle(c)

        obj_mask = np.zeros_like(gray)
        cv2.drawContours(obj_mask, [c], -1, 255, -1)
        tot = max(1, cv2.countNonZero(obj_mask))
        r_red = cv2.countNonZero(cv2.bitwise_and(m_red, obj_mask)) / tot
        r_yel = cv2.countNonZero(cv2.bitwise_and(m_yellow, obj_mask)) / tot
        r_grn = cv2.countNonZero(cv2.bitwise_and(m_green, obj_mask)) / tot
        mean_v = float(cv2.mean(hsv[:, :, 2], mask=obj_mask)[0])

        if aspect >= 1.85 and (r_yel >= 0.35 or r_grn >= 0.35):
            if r_yel >= r_grn:
                label, plane_key = "Banana (RIPE)", "ripe_fruit"
            else:
                label, plane_key = "Banana (YOUNG)", "young_fruit"
        elif r_red >= 0.40 and circularity >= 0.58:
            label, plane_key = "Tomato / Apple (RIPE)", "ripe_fruit"
        elif r_yel >= 0.40 and circularity >= 0.55:
            label, plane_key = "Lemon (RIPE)", "ripe_veggie"
        elif r_grn >= 0.40:
            if circularity >= 0.74 and mean_v >= 155.0:
                label, plane_key = "Apple / Tomato (YOUNG)", "young_fruit"
            else:
                label, plane_key = "Bell Pepper / Lemon (YOUNG)", "young_veggie"
        else:
            label, plane_key = "Other Item", "others"

        cx, cy = clamp_reachable_xy(rx, ry)
        items.append({
            "u": float(u), "v": float(v), "r_px": float(r_px),
            "x": cx, "y": cy, "z": PICK_Z_MM,
            "plane": plane_key, "label": label,
        })

    items.sort(key=lambda d: d["x"])
    return items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--swap-layout", action="store_true", help="Swap Main Pick Plane to the left and sorting planes to the right")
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

    saved_planes = {}
    if CALIB_FILE.exists():
        cal_data = json.loads(CALIB_FILE.read_text(encoding="utf-8"))
        H = np.array(cal_data["H"], dtype=np.float32)
        H_inv = np.linalg.inv(H)
        saved_planes = cal_data.get("planes", {})
    else:
        H, H_inv = build_view_homography(640, 480)
    sim_cam = SimArUcoCamera(H_inv, swapped=args.swap_layout) if args.sim else None
    cap = None
    if not args.sim:
        cap = cv2.VideoCapture(int(args.cam) if str(args.cam).isdigit() else args.cam)
        if not cap.isOpened():
            sim_cam = SimArUcoCamera(H_inv, swapped=args.swap_layout)

    plane_tracker = DynamicPlaneTracker()
    plane_tracker.load_saved_planes(saved_planes)
    ee_tracker = EndEffectorTracker()
    busy_lock, busy = threading.Lock(), False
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
                tx2, ty2 = clamp_reachable_xy(tx + CLOSED_LOOP_KP * ex, ty + CLOSED_LOOP_KP * ey)
                node.move_and_wait(tx2, ty2, tz, jaw, f"{s_txt} [CL-Trim]", sees)
        return ok

    def execute_sort(item: dict):
        nonlocal busy
        try:
            px, py, pz, pkey = item["x"], item["y"], item["z"], item["plane"]
            bx, by, slot = plane_tracker.next_slot_xy(pkey)
            ptitle = plane_tracker.planes[pkey]["title"]
            sees = f"{item['label']} @ ({px:.0f},{py:.0f})mm -> {ptitle} [Slot #{slot}]"

            node.move_and_wait(px, SAFE_SWING_R, SAFE_SWING_Z, JAW_OPEN, f"STEP 1 — Rail to X={px:.0f}", sees)
            if py < 0:
                node.move_and_wait(px, -SAFE_SWING_R, SAFE_SWING_Z, JAW_OPEN, "STEP 2 — Swing to Pick Plane", sees)
            cl_move(px, py, HOVER_Z_MM, JAW_OPEN, f"STEP 3 — Hover {item['label']}", sees)
            cl_move(px, py, pz, JAW_OPEN, f"STEP 4 — Lower Z={pz:.0f}", sees)
            node.move_and_wait(px, py, pz, JAW_CLOSE, f"STEP 5 — Grip {item['label']}", sees)
            if sim_cam:
                sim_cam.remove_nearest(px, py)
            node.move_and_wait(px, -SAFE_SWING_R if py < 0 else SAFE_SWING_R, SAFE_SWING_Z, JAW_CLOSE, "STEP 6 — Lift & Retract", sees)
            if (py < 0) != (by < 0):
                node.move_and_wait(px, SAFE_SWING_R if by > 0 else -SAFE_SWING_R, SAFE_SWING_Z, JAW_CLOSE, f"STEP 7 — Swing to {ptitle}", sees)
            node.move_and_wait(bx, by, HOVER_Z_MM, JAW_CLOSE, f"STEP 8A — Above {ptitle} #{slot}", sees)
            node.move_and_wait(bx, by, PLACE_Z_MM, JAW_CLOSE, f"STEP 8B — Place on {ptitle} #{slot}", sees)
            node.move_and_wait(bx, by, PLACE_Z_MM, JAW_OPEN, f"STEP 9 — Release on {ptitle} #{slot}", sees)
            node.move_and_wait(bx, by, HOVER_Z_MM, JAW_OPEN, "STEP 9B — Lift Clear", sees)
            node.move_and_wait(*HOME_LOOK_POSE, "IDLE — Ready", "Scanning ArUco planes...")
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

            denoised = cv2.GaussianBlur(frame, (5, 5), 0)
            hsv, gray = cv2.cvtColor(denoised, cv2.COLOR_BGR2HSV), cv2.cvtColor(denoised, cv2.COLOR_BGR2GRAY)

            marker_boxes = plane_tracker.update_from_frame(gray, H, freeze_positions=(mode == "sort"))
            ee_cam = ee_tracker.update(hsv, fk_tip, H)
            ee_latest = ee_cam
            items = detect_produce(hsv, gray, H, plane_tracker.planes, marker_boxes)

            err_xy = math.hypot(float(fk_tip["x"]) - ee_cam["x"], float(fk_tip["y"]) - ee_cam["y"]) if ee_cam["detected"] else 0.0
            eval_writer.writerow([round(time.time(), 3), fk_tip["x"], fk_tip["y"], fk_tip["z"], float(st.get("speed", 0.0)),
                                  ee_cam["x"], ee_cam["y"], ee_cam["z"], ee_cam["vx"], ee_cam["vy"], ee_cam["speed"], round(err_xy, 2)])

            vis = denoised.copy()

            for it in items:
                u, v = int(it["u"]), int(it["v"])
                cv2.circle(vis, (u, v), int(it["r_px"]) + 3, (52, 211, 153), 2)
                cv2.putText(vis, f"{it['label']} -> {it['plane'].upper()}", (u - 55, v - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (52, 211, 153), 1)

            if ee_cam.get("detected"):
                cv2.circle(vis, (ee_cam["u"], ee_cam["v"]), 12, (56, 189, 248), 2)

            seen_cnt = sum(1 for p in plane_tracker.planes.values() if p["seen"])
            hud = f"V2 ({seen_cnt}/6 planes) | FK:({fk_tip['x']:.0f},{fk_tip['y']:.0f}) | CAM_EE:({ee_cam['x']:.0f},{ee_cam['y']:.0f}) V={ee_cam['speed']:.0f}mm/s"
            cv2.rectangle(vis, (0, 0), (640, 22), (15, 23, 42), -1)
            cv2.putText(vis, hud, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (226, 232, 240), 1)

            if items:
                first = items[0]
                sees_txt = f"{len(items)} item(s): {first['label']} @ ({first['x']:.0f},{first['y']:.0f})mm -> {first['plane'].upper()} | Markers:{seen_cnt}/6"
                if mode == "sort":
                    with busy_lock:
                        if not busy and not halted:
                            busy = True
                            threading.Thread(target=execute_sort, args=(first,), daemon=True).start()
            else:
                sees_txt = f"Main Pick Plane clear | ArUco Markers tracked: {seen_cnt}/6"

            now = time.monotonic()
            if now - last_frame_t >= 0.12:
                last_frame_t = now
                node.push_frame(vis)
            if now - last_stat_t >= 0.25:
                last_stat_t = now
                node.push_status(st.get("vision_state", f"MODE: {mode.upper()}"), sees_txt, plane_tracker.planes)

            if not args.headless:
                cv2.imshow("Team 25 Vision V2 (ArUco Dynamic Planes)", vis)
                k = cv2.waitKey(30) & 0xFF
                if k == ord("q"):
                    break
                elif k == ord("s") and sim_cam:
                    sim_cam.toggle_swap()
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