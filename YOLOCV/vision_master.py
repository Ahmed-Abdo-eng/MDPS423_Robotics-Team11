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

from yolo_produce import detect_produce

NODE_TCP_HOST, NODE_TCP_PORT = "127.0.0.1", 5005
NODE_HTTP_URL = "http://127.0.0.1:8765"
DEFAULT_CAM_URL = "http://192.168.1.101:8080/video"

WORLD_VIEW_MM = (-20.0, -300.0, 855.0, 300.0)
PICK_Z_MM = 22.0
PLACE_Z_MM = 100.0

PLANE_SPECS = {
    0: {"key": "main_box", "title": "MAIN BOX", "w": 320.0, "h": 180.0, "color": "#38bdf8", "default_xy": (600.0, -195.0)},
    1: {"key": "box_1",    "title": "BOX 1",    "w": 190.0, "h": 180.0, "color": "#f43f5e", "default_xy": (110.0,  195.0)},
    2: {"key": "box_2",    "title": "BOX 2",    "w": 190.0, "h": 180.0, "color": "#a3e635", "default_xy": (315.0,  195.0)},
    3: {"key": "box_3",    "title": "BOX 3",    "w": 190.0, "h": 180.0, "color": "#facc15", "default_xy": (520.0,  195.0)},
    4: {"key": "box_4",    "title": "BOX 4",    "w": 190.0, "h": 180.0, "color": "#22c55e", "default_xy": (725.0,  195.0)},
}

BIN_TO_PLANE = {
    "Ripe Fruit":   "box_1",
    "Young Fruit":  "box_2",
    "Ripe Veggie":  "box_3",
    "Young Veggie": "box_4",
}

ITEM_MARKER_MAP = {
    10: {"item": "ITEM 1", "label": "ITEM 1 -> BOX 1", "plane": "box_1"},
    11: {"item": "ITEM 2", "label": "ITEM 2 -> BOX 2", "plane": "box_2"},
    13: {"item": "ITEM 3", "label": "ITEM 3 -> BOX 3", "plane": "box_3"},
    12: {"item": "ITEM 4", "label": "ITEM 4 -> BOX 4", "plane": "box_4"},
}

CALIB_FILE = Path(__file__).with_name("camera_calib.json")
SLOT_OFFSETS_MM = [(-45.0, +42.0), (+45.0, +42.0), (-45.0, -42.0), (+45.0, -42.0)]


def hex_to_bgr(hex_color: str) -> tuple[int, int, int]:
    h = hex_color.lstrip("#")
    return (int(h[4:6], 16), int(h[2:4], 16), int(h[0:2], 16))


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

    def pick_and_place_and_wait(self, pick_xyz: tuple[float, float, float], place_xyz: tuple[float, float, float], vision_state: str = "", vision_sees: str = "", timeout_s: float = 35.0) -> bool:
        px, py, pz = pick_xyz
        bx, by, bz = place_xyz
        msg = {
            "pick": {"x": round(px, 1), "y": round(py, 1), "z": round(pz, 1)},
            "place": {"x": round(bx, 1), "y": round(by, 1), "z": round(bz, 1)},
            "vision_state": vision_state,
            "vision_sees": vision_sees,
        }
        res = self.send_cmd(msg)
        if not res.get("ok"):
            return False
        wait_limit = max(timeout_s, float(res.get("duration", 0.0)) + 8.0)
        t0 = time.monotonic()
        time.sleep(0.08)
        while time.monotonic() - t0 < wait_limit:
            st = self.get_state()
            if st.get("halted"):
                return False
            if not st.get("moving", False) and st.get("status") == "idle":
                return True
            time.sleep(0.08)
        return False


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
        self.slot_counts: dict[str, int] = {k: 0 for k in self.planes}
        self.frame_borders: dict[int, dict] = {}

    def load_saved_planes(self, saved: dict):
        for k, xy in (saved or {}).items():
            if k in self.planes and "x" in xy and "y" in xy:
                self.planes[k]["x"], self.planes[k]["y"] = float(xy["x"]), float(xy["y"])

    def inside_main_box(self, rx: float, ry: float, margin_mm: float = 15.0) -> bool:
        mp = self.planes["main_box"]
        mx0, mx1 = mp["x"] - mp["w"] / 2.0, mp["x"] + mp["w"] / 2.0
        my0, my1 = mp["y"] - mp["h"] / 2.0, mp["y"] + mp["h"] / 2.0
        return (mx0 - margin_mm <= rx <= mx1 + margin_mm) and (my0 - margin_mm <= ry <= my1 + margin_mm)

    def update_from_frame(self, gray: np.ndarray, H: np.ndarray, freeze_positions: bool = False) -> list[dict]:
        corners, ids, _ = self.detector.detectMarkers(gray)
        seen_now = set()
        items: list[dict] = []
        deferred_markers: list[tuple[int, np.ndarray, float, float]] = []

        if ids is not None:
            for c, mid_val in zip(corners, np.asarray(ids).reshape(-1)):
                mid = int(mid_val)
                pts = np.asarray(c).reshape(-1, 2)
                u, v = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
                if mid in PLANE_SPECS:
                    if not freeze_positions:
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
                    seen_now.add(PLANE_SPECS[mid]["key"])
                elif mid in ITEM_MARKER_MAP:
                    deferred_markers.append((mid, pts, u, v))

        for mid, spec in PLANE_SPECS.items():
            if spec["key"] not in seen_now:
                self.planes[spec["key"]]["seen"] = False

        self.frame_borders = {}
        for mid, pts, u, v in deferred_markers:
            rx, ry = px_to_robot(H, u, v)
            meta = ITEM_MARKER_MAP[mid]
            if self.inside_main_box(rx, ry):
                cx, cy = clamp_reachable_xy(rx, ry)
                r_px = max(12.0, float(np.max(np.linalg.norm(pts - np.array([u, v]), axis=1))))
                items.append({
                    "id": mid,
                    "item": meta["item"],
                    "u": u,
                    "v": v,
                    "r_px": r_px,
                    "pts": pts.astype(int),
                    "x": cx,
                    "y": cy,
                    "z": PICK_Z_MM,
                    "plane": meta["plane"],
                    "label": meta["label"],
                })
            else:
                self.frame_borders[mid] = {
                    "id": mid,
                    "name": f"BORDER {meta['item'].split()[-1]}",
                    "u": u,
                    "v": v,
                    "rx": round(rx, 1),
                    "ry": round(ry, 1),
                    "pts": pts.astype(int),
                }

        items.sort(key=lambda d: (int(d["item"].split()[-1]), d["x"]))
        return items

    def next_slot_xy(self, plane_key: str) -> tuple[float, float, int]:
        p = self.planes[plane_key]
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
        self.marker_imgs = {mid: cv2.aruco.generateImageMarker(self.aruco_dict, mid, 26) for mid in (0, 1, 2, 3, 4, 10, 11, 12, 13)}
        self.items = self._spawn_items()
        self.last_t = time.monotonic()

    def layout_centers(self) -> dict[int, tuple[float, float]]:
        if not self.swapped:
            return {mid: spec["default_xy"] for mid, spec in PLANE_SPECS.items()}
        return {
            0: (220.0, -195.0),
            1: (725.0,  195.0),
            2: (520.0,  195.0),
            3: (315.0,  195.0),
            4: (110.0,  195.0),
        }

    def _spawn_items(self):
        return [
            {"dx": -100.0, "dy": -45.0, "id": 10},
            {"dx":  100.0, "dy": -45.0, "id": 11},
            {"dx": -100.0, "dy":  45.0, "id": 13},
            {"dx":  100.0, "dy":  45.0, "id": 12},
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
            m_img = cv2.cvtColor(self.marker_imgs[it["id"]], cv2.COLOR_GRAY2BGR)
            x0, y0 = max(2, u - 13), max(2, v - 13)
            cv2.rectangle(img, (x0 - 4, y0 - 4), (x0 + 30, y0 + 30), (255, 255, 255), -1)
            img[y0:y0 + 26, x0:x0 + 26] = m_img

        r0, r1 = robot_to_px(self.H_inv, 0.0, 0.0), robot_to_px(self.H_inv, 835.0, 0.0)
        cv2.line(img, r0, r1, (65, 75, 90), 7)
        eu, ev = robot_to_px(self.H_inv, float(fk_tip.get("x", 120.0)), float(fk_tip.get("y", 120.0)))
        cv2.circle(img, (eu, ev), 10, (235, 170, 20), -1)
        return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--swap-layout", action="store_true", help="Swap Main Box to the left and sorting boxes to the right")
    ap.add_argument("--cam", default=DEFAULT_CAM_URL)
    ap.add_argument("--mode", default="", choices=["", "manual", "sort"])
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--aruco-only", action="store_true", help="Disable YOLO produce detection and sort ArUco ITEM 1-4 only")
    ap.add_argument("--any-box", action="store_true", help="Allow YOLO picks outside MAIN BOX (for tabletop testing)")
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
            print(f"[VISION] Camera {args.cam} unavailable; falling back to SimArUcoCamera")
            sim_cam = SimArUcoCamera(H_inv, swapped=args.swap_layout)

    plane_tracker = DynamicPlaneTracker()
    plane_tracker.load_saved_planes(saved_planes)
    ee_tracker = EndEffectorTracker()
    busy_lock, busy = threading.Lock(), False
    last_frame_t = last_stat_t = 0.0

    log_path = Path(args.log_csv)
    try:
        eval_file = log_path.open("w", newline="", encoding="utf-8")
    except PermissionError:
        log_path = log_path.with_stem(f"{log_path.stem}_{int(time.time())}")
        print(f"[VISION] {args.log_csv} is locked; logging to {log_path}")
        eval_file = log_path.open("w", newline="", encoding="utf-8")
    eval_writer = csv.writer(eval_file)
    eval_writer.writerow(["t", "fk_x", "fk_y", "fk_z", "fk_speed", "cam_x", "cam_y", "cam_z", "cam_vx", "cam_vy", "cam_speed", "err_xy_mm"])

    def execute_sort(item: dict):
        nonlocal busy
        try:
            px, py, pz, pkey = item["x"], item["y"], item["z"], item["plane"]
            bx, by, slot = plane_tracker.next_slot_xy(pkey)
            ptitle = plane_tracker.planes[pkey]["title"]
            sees = f"{item['label']} @ ({px:.0f},{py:.0f})mm -> {ptitle} [Slot #{slot}]"
            ok = node.pick_and_place_and_wait(
                (px, py, pz),
                (bx, by, PLACE_Z_MM),
                f"PATH PLAN — {item['label']} #{slot}",
                sees,
            )
            if ok and sim_cam:
                sim_cam.remove_nearest(px, py)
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

            aruco_items = plane_tracker.update_from_frame(gray, H, freeze_positions=(mode == "sort"))
            ee_cam = ee_tracker.update(hsv, fk_tip, H)

            err_xy = math.hypot(float(fk_tip["x"]) - ee_cam["x"], float(fk_tip["y"]) - ee_cam["y"]) if ee_cam["detected"] else 0.0
            eval_writer.writerow([round(time.time(), 3), fk_tip["x"], fk_tip["y"], fk_tip["z"], float(st.get("speed", 0.0)),
                                  ee_cam["x"], ee_cam["y"], ee_cam["z"], ee_cam["vx"], ee_cam["vy"], ee_cam["speed"], round(err_xy, 2)])

            vis = frame.copy()

            # Draw only the rectangular borders of the 5 boxes
            for spec in PLANE_SPECS.values():
                p = plane_tracker.planes[spec["key"]]
                tl = robot_to_px(H_inv, p["x"] - p["w"] / 2.0, p["y"] + p["h"] / 2.0)
                br = robot_to_px(H_inv, p["x"] + p["w"] / 2.0, p["y"] - p["h"] / 2.0)
                col = hex_to_bgr(p["color"])
                cv2.rectangle(vis, tl, br, col, 2)
                cv2.putText(vis, p["title"], (tl[0] + 5, max(36, tl[1] + 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)

            yolo_items: list[dict] = []
            outside_dets: list[dict] = []

            if not args.aruco_only and not sim_cam:
                for d in detect_produce(frame, conf=args.conf):
                    u, v = d["center_px"]
                    rx, ry = px_to_robot(H, u, v)
                    x1, y1, x2, y2 = d["bbox"]
                    pts = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.int32)
                    in_pick = args.any_box or plane_tracker.inside_main_box(rx, ry)
                    if in_pick:
                        cx, cy = clamp_reachable_xy(rx, ry)
                        yolo_items.append({
                            "item": d["item"],
                            "u": float(u),
                            "v": float(v),
                            "pts": pts,
                            "x": cx,
                            "y": cy,
                            "z": PICK_Z_MM,
                            "plane": BIN_TO_PLANE.get(d["bin"], "box_4"),
                            "label": f"{d['item']} -> {d['bin']} ({d['conf']:.2f})",
                            "conf": d["conf"],
                        })
                    else:
                        outside_dets.append({"u": u, "v": v, "pts": pts, "label": f"{d['item']} -> {d['bin']} ({d['conf']:.2f})"})

                yolo_items.sort(key=lambda d: (-d["conf"], d["x"]))

            for od in outside_dets:
                cv2.polylines(vis, [od["pts"]], True, (148, 163, 184), 1)
                x1, y1 = int(od["pts"][0][0]), int(od["pts"][0][1])
                cv2.putText(vis, od["label"], (x1, max(36, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (148, 163, 184), 1)

            items = yolo_items if yolo_items else aruco_items

            for it in items:
                u, v = int(it["u"]), int(it["v"])
                cv2.polylines(vis, [it["pts"]], True, (52, 211, 153), 2)
                cv2.circle(vis, (u, v), 4, (52, 211, 153), -1)
                x1, y1 = int(it["pts"][0][0]), int(it["pts"][0][1])
                cv2.putText(vis, it["label"], (max(4, x1), max(36, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (52, 211, 153), 2)

            if ee_cam.get("detected"):
                cv2.circle(vis, (ee_cam["u"], ee_cam["v"]), 12, (56, 189, 248), 2)

            seen_cnt = sum(1 for spec in PLANE_SPECS.values() if plane_tracker.planes[spec["key"]]["seen"])
            border_cnt = len(plane_tracker.frame_borders)
            src_tag = "ArUco" if args.aruco_only or sim_cam else "YOLOv8+ArUco"
            hud = f"V2 {src_tag} ({seen_cnt}/5 boxes, {len(items)} items) | FK:({fk_tip['x']:.0f},{fk_tip['y']:.0f})"
            cv2.rectangle(vis, (0, 0), (640, 22), (15, 23, 42), -1)
            cv2.putText(vis, hud, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (226, 232, 240), 1)

            if items:
                first = items[0]
                sees_txt = f"{len(items)} item(s): {first['label']} @ ({first['x']:.0f},{first['y']:.0f})mm | Boxes:{seen_cnt}/5 | Borders:{border_cnt}/4"
                if mode == "sort":
                    with busy_lock:
                        if not busy and not halted:
                            busy = True
                            threading.Thread(target=execute_sort, args=(first,), daemon=True).start()
            else:
                sees_txt = f"MAIN BOX clear (waiting for produce or ITEM 1-4) | Boxes:{seen_cnt}/5 | Borders:{border_cnt}/4"

            now = time.monotonic()
            if now - last_frame_t >= 0.12:
                last_frame_t = now
                node.push_frame(vis)
            if now - last_stat_t >= 0.25:
                last_stat_t = now
                node.push_status(st.get("vision_state", f"MODE: {mode.upper()}"), sees_txt, plane_tracker.planes)

            if not args.headless:
                cv2.imshow("Team 25 Vision V2 (YOLO Produce -> BOX 1-4)", vis)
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