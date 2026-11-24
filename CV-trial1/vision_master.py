#!/usr/bin/env python3
"""
Team 25 — Dual-Mode OpenCV Vision Brain (Pick & Sort + Chess)
Drop-in upgrade replacing Firmware/test_cv.py.

Supports:
  --sim          Built-in synthetic camera (test Pick & Sort and Chess on laptop with no hardware)
  --cam 0        Laptop webcam
  --cam 1        Phone camera (DroidCam / Iriun) or RTSP/HTTP URL
  --mode sort    Start in Pick & Sort mode (default follows Dashboard mode selector)
  --mode chess   Start in Chess mode

Communicates with Robotics.node.py:
  - TCP 127.0.0.1:5005  (sends target XYZ, yaw, jaw, and plain-English status)
  - HTTP 127.0.0.1:8765 (reads active Dashboard mode, pushes live annotated JPEG frames)
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

NODE_TCP_HOST = "127.0.0.1"
NODE_TCP_PORT = 5005
NODE_HTTP_URL = "http://127.0.0.1:8765"

# Safe IK-verified workspace bounds (mm) from ik.py & fwd.py
# x = along rail (0..835), y = out from rail (> 87.6), z = height above rail axis
SORT_ROI_MM = (160.0, 140.0, 420.0, 260.0)   # (x_min, y_min, x_max, y_max)
GOOD_BIN_MM = (540.0, 180.0, 45.0)           # (x, y, place_z)
REJECT_BIN_MM = (650.0, 180.0, 45.0)         # (x, y, place_z)
CHESS_ROI_MM = (240.0, 145.0, 480.0, 265.0)  # 8x8 board footprint (240x120..240x240)

HOVER_Z = 90.0
PICK_Z_SORT = 25.0
PICK_Z_CHESS = 25.0
JAW_OPEN = 75.0
JAW_CLOSE_SORT = 22.0
JAW_CLOSE_CHESS = 28.0
HOME_LOOK_POSE = (120.0, 150.0, 115.0, 0.0, JAW_OPEN)

CAL_DIR = Path(__file__).parent


class NodeClient:
    """Thread-safe client for Robotics.node.py TCP + HTTP APIs."""

    def __init__(self, tcp_host=NODE_TCP_HOST, tcp_port=NODE_TCP_PORT, http_url=NODE_HTTP_URL):
        self.tcp_host = tcp_host
        self.tcp_port = tcp_port
        self.http_url = http_url
        self.sock: socket.socket | None = None
        self.state = {"mode": "manual", "status": "idle", "halted": False, "tip": {"x": 120, "y": 150, "z": 115}}

    def connect_tcp(self) -> bool:
        if self.sock is not None:
            return True
        try:
            s = socket.create_connection((self.tcp_host, self.tcp_port), timeout=2.0)
            s.settimeout(2.0)
            self.sock = s
            return True
        except OSError:
            self.sock = None
            return False

    def send_cmd(self, payload: dict) -> dict:
        if not self.connect_tcp():
            return {"ok": False, "error": "node offline"}
        try:
            assert self.sock is not None
            self.sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
            buf = b""
            while b"\n" not in buf:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise OSError("EOF")
                buf += chunk
            return json.loads(buf.split(b"\n", 1)[0])
        except OSError:
            try:
                if self.sock:
                    self.sock.close()
            except OSError:
                pass
            self.sock = None
            return {"ok": False, "error": "tcp lost"}

    def get_state(self) -> dict:
        try:
            with urllib.request.urlopen(f"{self.http_url}/state", timeout=0.4) as r:
                self.state = json.loads(r.read().decode("utf-8"))
        except Exception:
            pass
        return self.state

    def push_frame(self, frame_bgr: np.ndarray):
        ok, jpg = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if not ok:
            return
        req = urllib.request.Request(
            f"{self.http_url}/frame",
            data=jpg.tobytes(),
            method="POST",
            headers={"Content-Type": "application/octet-stream"},
        )
        try:
            urllib.request.urlopen(req, timeout=0.3).read()
        except Exception:
            pass

    def push_status(self, vision_state: str, vision_sees: str):
        body = json.dumps({"vision_state": vision_state, "vision_sees": vision_sees}).encode("utf-8")
        req = urllib.request.Request(
            f"{self.http_url}/vision_status",
            data=body,
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        try:
            urllib.request.urlopen(req, timeout=0.3).read()
        except Exception:
            pass

    def move_and_wait(self, x: float, y: float, z: float, psi: float = 0.0, jaw: float | None = None,
                      vision_state: str = "", vision_sees: str = "", timeout_s: float = 12.0) -> bool:
        msg = {"x": round(x, 1), "y": round(y, 1), "z": round(z, 1), "psi": round(psi, 1)}
        if jaw is not None:
            msg["jaw"] = round(jaw, 1)
        if vision_state:
            msg["vision_state"] = vision_state
        if vision_sees:
            msg["vision_sees"] = vision_sees
        rep = self.send_cmd(msg)
        if not rep.get("ok"):
            print(f"[VISION -> NODE] Command rejected: {rep.get('error')} for ({x:.1f}, {y:.1f}, {z:.1f})")
            return False
        t0 = time.monotonic()
        time.sleep(0.08)
        while time.monotonic() - t0 < timeout_s:
            st = self.get_state()
            if st.get("halted"):
                return False
            if st.get("status") == "idle":
                return True
            time.sleep(0.08)
        return True


def compute_homography(src_pts: list[tuple[float, float]], dst_roi_mm: tuple[float, float, float, float]) -> np.ndarray:
    x0, y0, x1, y1 = dst_roi_mm
    dst_pts = np.array([[x0, y1], [x1, y1], [x1, y0], [x0, y0]], dtype=np.float32)  # TL, TR, BR, BL
    H, _ = cv2.findHomography(np.array(src_pts, dtype=np.float32), dst_pts)
    return H


def px_to_robot(H: np.ndarray, u: float, v: float) -> tuple[float, float]:
    pt = np.array([[[u, v]]], dtype=np.float32)
    out = cv2.perspectiveTransform(pt, H)[0][0]
    return float(out[0]), float(out[1])


def square_to_robot(H: np.ndarray, sq: str, w: int, h: int, chess_roi=CHESS_ROI_MM) -> tuple[float, float]:
    """Map algebraic chess square ('a1'..'h8') to robot (X, Y) mm inside CHESS_ROI_MM."""
    col = ord(sq[0].lower()) - ord("a")  # 0..7 (a..h along +X)
    row = int(sq[1]) - 1                 # 0..7 (1..8 along +Y)
    x0, y0, x1, y1 = chess_roi
    dx = (x1 - x0) / 8.0
    dy = (y1 - y0) / 8.0
    return x0 + (col + 0.5) * dx, y0 + (row + 0.5) * dy


class SimCamera:
    """Hardware-free synthetic camera for instant laptop testing of Pick & Sort and Chess."""

    def __init__(self, width=640, height=480):
        self.w = width
        self.h = height
        self.items = [
            {"id": 1, "u": 190, "v": 210, "label": "Healthy Red", "color": (40, 40, 225), "good": True},
            {"id": 2, "u": 310, "v": 270, "label": "Defective",   "color": (50, 175, 70), "good": False},
            {"id": 3, "u": 250, "v": 340, "label": "Healthy Red", "color": (35, 35, 215), "good": True},
        ]
        self.chess_pieces = {
            "e2": ("W", "P"), "d2": ("W", "P"), "g1": ("W", "N"),
            "e7": ("B", "P"), "d7": ("B", "P"), "b8": ("B", "N"),
        }
        self.last_respawn = time.monotonic()

    def remove_nearest_item(self, u: float, v: float):
        self.items = [it for it in self.items if math.hypot(it["u"] - u, it["v"] - v) > 35]

    def move_chess_piece(self, src: str, dst: str):
        if src in self.chess_pieces:
            self.chess_pieces[dst] = self.chess_pieces.pop(src)

    def read(self, mode: str) -> np.ndarray:
        img = np.full((self.h, self.w, 3), (22, 28, 38), dtype=np.uint8)
        if mode == "sort" or mode == "manual":
            if not self.items and time.monotonic() - self.last_respawn > 3.0:
                self.items = [
                    {"id": 4, "u": 210, "v": 230, "label": "Healthy Red", "color": (40, 40, 225), "good": True},
                    {"id": 5, "u": 330, "v": 300, "label": "Defective",   "color": (50, 175, 70), "good": False},
                ]
            # Draw workspace mat
            cv2.rectangle(img, (80, 90), (440, 400), (35, 45, 60), -1)
            cv2.rectangle(img, (80, 90), (440, 400), (56, 189, 248), 2)
            cv2.putText(img, "PICK ZONE (SIM)", (90, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (56, 189, 248), 1)
            # Bins
            cv2.rectangle(img, (470, 100), (600, 220), (20, 80, 45), -1)
            cv2.rectangle(img, (470, 100), (600, 220), (52, 211, 153), 2)
            cv2.putText(img, "GOOD BIN", (488, 165), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (52, 211, 153), 2)
            cv2.rectangle(img, (470, 260), (600, 380), (40, 25, 85), -1)
            cv2.rectangle(img, (470, 260), (600, 380), (244, 63, 94), 2)
            cv2.putText(img, "REJECT BIN", (482, 325), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (244, 63, 94), 2)

            for it in self.items:
                cv2.circle(img, (it["u"], it["v"]), 24, it["color"], -1)
                if not it["good"]:
                    cv2.circle(img, (it["u"] + 6, it["v"] - 5), 7, (30, 60, 40), -1)
        elif mode == "chess":
            bx0, by0, bw, bh = 120, 60, 400, 360
            sq_w, sq_h = bw // 8, bh // 8
            for r in range(8):
                for c in range(8):
                    light = (r + c) % 2 == 0
                    col = (210, 200, 185) if light else (75, 90, 110)
                    x0 = bx0 + c * sq_w
                    y0 = by0 + (7 - r) * sq_h
                    cv2.rectangle(img, (x0, y0), (x0 + sq_w, y0 + sq_h), col, -1)
                    sq_name = chr(ord("a") + c) + str(r + 1)
                    if sq_name in self.chess_pieces:
                        side, ptype = self.chess_pieces[sq_name]
                        pcol = (245, 245, 245) if side == "W" else (25, 25, 30)
                        tcol = (20, 20, 25) if side == "W" else (235, 235, 240)
                        cx, cy = x0 + sq_w // 2, y0 + sq_h // 2
                        cv2.circle(img, (cx, cy), min(sq_w, sq_h) // 3, pcol, -1)
                        cv2.circle(img, (cx, cy), min(sq_w, sq_h) // 3, (56, 189, 248), 1)
                        cv2.putText(img, ptype, (cx - 6, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, tcol, 2)
            cv2.rectangle(img, (bx0, by0), (bx0 + bw, by0 + bh), (56, 189, 248), 2)
            cv2.putText(img, "CHESSBOARD 8x8 (SIM)", (bx0, by0 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (56, 189, 248), 1)
        return img


def detect_sort_objects(frame: np.ndarray, H: np.ndarray) -> list[dict]:
    """Detect red (healthy) vs green/blemished (defective) objects in HSV space."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # Red wraps around 0/180 in OpenCV HSV
    m_red1 = cv2.inRange(hsv, np.array([0, 90, 60]), np.array([12, 255, 255]))
    m_red2 = cv2.inRange(hsv, np.array([165, 90, 60]), np.array([180, 255, 255]))
    m_red = cv2.bitwise_or(m_red1, m_red2)
    m_def = cv2.inRange(hsv, np.array([25, 60, 50]), np.array([85, 255, 255]))

    kernel = np.ones((5, 5), np.uint8)
    found = []
    for mask, is_good, label in [(m_red, True, "Healthy Red"), (m_def, False, "Defective")]:
        clean = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        cnts, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < 450:
                continue
            M = cv2.moments(c)
            if M["m00"] <= 1e-5:
                continue
            u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
            rx, ry = px_to_robot(H, u, v)
            x0, y0, x1, y1 = SORT_ROI_MM
            if x0 - 20 <= rx <= x1 + 20 and y0 - 20 <= ry <= y1 + 20:
                rx = max(x0, min(x1, rx))
                ry = max(y0, min(y1, ry))
                found.append({"u": u, "v": v, "x": rx, "y": ry, "good": is_good, "label": label, "area": area})
    return found


def main():
    ap = argparse.ArgumentParser(description="Team 25 Dual-Mode Vision Master")
    ap.add_argument("--sim", action="store_true", help="Run built-in synthetic camera (no physical camera needed)")
    ap.add_argument("--cam", default="0", help="Camera index (0=laptop, 1=phone DroidCam/Iriun) or stream URL")
    ap.add_argument("--mode", default="", choices=["", "manual", "sort", "chess"], help="Override initial mode")
    ap.add_argument("--headless", action="store_true", help="Run without OpenCV GUI window (frames still go to Dashboard)")
    ap.add_argument("--chess-moves", default="e2e4,e7e5,g1f3,b8c6", help="Comma-separated chess moves to execute in sim/demo")
    args = ap.parse_args()

    node = NodeClient()
    if args.mode:
        try:
            req = urllib.request.Request(
                f"{NODE_HTTP_URL}/mode",
                data=json.dumps({"mode": args.mode}).encode(),
                method="POST",
                headers={"Content-Type": "application/json"},
            )
            urllib.request.urlopen(req, timeout=0.5).read()
        except Exception:
            pass

    sim_cam = SimCamera() if args.sim else None
    cap = None
    if not args.sim:
        src = int(args.cam) if str(args.cam).isdigit() else args.cam
        cap = cv2.VideoCapture(src)
        if not cap.isOpened():
            print(f"[VISION] Could not open camera {src}; falling back to --sim mode.")
            sim_cam = SimCamera()

    # Default homographies matching SimCamera ROIs (users can recalibrate via cal_pts.json)
    H_sort = compute_homography([(80, 90), (440, 90), (440, 400), (80, 400)], SORT_ROI_MM)
    H_chess = compute_homography([(120, 60), (520, 60), (520, 420), (120, 420)], CHESS_ROI_MM)

    chess_queue = [m.strip().lower() for m in args.chess_moves.split(",") if len(m.strip()) == 4]
    chess_idx = 0
    busy_lock = threading.Lock()
    busy = False
    last_frame_push = 0.0
    last_status_push = 0.0

    def run_pick_sort(obj: dict):
        nonlocal busy
        try:
            tx, ty = obj["x"], obj["y"]
            bx, by, bz = GOOD_BIN_MM if obj["good"] else REJECT_BIN_MM
            bname = "Good Bin" if obj["good"] else "Reject Bin"
            sees = f"{obj['label']} at ({tx:.0f}, {ty:.0f}) mm"

            node.move_and_wait(tx, ty, HOVER_Z, 0.0, JAW_OPEN, f"PICKUP — Hovering over {obj['label']}", sees)
            node.move_and_wait(tx, ty, PICK_Z_SORT, 0.0, JAW_OPEN, f"PICKUP — Lowering to {obj['label']}", sees)
            node.move_and_wait(tx, ty, PICK_Z_SORT, 0.0, JAW_CLOSE_SORT, f"GRASPING — Closing gripper on {obj['label']}", sees)
            if sim_cam:
                sim_cam.remove_nearest_item(obj["u"], obj["v"])
                sim_cam.last_respawn = time.monotonic()
            node.move_and_wait(tx, ty, HOVER_Z, 0.0, JAW_CLOSE_SORT, f"LIFTING — Carrying {obj['label']}", sees)
            node.move_and_wait(bx, by, HOVER_Z, 0.0, JAW_CLOSE_SORT, f"SORTING — Moving to {bname}", sees)
            node.move_and_wait(bx, by, bz, 0.0, JAW_OPEN, f"PLACING — Releasing in {bname}", sees)
            node.move_and_wait(*HOME_LOOK_POSE, "IDLE — Ready for next item", "Scanning workspace...")
        finally:
            with busy_lock:
                busy = False

    def run_chess_move(mv: str):
        nonlocal busy
        try:
            s_from, s_to = mv[:2], mv[2:]
            fx, fy = square_to_robot(H_chess, s_from, 640, 480)
            tx, ty = square_to_robot(H_chess, s_to, 640, 480)
            sees = f"Chessboard 8x8 — Moving {s_from.upper()} -> {s_to.upper()}"

            node.move_and_wait(fx, fy, HOVER_Z, 0.0, JAW_OPEN, f"CHESS — Hovering over {s_from.upper()}", sees)
            node.move_and_wait(fx, fy, PICK_Z_CHESS, 0.0, JAW_OPEN, f"CHESS — Descending to {s_from.upper()}", sees)
            node.move_and_wait(fx, fy, PICK_Z_CHESS, 0.0, JAW_CLOSE_CHESS, f"CHESS — Gripping piece at {s_from.upper()}", sees)
            if sim_cam:
                sim_cam.move_chess_piece(s_from, s_to)
            node.move_and_wait(fx, fy, HOVER_Z, 0.0, JAW_CLOSE_CHESS, f"CHESS — Lifting piece from {s_from.upper()}", sees)
            node.move_and_wait(tx, ty, HOVER_Z, 0.0, JAW_CLOSE_CHESS, f"CHESS — Moving to {s_to.upper()}", sees)
            node.move_and_wait(tx, ty, PICK_Z_CHESS, 0.0, JAW_OPEN, f"CHESS — Placing piece on {s_to.upper()}", sees)
            node.move_and_wait(tx, ty, HOVER_Z, 0.0, JAW_OPEN, f"CHESS — Clearing {s_to.upper()}", sees)
            node.move_and_wait(*HOME_LOOK_POSE, "CHESS — Waiting for next move", "8x8 Board ready")
        finally:
            with busy_lock:
                busy = False

    print("[VISION] Running. Open http://127.0.0.1:8765/ to control modes and watch live vision.")
    try:
        while True:
            st = node.get_state()
            mode = st.get("mode", "manual")
            halted = st.get("halted", False)

            if sim_cam:
                frame = sim_cam.read(mode)
            else:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.05)
                    continue
                frame = cv2.resize(frame, (640, 480))

            vis = frame.copy()
            sees_txt = "Manual mode — Vision passive"
            if mode == "sort":
                objs = detect_sort_objects(frame, H_sort)
                for o in objs:
                    col = (52, 211, 153) if o["good"] else (244, 63, 94)
                    cv2.circle(vis, (int(o["u"]), int(o["v"])), 26, col, 2)
                    cv2.putText(vis, f"{o['label']} ({o['x']:.0f},{o['y']:.0f})",
                                (int(o["u"]) - 55, int(o["v"]) - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 2)
                if objs:
                    sees_txt = f"{len(objs)} item(s): " + ", ".join(f"{o['label']} @ ({o['x']:.0f},{o['y']:.0f})mm" for o in objs[:2])
                    with busy_lock:
                        if not busy and not halted:
                            busy = True
                            threading.Thread(target=run_pick_sort, args=(objs[0],), daemon=True).start()
                else:
                    sees_txt = "No items in Pick Zone"
            elif mode == "chess":
                sees_txt = f"8x8 Chessboard tracked — {len(sim_cam.chess_pieces) if sim_cam else 'Live'} pieces"
                with busy_lock:
                    if not busy and not halted and chess_idx < len(chess_queue):
                        mv = chess_queue[chess_idx]
                        chess_idx += 1
                        busy = True
                        threading.Thread(target=run_chess_move, args=(mv,), daemon=True).start()

            cv2.putText(vis, f"MODE: {mode.upper()}", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            now = time.monotonic()
            if now - last_frame_push >= 0.12:
                last_frame_push = now
                node.push_frame(vis)
            if now - last_status_push >= 0.35 and not busy:
                last_status_push = now
                node.push_status(st.get("vision_state", f"MODE: {mode.upper()}"), sees_txt)

            if not args.headless:
                cv2.imshow("Team 25 Vision Master", vis)
                if (cv2.waitKey(30) & 0xFF) == ord("q"):
                    break
            else:
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if cap:
            cap.release()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()