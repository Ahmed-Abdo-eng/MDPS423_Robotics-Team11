import json
import socket
import time

NODE_HOST = "127.0.0.1"
NODE_PORT = 5005

# Match ik.py / Path_plan.py units (mm)
RAIL_LEN_MM = 835.0
BOX_SIZE_MM = 200.0        # 20 cm x 20 cm
RAIL_GAP_MM = 20.0         # 2 cm offset from rail
OTHER_OFFSET_MM = 150.0    # 15 cm past the far end of the rail

# Y center of the 200 mm box on the -Y side (offset 20 mm from rail -> center at -120 mm)
BOX_Y_CENTER = -(RAIL_GAP_MM + BOX_SIZE_MM / 2.0)
DROP_Z_BOX = 90.0          # safe drop height above the -Y boxes (mm)
DROP_Z_OTHER = 90.0        # safe drop height above the others box (mm)

# 2x2 sub-box offsets (in mm) relative to each 200x200 mm box center (box y-center = -120).
# The arm cannot reach closer than R_MIN = 87.6 mm to its yaw axis, and on the -Y side radius = |y|,
# so no drop point may have |y| < 87.6. The inner row sits at y = -90, the outer row at y = -170.
SUBCELL_OFFSETS = [
    (-50.0, -50.0),
    (+50.0, -50.0),
    (-50.0, +30.0),
    (+50.0, +30.0),
]

# Order from far end (near RAIL_LEN_MM) to beginning of rail (near 0):
# 1) fruit bad, 2) fruit good, 3) veggie bad, 4) veggie good
BOX_ORDER = [
    ("fruit", "bad"),
    ("fruit", "good"),
    ("vegetable", "bad"),
    ("vegetable", "good"),
]


def build_box_centers(span_start_mm: float = 60.0, span_end_mm: float = 775.0) -> dict[tuple[str, str], tuple[float, float]]:
    """Evenly spaces the 4 boxes along X from far end (span_end_mm) to beginning (span_start_mm)."""
    n = len(BOX_ORDER)
    xs = [
        span_end_mm - i * (span_end_mm - span_start_mm) / (n - 1)
        for i in range(n)
    ]
    return {key: (round(x, 1), round(BOX_Y_CENTER, 1)) for key, x in zip(BOX_ORDER, xs)}


class SortingNodeClient:
    def __init__(self, host: str = NODE_HOST, port: int = NODE_PORT):
        self.host = host
        self.port = port
        self.box_centers = build_box_centers()
        self.slot_counts: dict[str, int] = {
            f"{t}:{s}": 0 for t, s in BOX_ORDER
        }
        self.slot_counts["other"] = 0

    def get_place_target(self, obj_type: str, status: str | None = None) -> dict[str, float]:
        t = (obj_type or "other").strip().lower()
        s = (status or "").strip().lower()

        if t in ("veggie", "vegetables", "veg"):
            t = "vegetable"
        elif t in ("fruits",):
            t = "fruit"

        key = (t, s)
        if key in self.box_centers:
            cx, cy = self.box_centers[key]
            bucket = f"{t}:{s}"
            idx = self.slot_counts[bucket] % len(SUBCELL_OFFSETS)
            self.slot_counts[bucket] += 1
            dx, dy = SUBCELL_OFFSETS[idx]
            return {
                "x": round(cx + dx, 1),
                "y": round(cy + dy, 1),
                "z": DROP_Z_BOX,
            }

        # Fallback: "others" box at rail end + OTHER_OFFSET_MM, aligned with X axis (y = 0)
        self.slot_counts["other"] += 1
        return {
            "x": round(RAIL_LEN_MM + OTHER_OFFSET_MM, 1),
            "y": 0.0,
            "z": DROP_Z_OTHER,
        }

    def send_sort_job(self, pick: dict[str, float], obj_type: str, status: str | None = None) -> dict:
        place = self.get_place_target(obj_type, status)
        payload = {
            "pick": {
                "x": float(pick["x"]),
                "y": float(pick["y"]),
                "z": float(pick["z"]),
            },
            "place": place,
        }
        raw = (json.dumps(payload) + "\n").encode("utf-8")
        with socket.create_connection((self.host, self.port), timeout=5.0) as sock:
            sock.settimeout(5.0)
            sock.sendall(raw)
            chunks = []
            while True:
                data = sock.recv(4096)
                if not data:
                    break
                chunks.append(data)
                if b"\n" in data:
                    break
        reply_line = b"".join(chunks).split(b"\n", 1)[0].decode("utf-8")
        return {"payload": payload, "reply": json.loads(reply_line)}


if __name__ == "__main__":
    client = SortingNodeClient()
    detections = [
        {"pick": {"x": 220.0, "y": 190.0, "z": 45.0}, "type": "fruit", "status": "bad"},
        {"pick": {"x": 310.0, "y": 210.0, "z": 45.0}, "type": "fruit", "status": "good"},
        {"pick": {"x": 420.0, "y": 180.0, "z": 45.0}, "type": "vegetable", "status": "bad"},
        {"pick": {"x": 540.0, "y": 220.0, "z": 45.0}, "type": "vegetable", "status": "good"},
        {"pick": {"x": 360.0, "y": 200.0, "z": 45.0}, "type": "other", "status": None},
    ]
    for det in detections:
        res = client.send_sort_job(det["pick"], det["type"], det["status"])
        print("Sent:", res["payload"])
        print("Reply:", res["reply"])
        dur = float(res["reply"].get("duration", 1.5))
        if res["reply"].get("ok"):
            time.sleep(dur + 0.3)