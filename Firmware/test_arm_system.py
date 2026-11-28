import argparse
import json
import socket
import time

from fwd import fk, pose
from Path_plan import K, PlanError, plan_pick_place

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 5005

DEFAULT_START = {
    "d1": 120.0,
    "th2": 0.0,
    "th3": 60.0,
    "th4": 20.0,
    "th6": 0.0,
    "jaw": None,
}

# 4 items into -Y bins + 1 item into 'others' bin at x = RAIL_D + 200mm = 1035.0mm
JOBS = [
    {"label": "Job 1 (+y -> -y)", "pick": {"x": 200.0, "y": 200.0, "z": 50.0}, "place": {"x": 250.0, "y": -150.0, "z": 100.0}},
    {"label": "Job 2 (+y -> -y)", "pick": {"x": 320.0, "y": 210.0, "z": 50.0}, "place": {"x": 420.0, "y": -150.0, "z": 100.0}},
    {"label": "Job 3 (+y -> -y)", "pick": {"x": 450.0, "y": 190.0, "z": 50.0}, "place": {"x": 580.0, "y": -150.0, "z": 100.0}},
    {"label": "Job 4 (+y -> -y)", "pick": {"x": 600.0, "y": 220.0, "z": 50.0}, "place": {"x": 720.0, "y": -150.0, "z": 100.0}},
    {"label": "Job 5 (others @ x=1035mm)", "pick": {"x": 300.0, "y": 200.0, "z": 50.0}, "place": {"x": 1035.0, "y": 0.0, "z": 100.0}},
]


def np_round(arr):
    return [round(float(x), 1) for x in arr]


def dry_run_plans(jobs: list[dict]) -> None:
    state = dict(DEFAULT_START)
    for job in jobs:
        payload = {"pick": job["pick"], "place": job["place"]}
        try:
            plan = plan_pick_place(state, payload["pick"], payload["place"])
        except PlanError as exc:
            print(f"{job['label']}: PlanError -> {exc}")
            continue

        print(f"{job['label']}: total {plan.T:.2f} s")
        for seg_name, dur in plan.summary():
            print(f"  {seg_name:30s} {dur:5.2f} s")
        end_st, _ = plan.at(plan.T)
        tip_xyz, _ = pose(fk(*(end_st[k] for k in K[:5])))
        print("  final tip:", np_round(tip_xyz), "end state:", {k: round(v, 2) if v is not None else None for k, v in end_st.items()})
        state = end_st


def send_job(sock: socket.socket, payload: dict) -> dict:
    sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
    chunks = []
    while True:
        data = sock.recv(4096)
        if not data:
            raise ConnectionError("Node closed TCP socket unexpectedly.")
        chunks.append(data)
        if b"\n" in data:
            break
    line = b"".join(chunks).split(b"\n", 1)[0].decode("utf-8")
    return json.loads(line)


def stream_to_node(host: str, port: int, jobs: list[dict], pause: float) -> None:
    with socket.create_connection((host, port), timeout=5.0) as sock:
        sock.settimeout(5.0)
        print(f"Connected to {host}:{port}")
        for idx, job in enumerate(jobs, start=1):
            payload = {"pick": job["pick"], "place": job["place"]}
            print(f"[{idx}/{len(jobs)}] {job['label']} -> {payload}")
            reply = send_job(sock, payload)
            print("  Reply:", reply)
            if reply.get("ok"):
                time.sleep(float(reply.get("duration", 1.5)) + pause)
            else:
                time.sleep(0.5)


def main() -> None:
    parser = argparse.ArgumentParser(description="Test Path_plan.py locally or stream jobs to node.")
    parser.add_argument("--dry-run", action="store_true", help="Compute plans locally without connecting to TCP port 5005")
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"Node TCP host (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Node TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--pause", type=float, default=0.35, help="Extra settle delay after each move (seconds)")
    args = parser.parse_args()

    if args.dry_run:
        dry_run_plans(JOBS)
    else:
        stream_to_node(args.host, args.port, JOBS, args.pause)


if __name__ == "__main__":
    main()