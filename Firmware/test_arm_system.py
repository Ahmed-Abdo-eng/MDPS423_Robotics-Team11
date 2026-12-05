"""
Pick-and-place test client for Robotics_node.py.

Live mode:
  1. waits (retries) until Robotics_node.py is accepting jobs on TCP 5005
  2. listens to the node's event stream (http://127.0.0.1:8765/events) in the background
  3. sends one job, then waits until the node reports moving=false before sending the next
     (no fixed sleeps, and no "busy: a move is already running" rejections)

Usage:
  python test_arm_system.py --dry-run          plan locally, nothing is sent
  python test_arm_system.py                    run all jobs
  python test_arm_system.py --only 1           run just job 1 (good for the first live test)
"""
import argparse
import json
import socket
import threading
import time
import urllib.request

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 5005
DEFAULT_EVENTS = "http://127.0.0.1:8765/events"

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


# ---------------------------------------------------------------- dry run (needs fwd.py + Path_plan.py)
def dry_run_plans(jobs: list[dict]) -> None:
    from fwd import fk, pose
    from Path_plan import K, PlanError, plan_pick_place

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


# ---------------------------------------------------------------- pre-flight (limits check)
def preflight(jobs: list[dict], start: dict) -> list[dict]:
    """Plan every job locally (chained from `start`) with the same Path_plan / ik limits the node uses.
    Returns only the jobs that plan, and prints the reason for every job that does not, so nothing that is
    outside the th2/th3/th4/th6, R_MIN, reach or rail keep-out limits is ever sent to the arm."""
    from Path_plan import PlanError, plan_pick_place

    state, ok_jobs = dict(start), []
    for job in jobs:
        try:
            plan = plan_pick_place(state, job["pick"], job["place"])
        except PlanError as exc:
            print(f"  SKIP {job['label']}: {exc}")
            continue
        end_st, _ = plan.at(plan.T)
        state = end_st                  # the next job starts where this one ends
        ok_jobs.append(job)
    print(f"  pre-flight: {len(ok_jobs)}/{len(jobs)} jobs are within limits")
    return ok_jobs


def start_from_snapshot(snap: dict | None) -> dict:
    """Arm pose reported by the node (joints + jaw); falls back to DEFAULT_START."""
    if not snap or "joints" not in snap:
        return dict(DEFAULT_START)
    j = snap["joints"]
    st = {k: float(j[k]) for k in ("d1", "th2", "th3", "th4", "th6")}
    st["jaw"] = (snap.get("gui") or {}).get("G_JAW")
    return st


# ---------------------------------------------------------------- listening to the node
class NodeListener(threading.Thread):
    """Background reader of the node's Server-Sent Events stream; keeps the latest snapshot."""

    def __init__(self, url: str):
        super().__init__(daemon=True)
        self.url = url
        self.latest = None          # last snapshot dict from the node
        self.connected = False
        self._cond = threading.Condition()
        self._halt = False

    def run(self):
        while not self._halt:
            try:
                with urllib.request.urlopen(self.url, timeout=10) as resp:
                    self.connected = True
                    for raw in resp:
                        if self._halt:
                            return
                        line = raw.decode("utf-8", "replace").strip()
                        if not line.startswith("data:"):
                            continue
                        try:
                            snap = json.loads(line[5:].strip())
                        except json.JSONDecodeError:
                            continue
                        with self._cond:
                            self.latest = snap
                            self._cond.notify_all()
            except Exception:
                pass
            self.connected = False
            time.sleep(1.0)         # node not up yet / stream dropped: retry

    def stop(self):
        self._halt = True

    def wait_for(self, predicate, timeout: float):
        """Block until predicate(snapshot) is true. Returns the snapshot, or None on timeout."""
        end = time.monotonic() + timeout
        with self._cond:
            while True:
                if self.latest is not None and predicate(self.latest):
                    return self.latest
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self._cond.wait(min(left, 0.25))


def wait_for_node(host: str, port: int, wait_s: float) -> socket.socket:
    """Retry connecting until Robotics_node.py is accepting jobs."""
    end = time.monotonic() + wait_s
    announced = False
    while True:
        try:
            sock = socket.create_connection((host, port), timeout=5.0)
            sock.settimeout(10.0)
            return sock
        except OSError as exc:
            if time.monotonic() >= end:
                raise SystemExit(f"Gave up waiting for Robotics_node.py on {host}:{port} ({exc}). Start it first.")
            if not announced:
                print(f"Waiting for Robotics_node.py on {host}:{port} ... (start it in another terminal)")
                announced = True
            time.sleep(1.0)


def send_job(sock: socket.socket, payload: dict) -> dict:
    sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
    buf = b""
    while b"\n" not in buf:
        data = sock.recv(4096)
        if not data:
            raise ConnectionError("Node closed the TCP socket unexpectedly.")
        buf += data
    return json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))


def wait_until_idle(listener: NodeListener, expected_s: float, pause: float) -> bool:
    """Wait for the node to report that the move started and then finished."""
    # 1) the move must show up as moving=true (the node publishes at its stream rate)
    started = listener.wait_for(lambda s: s.get("moving") or s.get("halted"), timeout=3.0)
    if started is None:
        print("  (never saw moving=true; relying on the reply duration)")
        time.sleep(expected_s + pause)
        return True
    # 2) wait until it finishes (or the node is E-stopped)
    done = listener.wait_for(lambda s: (not s.get("moving")) or s.get("halted"), timeout=expected_s + 15.0)
    if done is None:
        print("  TIMEOUT waiting for the move to finish")
        return False
    if done.get("halted"):
        print("  node reports E-STOP / halted, stopping the test")
        return False
    time.sleep(pause)
    return True


def run_live(host: str, port: int, events_url: str, jobs: list[dict], pause: float, wait_s: float) -> None:
    listener = NodeListener(events_url)
    listener.start()
    sock = wait_for_node(host, port, wait_s)
    with sock:
        print(f"Connected to {host}:{port}")
        if listener.wait_for(lambda s: True, timeout=5.0) is None:
            print(f"  warning: no event stream at {events_url}; falling back to the reply durations")
        jobs = preflight(jobs, start_from_snapshot(listener.latest))
        if not jobs:
            print("Nothing to run: every job is outside the arm's limits.")
            listener.stop()
            return

        for idx, job in enumerate(jobs, start=1):
            payload = {"pick": job["pick"], "place": job["place"]}
            print(f"[{idx}/{len(jobs)}] {job['label']} -> {payload}")
            reply = send_job(sock, payload)
            print("  Reply:", reply)
            if not reply.get("ok"):
                print("  Rejected by the node, stopping.")
                break
            if not wait_until_idle(listener, float(reply.get("duration", 1.5)), pause):
                break
            snap = listener.latest or {}
            tip = snap.get("tip")
            if tip:
                print(f"  done, tip at x={tip['x']:.1f} y={tip['y']:.1f} z={tip['z']:.1f} mm")
    listener.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Test Path_plan.py locally or stream jobs to Robotics_node.py.")
    parser.add_argument("--dry-run", action="store_true", help="Compute plans locally without connecting to the node")
    parser.add_argument("--only", type=int, default=0, help="Run only job N (1-based), e.g. --only 1")
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"Node TCP host (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Node TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--events", default=DEFAULT_EVENTS, help=f"Node event stream URL (default: {DEFAULT_EVENTS})")
    parser.add_argument("--wait", type=float, default=60.0, help="Seconds to keep waiting for the node to start (default: 60)")
    parser.add_argument("--pause", type=float, default=0.35, help="Extra settle delay after each move (seconds)")
    args = parser.parse_args()

    jobs = JOBS
    if args.only:
        if not 1 <= args.only <= len(JOBS):
            raise SystemExit(f"--only must be between 1 and {len(JOBS)}")
        jobs = [JOBS[args.only - 1]]

    if args.dry_run:
        dry_run_plans(jobs)
    else:
        run_live(args.host, args.port, args.events, jobs, args.pause, args.wait)


if __name__ == "__main__":
    main()