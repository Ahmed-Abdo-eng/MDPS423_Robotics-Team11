import time
from Path_plan import plan_pick_place

# The ESP32 takes SERVO degrees. These must match CAL_DEFAULTS / JOINT_LIMITS in Arm_Dashboard.html:
#   servo = (kinematic - b) / m
CAL = {"ARM1": (-1.0, 180.0), "ARM2": (-1.0, 90.0)}
LIMITS = {"ARM1": (15.0, 150.0), "ARM2": (25.0, 155.0)}


def servo_deg(key: str, kin_deg: float) -> float:
    m, b = CAL[key]
    lo, hi = LIMITS[key]
    return min(hi, max(lo, (kin_deg - b) / m))


def gripper_sweep_seconds(speed: int = 5, tick_ms: int = 20, step_scale: float = 0.4) -> float:
    deg_per_tick = max(0.05, speed * step_scale)
    return (180.0 / deg_per_tick) * (tick_ms / 1000.0)


def stream_plan(
    plan,
    send_line,
    hz: float = 25.0,
    gripper_spd: int = 5,
    extra_settle_s: float = 0.25,
) -> dict:
    dt = 1.0 / hz
    settle_s = gripper_sweep_seconds(gripper_spd) + extra_settle_s
    send_line("DIRECT:1\n")
    last_jaw = None
    t0 = time.perf_counter()

    while True:
        elapsed = time.perf_counter() - t0
        t_eval = min(elapsed, plan.T)
        st, _ = plan.at(t_eval)

        jaw_val = st["jaw"]
        # Only act on the logical state (open / closed), not on every value of the jaw ramp.
        want = None
        if jaw_val is not None:
            if jaw_val <= 1.0:
                want = "OPEN"
            elif jaw_val >= 100.0:
                want = "CLOSE"
        if want is not None and want != last_jaw:
            send_line(f"GRIPPER:{want}\n")
            last_jaw = want
            if settle_s > 0:
                time.sleep(settle_s)
                t0 += settle_s
                elapsed = time.perf_counter() - t0
                t_eval = min(elapsed, plan.T)
                st, _ = plan.at(t_eval)

        rail_cm = st["d1"] / 10.0
        send_line(
            f"RAIL:{rail_cm:.2f},"
            f"BASE:{st['th2']:.1f},"
            f"ARM1:{servo_deg('ARM1', st['th3']):.1f},"
            f"ARM2:{servo_deg('ARM2', st['th4']):.1f}\n"
        )

        if elapsed >= plan.T:
            break

        next_tick = t0 + (int(elapsed / dt) + 1) * dt
        rem = next_tick - time.perf_counter()
        if rem > 0:
            time.sleep(rem)

    final_st, _ = plan.at(plan.T)
    out = dict(final_st)
    if last_jaw is not None:
        out["jaw"] = 0.0 if last_jaw == "OPEN" else 140.0
    return out


def run_batch(jobs: list[dict], start_state: dict, send_line, hz: float = 25.0, gripper_spd: int = 5) -> dict:
    state = dict(start_state)
    for idx, job in enumerate(jobs, start=1):
        print(f"[DASHBOARD] Job {idx}/{len(jobs)}: {job['pick']} -> {job['place']}")
        plan = plan_pick_place(state, job["pick"], job["place"])
        state = stream_plan(plan, send_line, hz=hz, gripper_spd=gripper_spd)
    return state