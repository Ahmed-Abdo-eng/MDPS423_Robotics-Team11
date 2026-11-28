import time
from Path_plan import plan_pick_place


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
        if jaw_val is not None and jaw_val != last_jaw:
            if jaw_val <= 1.0:
                send_line("GRIPPER:OPEN\n")
            elif jaw_val >= 100.0:
                send_line("GRIPPER:CLOSE\n")
            last_jaw = jaw_val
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
            f"ARM1:{st['th3']:.1f},"
            f"ARM2:{st['th4']:.1f}\n"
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
        out["jaw"] = last_jaw
    return out


def run_batch(jobs: list[dict], start_state: dict, send_line, hz: float = 25.0, gripper_spd: int = 5) -> dict:
    state = dict(start_state)
    for idx, job in enumerate(jobs, start=1):
        print(f"[DASHBOARD] Job {idx}/{len(jobs)}: {job['pick']} -> {job['place']}")
        plan = plan_pick_place(state, job["pick"], job["place"])
        state = stream_plan(plan, send_line, hz=hz, gripper_spd=gripper_spd)
    return state