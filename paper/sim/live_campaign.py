#!/usr/bin/env python3
"""Drive one live-detector run through the demo dashboard and save what it published.

A clean run drives to the goal without injecting anything. A faulted run injects
the requested controls after 3 s of clean navigation, waits for the supervisor to
latch a fault hold, restores the sensors and waits for the goal.
"""

import argparse
import json
from pathlib import Path
import time
from urllib.error import URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

NOMINAL = {"wheel_speed_scale": 1.0, "imu_yaw_bias_rate": 0.0}
CLEAN_LEAD_S = 3.0      # navigation before injection
DETECT_WINDOW_S = 20.0  # simulation seconds allowed for a fault hold


def request(base, path, body=None):
    req = Request(base + path, data=None if body is None else json.dumps(body).encode(),
                  headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=12) as response:
        return json.load(response)


def run(args):
    faults = {name: value for name, value in
              (("wheel_speed_scale", args.wheel_scale), ("imu_yaw_bias_rate", args.yaw_bias))
              if value != NOMINAL[name]}
    result = dict(case=args.case, seed=args.seed, faults=faults, completed=False,
                  started_t=None, inject_t=None, hold_t=None, restore_t=None,
                  resume_t=None, goal_t=None, end_t=None)
    series, counts = [], dict(truth=0, fused=0, baseline=0, series=0, ml=0, layers=-1)
    deadline = time.monotonic() + args.timeout
    phase, state = "startup", None

    def control(values):
        for name, value in values.items():
            ack = request(args.url, "/control", dict(name=name, value=value))
            if not ack.get("ok"):
                raise RuntimeError(str(ack))

    try:
        while time.monotonic() < deadline:
            try:
                state = request(args.url, "/state?" + urlencode(counts))
            except (URLError, TimeoutError, ConnectionError):
                time.sleep(0.3)
                continue
            series.extend(state["ml_series"])
            counts["ml"] = state["ml_count"]
            counts["series"] = state["series_count"]
            counts["layers"] = state["layers_seq"]
            for name in ("truth", "fused", "baseline"):
                counts[name] = state["trail_count"][name]
            t, mode, flags = state["t"], state["mode"], state["flags"]
            flagged = bool(flags.get("wheels") or flags.get("gyro"))
            if phase == "startup":
                if state["started"]:
                    if not state["detector_hold"]:
                        raise RuntimeError("Detector holds are not enabled")
                    result["started_t"], phase = t, "clean"
            elif phase == "clean":
                if mode == "GOAL":
                    if faults:
                        raise RuntimeError("Goal reached before injection")
                    result["goal_t"], phase, since = t, "settle", t
                elif (faults and t - result["started_t"] >= CLEAN_LEAD_S
                      and mode == "NAVIGATE" and not flagged):
                    control(faults)
                    result["inject_t"], phase = t, "fault"
            elif phase == "fault":
                if mode == "HOLD_FAULT" and flagged:
                    result["hold_t"], phase = t, "held"
                elif mode == "GOAL" or t - result["inject_t"] > DETECT_WINDOW_S:
                    control({name: NOMINAL[name] for name in faults})
                    result["restore_t"] = t
                    if mode == "GOAL":
                        result["goal_t"] = t
                    phase, since = "settle", t
            elif phase == "held" and t - result["hold_t"] >= 2.0:
                control({name: NOMINAL[name] for name in faults})
                result["restore_t"], phase = t, "recovery"
            elif phase == "recovery":
                if mode in ("NAVIGATE", "GOAL") and not flagged:
                    result["resume_t"], phase = t, "arrival"
                elif t - result["restore_t"] > 30:
                    phase, since = "settle", t
            elif phase == "arrival":
                if mode == "GOAL":
                    result["goal_t"], phase, since = t, "settle", t
                elif t - result["resume_t"] > 45:
                    phase, since = "settle", t
            elif phase == "settle" and t - since >= 3.0:
                result["completed"] = True
                break
            time.sleep(0.2)
        else:
            result["failure"] = f"wall deadline in {phase}"
    except Exception as error:  # keep the partial run as evidence
        result["failure"] = f"{phase}: {error}"
    if state is not None:
        result["end_t"] = state["t"]
        result["truth"] = state["truth"]
        try:
            result["events"] = request(args.url, "/events")
        except (URLError, TimeoutError, ConnectionError):
            result["events"] = state["events"]
    result["ml_series"] = series
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, separators=(",", ":")) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k not in ("events", "ml_series")}),
          flush=True)
    return 0 if result["completed"] else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--wheel-scale", type=float, default=1.0)
    parser.add_argument("--yaw-bias", type=float, default=0.0)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--timeout", type=float, default=200)
    parser.add_argument("--output", type=Path, required=True)
    raise SystemExit(run(parser.parse_args()))
