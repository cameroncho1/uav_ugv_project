#!/usr/bin/env python3
"""Build the results figures and tables of the final report from saved result files.

Run from any directory (no ROS needed):

    uv run --no-project --with "matplotlib>=3.8" --with numpy python paper/make_figures.py

Writes paper/figures/*.pdf and paper/tables/*.tex. ``--png DIR`` also writes PNG
previews to DIR.
"""

import argparse
import csv
import json
import statistics
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402

PAPER = Path(__file__).resolve().parent
ROOT = PAPER.parent
DOCS = ROOT / "docs"
LOCALIZATION = DOCS / "cooperative_localization" / "results"
VERIFICATION = DOCS / "project" / "results" / "verification" / "m4" / "paper"
SUPERVISOR = DOCS / "project" / "results" / "supervisor" / "paper"
HAZARD = DOCS / "project" / "results" / "dynamic_obstacles" / "report" / "evidence.json"
ML_DEMO = DOCS / "ml_demo_results.json"
DETECTORS = ROOT / "uav_ugv_project_fault_detection" / "models" / "results"

WIDTH = 6.5  # inches, the draft's text width
BLUE, ORANGE, GREY = "#2563eb", "#f47230", "#969ba5"
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
STATUS = {"PASS": "#0aac23", "FAIL": "#dc3c3d", "INCONCLUSIVE": "#fbb315",
          "NOT_APPLICABLE": "#e7e7e7"}
STATUS_LABEL = {"PASS": "Pass", "FAIL": "Fail", "INCONCLUSIVE": "Inconclusive",
                "NOT_APPLICABLE": "Not applicable"}
REQUIREMENTS = {"R1": "Clearance", "R2": "Goal arrival", "R3": "Guard response",
                "R4": "Command expiry and stop", "R5": "Hazard response",
                "R6": "Localization error", "R7": "Fault detection delay",
                "R8": "Nominal false alarms"}
SEEDS = ("513", "514", "515")
GPS_CASES = (("on", "GPS on"), ("off", "GPS lost at 10 s"), ("startup_off", "No GPS from start"))

plt.rcParams.update({
    "font.family": "sans-serif", "font.size": 8, "axes.titlesize": 8.5,
    "axes.labelsize": 8, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
    "legend.fontsize": 7.5, "legend.frameon": False,
    "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": AXIS, "axes.linewidth": 0.7, "axes.spines.top": False,
    "axes.spines.right": False, "axes.axisbelow": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "pdf.fonttype": 42,
})


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def read_csv(path):
    with open(path, encoding="utf-8-sig", newline="") as handle:
        return list(csv.DictReader(handle))


def save(figure, name, png):
    (PAPER / "figures").mkdir(exist_ok=True)
    figure.savefig(PAPER / "figures" / f"{name}.pdf", bbox_inches="tight",
                   metadata={"CreationDate": None})
    if png:
        figure.savefig(png / f"{name}.png", bbox_inches="tight", dpi=170)
    plt.close(figure)


def localization(folder):
    return {(r["seed"], r["gps"], r["strategy"]): r
            for r in read_csv(LOCALIZATION / folder / "summary.csv")}


# ---------------------------------------------------------------- figures

def figure_localization(png):
    datasets = (("drift", "Drift profile, 91 s route"),
                ("camera/anchors", "Camera observations, PX4 anchor, 31 s route"))
    figure = plt.figure(figsize=(WIDTH, 4.2), layout="constrained")
    for part, (folder, title) in zip(figure.subfigures(2, 1), datasets):
        axes = part.subplots(1, 3, sharey=True)
        part.suptitle(title, fontsize=8.5, fontweight="bold")
        data = localization(folder)
        top = max(float(r["rmse_m"]) for r in data.values())
        for column, (gps, label) in enumerate(GPS_CASES):
            axis = axes[column]
            for offset, strategy, color in ((-0.2, "baseline", GREY), (0.2, "assisted", BLUE)):
                values = [float(data[seed, gps, strategy]["rmse_m"]) for seed in SEEDS]
                bars = axis.bar([i + offset for i in range(3)], values, 0.36, color=color)
                axis.bar_label(bars, fmt="%.2f", padding=1.5, fontsize=6.5, color=INK)
            axis.set_xticks(range(3), SEEDS)
            axis.set_xlabel("Seed", labelpad=1)
            axis.tick_params(axis="x", length=0)
            axis.set_ylim(0, top * 1.16)
            axis.grid(axis="y")
            axis.set_title(label, color=MUTED)
        axes[0].set_ylabel("Position RMSE (m)")
    figure.legend(handles=[Patch(color=GREY, label="Baseline (no UAV)"),
                           Patch(color=BLUE, label="UAV-assisted")],
                  loc="outside upper center", ncols=2)
    save(figure, "f1_localization", png)


def figure_trajectory(png):
    evidence = read_json(HAZARD)
    observation, path = evidence["observations"][0], evidence["paths"][0]
    shape = path["shape"]
    confirmed = observation["confirmed_ns"]
    truth = evidence["truth"]
    before = [(x, y) for t, x, y in truth if t <= confirmed]
    after = [(x, y) for t, x, y in truth if t >= confirmed]

    figure, axis = plt.subplots(figsize=(WIDTH, 2.5), layout="constrained")
    axis.add_patch(Rectangle((shape["x"] - shape["half_x"], shape["y"] - shape["half_y"]),
                             2 * shape["half_x"], 2 * shape["half_y"],
                             facecolor="#d9dbe0", edgecolor=INK, linewidth=0.8))
    axis.annotate("box added", (shape["x"], shape["y"] + shape["half_y"]), (0, 5),
                  textcoords="offset points", ha="center", fontsize=7.5)
    for key, color, style in (("before", GREY, (0, (4, 2))), ("after", ORANGE, (0, (4, 2)))):
        axis.plot(*zip(*path[key]), color=color, linewidth=1.4, linestyle=style)
    axis.plot(*zip(*before), color=INK, linewidth=2)
    axis.plot(*zip(*after), color=BLUE, linewidth=2)
    for point, text, offset in ((before[0], "start", (0, -13)),
                                (before[-1], "box confirmed", (0, 8)),
                                (after[-1], "end", (0, -13))):
        axis.plot(*point, "o", markersize=5, color=INK, markeredgecolor="white")
        axis.annotate(text, point, offset, textcoords="offset points", ha="center", fontsize=7.5)
    axis.set_aspect("equal")
    axis.set_ylim(-1.45, 1.0)
    axis.set_xlabel("map x, east (m)")
    axis.set_ylabel("map y, north (m)")
    axis.grid()
    figure.legend(handles=[
        Line2D([], [], color=INK, linewidth=2, label="Driven before box"),
        Line2D([], [], color=BLUE, linewidth=2, label="Driven after box"),
        Line2D([], [], color=GREY, linestyle="--", label="Planned route before"),
        Line2D([], [], color=ORANGE, linestyle="--", label="First route after")],
        loc="outside upper center", ncols=4)
    save(figure, "f2_trajectory", png)


def detector_results():
    """Every saved UGV score on the 165-fault split as (model, config, domain, metrics)."""
    rows = []
    for path in sorted(DETECTORS.glob("*Weights_ugv_*.json")):
        model, config = path.stem.split("Weights_")
        domain = "frequency" if config.endswith("_freq") else "time"
        result = read_json(path)
        if "test_extra" in result:
            rows.append((model, config.removesuffix("_freq"), domain, result["test_extra"]))
    return rows


def figure_detectors(png):
    rows = detector_results()
    figure, axis = plt.subplots(figsize=(WIDTH, 3.4), layout="constrained")
    points = {}
    for model, config, domain, metrics in rows:
        x, y = 100 * metrics["clean_time_flagged"], metrics["event_recall"]
        points[model, config, domain] = (x, y)
        if (model, config, domain) == ("bilstm", "ugv_paired", "time"):
            style = dict(color=ORANGE, marker="D", markersize=7, zorder=4)
        elif config == "ugv_mv_balanced":
            style = dict(color=BLUE, marker="o", markersize=6.5, zorder=3)
        else:
            style = dict(color=GREY, marker="o", markersize=4.5, zorder=2)
        axis.plot(x, y, linestyle="none", markeredgecolor="white", markeredgewidth=0.8, **style)
    for key, text, place, align in (
            (("vote", "ugv_mv_balanced", "time"), "vote, time", (0.03, 0.855), "left"),
            (("gru", "ugv_mv_balanced", "time"), "GRU, time", (0.13, 1.035), "center"),
            (("bilstm", "ugv_paired", "time"), "running live:\npaired BiLSTM, time",
             (0.2, 0.55), "center"),
            (("rnn", "ugv_mv", "time"), "RNN, multivariate", (8.0, 0.905), "center")):
        axis.annotate(text, points[key], place, ha=align, va="center", fontsize=7.5,
                      arrowprops=dict(arrowstyle="-", color=MUTED, linewidth=0.6, shrinkB=4))
    axis.set_xscale("log")
    ticks = (0.03, 0.1, 0.3, 1, 3, 10)
    axis.set_xticks(ticks, [f"{t:g}%" for t in ticks])
    axis.set_xticks([], minor=True)
    axis.set_xlim(0.022, 18)
    axis.set_ylim(0.3, 1.07)
    axis.set_xlabel("Clean time flagged, log scale (left is better)")
    axis.set_ylabel("Event recall (up is better)")
    axis.grid()
    figure.legend(handles=[
        Line2D([], [], color=BLUE, marker="o", linestyle="none", label="Balanced multivariate round"),
        Line2D([], [], color=ORANGE, marker="D", linestyle="none", label="Detector running live"),
        Line2D([], [], color=GREY, marker="o", linestyle="none", label="Other configurations")],
        loc="outside upper center", ncols=3)
    save(figure, "f3_detectors", png)
    return len(rows)


def figure_live(png):
    demo = read_json(ML_DEMO)
    threshold = demo["configuration"]["threshold"]
    scale = demo["configuration"]["wheel_speed_scale"]
    changes = [a["t"] for a in demo["actions"] if a["name"] == "wheel_speed_scale"]
    onset, removal = changes
    # Observation times recorded by the rehearsal, as quoted in docs/demo_validation.md.
    hold = demo["highlights"]["detector_hold"]["t"]
    resume = demo["highlights"]["navigation_resumes"]["t"]
    window = (18.0, 40.0)

    def series(channel, key, time="t"):
        pairs = sorted((s[time], s[key]) for s in demo["model_series"]
                       if s["channel"] == channel and window[0] <= s[time] <= window[1])
        return list(zip(*pairs))

    figure, (speed, score) = plt.subplots(2, 1, figsize=(WIDTH, 3.7), sharex=True,
                                          layout="constrained")
    for axis in (speed, score):
        axis.axvspan(onset, removal, color="#fde8dc", zorder=0)
        for moment in (hold, resume):
            axis.axvline(moment, color=INK, linewidth=0.8, linestyle=(0, (2, 2)))
        axis.grid(axis="y")
    speed.plot(*series("wheel", "measured", "window_end"), color=BLUE, linewidth=1.6,
               label="Wheel odometry")
    speed.plot(*series("wheel", "reference", "window_end"), color=GREY, linewidth=1.6,
               label="Drive command")
    speed.set_ylabel("Forward speed (m/s)")
    speed.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncols=2)
    speed.set_ylim(-0.2, 1.2)
    score.plot(*series("wheel", "fault_probability"), color=BLUE, linewidth=1.6, marker="o",
               markersize=3, label="Wheel channel")
    score.plot(*series("gyro", "fault_probability"), color=ORANGE, linewidth=1.2,
               label="Gyro channel")
    score.axhline(threshold, color=MUTED, linewidth=0.8, linestyle="--")
    score.annotate(f"threshold {threshold:g}", (window[1], threshold), (-2, 3),
                   textcoords="offset points", ha="right", fontsize=7, color=MUTED)
    score.set_ylim(-0.04, 1.3)
    score.set_yticks([0, 0.5, 1])
    score.set_ylabel("Fault probability")
    score.set_xlabel("Time since goal (s)")
    score.set_xlim(*window)
    score.legend(loc="center right", bbox_to_anchor=(1.0, 0.66))
    speed.annotate(f"+{100 * (scale - 1):.0f}% wheel-speed fault injected",
                   ((onset + removal) / 2, 1.08), ha="center", va="center", fontsize=7,
                   bbox=dict(boxstyle="square,pad=0.2", facecolor="#fde8dc", edgecolor="none"))
    for moment, text in ((hold, f"hold\n+{hold - onset:.1f} s after onset"),
                         (resume, f"resume\n+{resume - removal:.1f} s after removal")):
        score.annotate(text, (moment, 1.17), (4, 0), textcoords="offset points",
                       ha="left", va="center", fontsize=7)
    save(figure, "f4_live_detector", png)
    return hold - onset, resume - removal


def figure_requirements(png):
    rows = {r["requirement"]: r for r in read_csv(VERIFICATION / "claims_by_category.csv")
            if r["category"] == "matrix"}
    names = list(REQUIREMENTS)
    total = {sum(int(rows[n][s]) for s in STATUS) for n in names}
    assert len(total) == 1, total
    total = total.pop()
    figure, axis = plt.subplots(figsize=(WIDTH, 2.8), layout="constrained")
    for y, name in enumerate(names):
        left = 0
        for status, color in STATUS.items():
            count = int(rows[name][status])
            if not count:
                continue
            axis.barh(y, count, 0.62, left=left, color=color, edgecolor="white", linewidth=1.2,
                      hatch="////" if status == "FAIL" else None)
            if count >= 2:
                axis.text(left + count / 2, y, str(count), ha="center", va="center", fontsize=7,
                          color="white" if status == "FAIL" else INK,
                          bbox=dict(boxstyle="square,pad=0.1", facecolor=color, edgecolor="none"))
            else:
                axis.text(left + count + 0.4, y, str(count), ha="left", va="center", fontsize=7)
            left += count
    axis.set_yticks(range(len(names)), [f"{n}  {REQUIREMENTS[n]}" for n in names])
    axis.invert_yaxis()
    axis.tick_params(axis="y", length=0)
    axis.set_xlim(0, total)
    axis.set_xlabel(f"Recordings in the test matrix (n = {total})")
    axis.spines["left"].set_visible(False)
    figure.legend(handles=[Patch(facecolor=c, hatch="////" if s == "FAIL" else None,
                                 edgecolor="white", label=STATUS_LABEL[s])
                           for s, c in STATUS.items()],
                  loc="outside upper center", ncols=4)
    save(figure, "f5_requirements", png)
    return total


RERUNS = PAPER / "data" / "localization"  # written by paper/sim/localization_runs.sh


def figure_error_time(png):
    panels = (("drift", "trial_513_off", "GPS lost at 10 s", None),
              ("robust", "trial_513_off", "GPS lost at 10 s, 8 m outliers, UAV outage", True))
    figure, axes = plt.subplots(2, 1, figsize=(WIDTH, 3.8), sharex=True, sharey=True,
                                layout="constrained")
    for axis, (folder, stem, title, outage) in zip(axes, panels):
        if outage:
            low, high = read_json(RERUNS / folder / f"{stem}.json")["relative_dropout_interval_s"]
            axis.axvspan(low, high, color="#fde8dc", zorder=0)
            axis.annotate("no UAV observations", ((low + high) / 2, 0.93),
                          xycoords=("data", "axes fraction"), ha="center", fontsize=7)
        for suffix, color, label in (("_baseline", GREY, "Baseline (no UAV)"),
                                     ("", BLUE, "UAV-assisted")):
            rows = [r for r in read_csv(RERUNS / folder / f"{stem}{suffix}.csv")
                    if float(r["elapsed_s"]) >= 0]
            axis.plot([float(r["elapsed_s"]) for r in rows],
                      [float(r["position_error_m"]) for r in rows],
                      color=color, linewidth=1.3, label=label)
        axis.axvline(10, color=INK, linewidth=0.8, linestyle=(0, (2, 2)))
        axis.set_title(title, loc="left", color=MUTED)
        axis.set_ylabel("Position error (m)")
        axis.grid(axis="y")
    axes[0].set_xlim(0, 91)
    axes[0].set_ylim(0, 2.7)
    axes[1].set_xlabel("Route time (s)")
    figure.legend(*axes[0].get_legend_handles_labels(), loc="outside upper center", ncols=2)
    save(figure, "f6_error_time", png)


CAMPAIGN = PAPER / "data" / "live"  # written by paper/sim/live_campaign.sh
CASES = (("clean", "No fault", ()),
         ("wheel60", "Wheel speed +60\\%", ("wheels",)),
         ("wheel30", "Wheel speed +30\\%", ("wheels",)),
         ("drift", "Wheel +15\\%, yaw 0.002 rad/s", ("wheels", "gyro")))
R7_LIMIT_S = 5.0


def campaign_runs():
    """Score each saved run from the published persistent flags and supervisor modes."""
    runs = []
    for path in sorted(CAMPAIGN.glob("*.json")):
        run = read_json(path)
        events = run.get("events", [])
        classes = next(c for name, _, c in CASES if name == run["case"])
        onset = next((e["t"] for e in events if e["kind"] == "control"), run["inject_t"])
        raised = [e for e in events if e["kind"] == "flags"
                  and (e["flags"]["wheels"] or e["flags"]["gyro"])]
        false_alarm = any(onset is None or e["t"] < onset for e in raised)
        detected = next((e["t"] - onset for e in raised if onset is not None and e["t"] >= onset
                         and any(e["flags"][c] for c in classes)), None)
        hold = next((e["t"] - onset for e in events if onset is not None and e["t"] >= onset
                     and e["kind"] == "navigation" and e.get("mode") == "HOLD_FAULT"), None)
        # Seconds the fault stayed active: detection time is censored here on a miss.
        exposure = (run["restore_t"] - onset) if run["restore_t"] and onset else None
        windows = {}
        for sample in run["ml_series"]:
            end = sample["window_end"]
            if run["started_t"] is not None and (onset is None or sample["t"] < onset):
                windows[sample["channel"], end] = (sample["fault_probability"] or 0) >= 0.5
        runs.append(dict(case=run["case"], seed=run["seed"], completed=run["completed"],
                         failure=run.get("failure"), onset=onset, false_alarm=false_alarm,
                         detected=detected, hold=hold, exposure=exposure,
                         clean_windows=len(windows), flagged_windows=sum(windows.values()),
                         reached_goal=run["goal_t"] is not None))
    return runs


def table_campaign(runs):
    body = []
    for case, label, classes in CASES:
        group = [r for r in runs if r["case"] == case]
        if not group:
            continue
        valid = [r for r in group if r["completed"]]
        alarms = sum(r["false_alarm"] for r in valid)
        delays = sorted(r["detected"] for r in valid if r["detected"] is not None)
        if classes:
            within = sum(d <= R7_LIMIT_S for d in delays)
            median = f"{statistics.median(delays):.1f} ({span(delays, 1)})" if delays else "--"
            body.append([label, f"{len(valid)} of {len(group)}", f"{len(delays)}", f"{within}",
                         median, str(alarms)])
        else:
            body.append([label, f"{len(valid)} of {len(group)}", "--", "--", "--", str(alarms)])
    table("t5_campaign",
          "Live detector campaign on commit 5c33fa6 (2026-12-03). Detection means a persistent "
          "flag of a matching class after onset; R7 allows 5 s. False alarms count runs with a "
          "persistent flag before any injection.", "tab:campaign",
          ">{\\raggedright\\arraybackslash}Xccccc",
          ["Injected fault", "Valid runs", "Detected", "Within 5 s", "Median delay, s (range)",
           "False-alarm runs"], body, "\\footnotesize\\setlength{\\tabcolsep}{3.5pt}")


def figure_campaign(runs, png):
    faults = [(case, label.replace("\\%", "%")) for case, label, classes in CASES
              if classes and any(r["case"] == case for r in runs)]
    figure, axis = plt.subplots(figsize=(WIDTH, 2.2), layout="constrained")
    for y, (case, _) in enumerate(faults):
        group = [r for r in runs if r["case"] == case and r["completed"]]
        for index, run in enumerate(sorted(group, key=lambda r: r["seed"])):
            level = y + 0.12 * (index - (len(group) - 1) / 2) / max(1, len(group) / 3)
            if run["detected"] is not None:
                axis.plot(run["detected"], level, "o", color=BLUE, markersize=6,
                          markeredgecolor="white")
            else:
                axis.plot(run["exposure"], level, "x", color=INK, markersize=6)
    axis.axvline(R7_LIMIT_S, color=MUTED, linewidth=0.8, linestyle="--")
    axis.annotate("R7 limit, 5 s", (R7_LIMIT_S, -0.55), (3, 0), textcoords="offset points",
                  fontsize=7, color=MUTED, va="center")
    axis.set_yticks(range(len(faults)), [label for _, label in faults])
    axis.set_ylim(len(faults) - 0.5, -0.75)
    axis.set_xlim(left=0)
    axis.set_xlabel("Time after fault onset (s)")
    axis.grid(axis="x")
    figure.legend(handles=[
        Line2D([], [], color=BLUE, marker="o", linestyle="none", label="Detected"),
        Line2D([], [], color=INK, marker="x", linestyle="none",
               label="Missed (goal reached, fault removed)")],
        loc="outside upper center", ncols=2)
    save(figure, "f7_campaign", png)


# ---------------------------------------------------------------- tables

def table(name, caption, label, columns, header, body, small="\\small"):
    lines = ["% Generated by paper/make_figures.py. Do not edit by hand.",
             "\\begin{table}[htbp]", "\\centering", small, f"\\caption{{{caption}}}",
             f"\\label{{{label}}}", f"\\begin{{tabularx}}{{\\linewidth}}{{{columns}}}", "\\toprule",
             " & ".join(f"\\textbf{{{h}}}" for h in header) + " \\\\", "\\midrule"]
    for row in body:
        lines.append("\\midrule" if row is None else " & ".join(row) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabularx}", "\\end{table}", ""]
    (PAPER / "tables").mkdir(exist_ok=True)
    (PAPER / "tables" / f"{name}.tex").write_text("\n".join(lines), encoding="utf-8", newline="\n")


def table_setup(detector_count):
    drift = read_json(LOCALIZATION / "drift" / "trial_513_off.json")
    camera = read_json(LOCALIZATION / "camera" / "conditions.json")
    hazard = read_json(HAZARD)["summary"]
    demo = read_json(ML_DEMO)
    attempts = Counter(a["category"] for a in read_csv(VERIFICATION / "attempts.csv"))
    faults = detector_results()[0][3]["events"]
    nine = len(localization("drift")) // 2
    body = [
        ["Localization, drift profile",
         f"{nine} paired trials: seeds 513--515, three GPS cases, {drift['duration_s']:.0f} s route",
         "RMSE, max, 95\\% coverage"],
        ["Localization, camera",
         f"{len(localization('camera/anchors')) // 2} paired trials with PX4 anchor, "
         f"{camera['paired_route_duration_simulation_s']} s route", "RMSE, max, 95\\% coverage"],
        ["Shared GPS/UAV bias", "0.8 m shared error, seeds 513--515, with and without a prior",
         "NEES, 95\\% coverage"],
        ["Appearing obstacle", f"One run, seed {hazard['seed']}", "R1, R2, R5, R6"],
        ["Offline detectors", f"{detector_count} configurations, {faults} injected faults",
         "Event recall, clean time flagged"],
        ["Live detector",
         f"One run, seed {demo['configuration']['seed']}, threshold "
         f"{demo['configuration']['threshold']:g}, persistence {demo['configuration']['persistence']}",
         "Hold and resume delay"],
        ["Test matrix", f"{attempts['matrix']} cases", "R1--R8 verdicts"],
        ["Supervisor check", "Finite model and controlled ROS cases", "Properties, mutations"],
    ]
    table("t1_setup",
          "Experiments and metrics. Localization runs date from 2026-10-11; the test matrix "
          "predates the live detector.", "tab:setup",
          "l>{\\raggedright\\arraybackslash}X>{\\raggedright\\arraybackslash}p{0.27\\linewidth}",
          ["Experiment", "Conditions", "Metrics"], body)


def span(values, digits=3):
    low, high = f"{min(values):.{digits}f}", f"{max(values):.{digits}f}"
    return low if low == high else f"{low}--{high}"


def table_localization():
    body = []
    for folder, name in (("drift", "Drift"), ("camera/anchors", "Camera")):
        data = localization(folder)
        for gps, label in GPS_CASES:
            def values(strategy, key, scale=1.0):
                return [scale * float(data[s, gps, strategy][key]) for s in SEEDS]
            body.append([name, label, span(values("baseline", "rmse_m")),
                         span(values("assisted", "rmse_m")),
                         f"{max(values('assisted', 'max_error_m')):.3f}",
                         span(values("assisted", "coverage_95", 100), 1)])
        body.append(None)
    body.pop()
    table("t2_localization",
          "Position error across seeds 513--515. Max error and 95\\% coverage are for the "
          "UAV-assisted filter.", "tab:localization", "lXrrrr",
          ["Profile", "GPS case", "Baseline RMSE (m)", "Assisted RMSE (m)", "Max (m)",
           "Coverage (\\%)"], body, "\\footnotesize\\setlength{\\tabcolsep}{4pt}")

    body = []
    for folder, label in (("shared_independent", "Not modeled"), ("shared_bounded", "0.8 m prior")):
        data = localization(folder)
        for seed in SEEDS:
            row = data[seed, "on", "assisted"]
            body.append([label, seed, f"{float(row['rmse_m']):.3f}",
                         f"{float(row['mean_planar_nees']):.2f}",
                         f"{100 * float(row['coverage_95']):.1f}"])
        body.append(None)
    body.pop()
    table("t2b_shared_bias",
          "UAV-assisted filter under a shared GPS and UAV position bias, GPS on.",
          "tab:sharedbias", "Xrrrr",
          ["Shared error", "Seed", "RMSE (m)", "Mean NEES", "95\\% coverage (\\%)"], body)


def table_reruns():
    body = []
    labels = dict(GPS_CASES)
    for folder, name in (("drift", "Drift"), ("robust", "Drift, outliers, outage")):
        rows = read_csv(RERUNS / folder / "summary.csv")
        data = {(r["seed"], r["gps"], r["strategy"]): r for r in rows}
        for seed, gps in dict.fromkeys((r["seed"], r["gps"]) for r in rows):
            assisted, baseline = data[seed, gps, "assisted"], data[seed, gps, "baseline"]
            body.append([name, labels[gps], seed, f"{float(baseline['rmse_m']):.3f}",
                         f"{float(assisted['rmse_m']):.3f}",
                         f"{float(assisted['max_error_m']):.3f}",
                         f"{100 * float(assisted['coverage_95']):.1f}"])
        body.append(None)
    body.pop()
    table("t2c_reruns",
          "Paired trials repeated on commit 5c33fa6 (2026-12-03), scored from 10.5 to 91 s. Max "
          "error and 95\\% coverage are for the UAV-assisted filter.", "tab:reruns",
          ">{\\raggedright\\arraybackslash}Xlrrrrr",
          ["Profile", "GPS case", "Seed", "Baseline", "Assisted", "Max (m)", "Cov. (\\%)"], body,
          "\\footnotesize\\setlength{\\tabcolsep}{3.5pt}")


def table_detectors():
    rows = detector_results()
    names = {"bilstm": "BiLSTM", "gru": "GRU", "rnn": "RNN", "autoencoder": "Autoencoder",
             "ensemble": "OR ensemble", "vote": "Vote"}
    rounds = (("Channel, 20 drives", ("ugv_paired",)),
              ("Channel + long drives", ("ugv_paired_long",)),
              ("Multivariate", ("ugv_mv",)),
              ("Balanced faults", ("ugv_mv_balanced",)),
              ("Autoencoder redesign", ("ugv_mv_w100", "ugv_mv_w50", "ugv_mv_w100_mirror",
                                        "ugv_mv_w50_mirror")),
              ("Per-channel specialists", ("ugv_mv_specialists",)))

    def line(group, row):
        model, _, domain, m = row
        return [group, names[model], domain, f"{m['event_recall']:.3f}",
                f"{100 * m['clean_time_flagged']:.2f}\\%", f"{m['windows']['precision']:.3f}"]

    body = []
    for group, configs in rounds:
        candidates = [r for r in rows if r[1] in configs]
        best = max(candidates, key=lambda r: (r[3]["event_recall"], -r[3]["clean_time_flagged"]))
        body.append(line(group, best))
    body.append(None)
    quiet = min((r for r in rows if r[1] == "ugv_mv_balanced"),
                key=lambda r: r[3]["clean_time_flagged"])
    body.append(line("Fewest false alarms, balanced", quiet))
    live = next(r for r in rows if r[:3] == ("bilstm", "ugv_paired", "time"))
    body.append(line("Running live", live))
    table("t3_detectors",
          f"Highest event recall in each round on the {live[3]['events']} test faults, with the "
          "quietest balanced model and the detector running live. Rows are selected on the test "
          "split.", "tab:detectors", "Xllrrr",
          ["Round", "Model", "Domain", "Event recall", "Clean time flagged", "Window precision"],
          body, "\\footnotesize\\setlength{\\tabcolsep}{4pt}")


def table_requirements():
    claims = {r["requirement"]: r for r in read_csv(VERIFICATION / "claims.csv")}
    body = [[name, label] + [claims[name][s] for s in STATUS]
            for name, label in REQUIREMENTS.items()]
    total = sum(int(claims["R1"][s]) for s in STATUS)
    table("t4_requirements",
          f"Requirement verdicts over all {total} saved recordings, including search, replay and "
          "controlled runs. R5, R7 and R8 have no decided verdict in this set.",
          "tab:requirements", "lXrrrr",
          ["ID", "Requirement", "Pass", "Fail", "Inconcl.", "N/A"], body)

    s = read_json(SUPERVISOR / "summary.json")
    mutations = read_csv(SUPERVISOR / "mutations.csv")
    properties = read_csv(SUPERVISOR / "properties.csv")
    assert len(properties) == s["properties"]
    holding = sum(p["verdict"] == "PASS" for p in properties)
    body = [["Reachable controller states", f"{s['controller_states']:,}"],
            ["Transitions checked", f"{s['transitions']:,}"],
            ["Properties holding", f"{holding} of {len(properties)}"],
            ["Unsafe mutations rejected", f"{s['detected_mutations']} of {len(mutations)}"],
            ["Controlled ROS cases", f"{s['controlled_cases']}"]]
    table("t4b_supervisor",
          "Supervisor verification. The scope is finite decision logic and controlled ROS "
          "gating, not physical safety.", "tab:supervisor", "Xr", ["Check", "Result"], body)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--png", type=Path, help="Also write PNG previews to this directory.")
    png = parser.parse_args().png
    if png:
        png.mkdir(parents=True, exist_ok=True)
    figure_localization(png)
    figure_trajectory(png)
    count = figure_detectors(png)
    hold, resume = figure_live(png)
    total = figure_requirements(png)
    table_setup(count)
    table_localization()
    table_detectors()
    table_requirements()
    if RERUNS.exists():
        figure_error_time(png)
        table_reruns()
    if CAMPAIGN.exists():
        runs = campaign_runs()
        figure_campaign(runs, png)
        table_campaign(runs)
        for run in runs:
            print(json.dumps(run))
    print(f"{count} detector configurations; live hold +{hold:.2f} s, resume +{resume:.2f} s; "
          f"{total} matrix recordings")


if __name__ == "__main__":
    main()
