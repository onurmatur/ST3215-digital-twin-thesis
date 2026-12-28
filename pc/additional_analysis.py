# additional_analysis.py — Model fit, additional sine measurement, residual of Session 1, planar arm
#
# Uses the recordings in ../data and the twin in twin_model.py. No new measurement.
#
#   A) Model fit in percent, Sessions 1 and 2
#   B) Session 3: sine motion around the calculated limit frequency (0.5–0.7 Hz, six repeats)
#   C) How far the residual of Session 1 can be reduced
#   D) Tip error of a planar arm whose joints move like the servo in Session 2 (calculation)
#
# Clock of Session 3: the PC received some measurement lines late. The measurement time is therefore taken
# from the Pico clock and converted to the PC clock with the lines that were not delayed. Sessions 1 and 2
# use the PC time stamps, as in analysis.py. The same conversion is applied to Session 2 as a check.
#
# Run from the pc folder:  python additional_analysis.py

from pathlib import Path

import numpy as np
import pandas as pd

import analysis
from deviation_analysis import alarm_starts, threshold
from twin_model import MOTOR_DELAY_S, STEP_DEG, replay

DATA = Path(__file__).resolve().parent.parent / "data"
REPEATS = range(1, 6)
SESSION_3 = ("session_3_repeat_1", "session_3_repeats_2_3", "session_3_repeats_4_5_6")

ON_TIME_MS  = 5.0      # lines later than this (relative to the fastest ones) count as delayed
MAX_GAP_S   = 0.1      # a sine section is left out if no command was sent for longer than this
SINE_ACCEL  = 5100.0   # acceleration applied on the sine motion, steps/s² (1.02 × 5000)

# C) changes tried on Session 1
STOP_UP_DEG, STOP_DOWN_DEG = 0.188, 0.158    # mean distance to the target at rest (rising / falling moves)
STOP_WAIT_S = 0.1                            # target unchanged for this long before the stop rule applies
REFINED = dict(cmd_delay=0.00473, motor_delay=0.03657, accel_limit=5097.2, start_speed=51.66,
               accel_scale=1.01593, speed_scale=1.00802)   # joint fit (Nelder–Mead) to repeats 1, 3 and 5

# D) planar arm
LINK_MM   = 100.0
JOINT_OFFSETS_DEG = (0.0, 45.0, 45.0)        # mean angle of each joint relative to the previous link
ARM_CASES = ((0.5,), (0.5, 0.5), (0.5, 0.5, 0.5), (0.2, 0.5), (0.2, 0.3, 0.5), (0.7, 0.5, 0.3))


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def fit_percent(y, estimate):
    return 100.0 * (1.0 - np.linalg.norm(y - estimate) / np.linalg.norm(y - y.mean()))


def pico_to_pc(t_pc, t_pico):
    """Pico time converted to the PC clock, and the delay of each line (ms).
    The straight line below all points (t_pico, t_pc − t_pico) that is closest to them on average
    belongs to the fastest lines; the median delay of the lines on time is added to it."""
    x, y = t_pico - t_pico.mean(), t_pc - t_pico
    hull = []                                                  # lower convex hull
    for p in zip(x, y):
        while len(hull) > 1 and ((hull[-1][0] - hull[-2][0]) * (p[1] - hull[-2][1])
                                 <= (hull[-1][1] - hull[-2][1]) * (p[0] - hull[-2][0])):
            hull.pop()
        hull.append(p)
    i = next(k for k in range(1, len(hull)) if hull[k][0] >= 0.0)
    (x0, y0), (x1, y1) = hull[i - 1], hull[i]
    base = y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    late = (y - base) * 1000.0
    return t_pico + base + np.median(late[late < ON_TIME_MS]) / 1000.0, late


def load(path, pico_clock=False, **params):
    d = analysis.read_measurements(path)
    lines = analysis.command_lines(path.with_name(path.stem + "_commands.csv"))
    _, sines = analysis.read_commands(lines)
    t_pc, pos = d["t"].to_numpy(), d["pos"].to_numpy(float)
    t, late = pico_to_pc(t_pc, d["pico_t_us"].to_numpy() / 1e6)
    if not pico_clock:
        t = t_pc
    r = {k: np.array(v) for k, v in replay(t, pos, lines, **params).items()}
    goals = [(tc, float(text.split(",")[1])) for tc, text in lines if text.upper().startswith("G,")]
    return dict(d=d, t=t, t_pc=t_pc, late=late, pos=pos, plan=d["target"].to_numpy(float), lines=lines,
                sines=sines, goal_t=np.array([g[0] for g in goals]), goal=np.array([g[1] for g in goals]),
                moves=(analysis.time_labels(d, lines)["mode"] == "random").to_numpy(), **r)


def last_goal(rec, t):
    return rec["goal"][np.maximum(np.searchsorted(rec["goal_t"], t, side="right") - 1, 0)]


def session(n, repeat, **kw):
    return load(DATA / f"session_{n}" / f"session_{n}_repeat_{repeat}.csv", **kw)


def sine_table(rec):
    """One row per sine section; errors without the first period, alarms over the whole section."""
    t, rows = rec["t"], []
    delayed_plan = np.interp(t - MOTOR_DELAY_S, t, rec["plan"])
    goal = last_goal(rec, t)
    for s in rec["sines"]:
        whole = (t >= s["t0"]) & (t <= s["t1"]) & rec["monitoring"]
        m = (t >= s["t0"] + 1.0 / s["f"]) & (t <= s["t1"])
        y, est = rec["pos"][m], rec["prediction"][m]
        periods = [np.abs(rec["residual"][(t >= s["t0"] + k / s["f"]) & (t < s["t0"] + (k + 1) / s["f"])]).max()
                   for k in range(4)]
        shifts = np.arange(-0.02, 0.06, 0.001)
        lead = shifts[np.argmin([rms(np.interp(t[m] + q, t, rec["profile"]) - rec["plan"][m]) for q in shifts])]
        g = np.arange(s["t0"] + 1.0 / s["f"], s["t1"], 0.01)       # acceleration of the model's plan in 10 ms steps
        accel = np.abs(np.diff(np.interp(g + MOTOR_DELAY_S, t, rec["speed"]))) / 0.01
        rows.append(dict(f=s["f"], rms=rms(rec["residual"][m]), max=np.abs(rec["residual"][m]).max(),
                         fit=fit_percent(y, est), fit_command=fit_percent(y, goal[m]),
                         plan_part=rms(est - delayed_plan[m]) * STEP_DEG,
                         motor_part=rms(y - delayed_plan[m]) * STEP_DEG, plan_lead_ms=1000.0 * lead,
                         alarms=len(alarm_starts(t[whole], rec["residual"][whole], threshold(rec["speed"][whole]))),
                         command_gap_s=np.diff([tc for tc, _ in s["commands"]]).max(),
                         at_limit_percent=100.0 * np.mean(accel > 0.9 * SINE_ACCEL),
                         late_percent=100.0 * np.mean(rec["late"][whole] > ON_TIME_MS),
                         **{f"max_period_{k + 1}": v for k, v in enumerate(periods)}))
    return pd.DataFrame(rows)


def model_fit():
    print("\nA) MODEL FIT (%)")
    s1 = []
    for k in REPEATS:
        r = session(1, k)
        m = r["moves"]
        s1.append((fit_percent(r["pos"][m], r["prediction"][m]), rms(r["residual"][m])))
    print("  Session 1, repeats:", ", ".join(f"{a:.2f}" for a, _ in s1), f"  mean {np.mean(s1, 0)[0]:.2f}")
    recs = {k: session(2, k) for k in REPEATS}
    tables = pd.concat([sine_table(r).assign(repeat=k) for k, r in recs.items()])
    print(tables.groupby("f")[["rms", "fit", "fit_command"]].agg(["min", "mean", "max"]).round(2).to_string())
    pooled = []
    for r in recs.values():
        m = np.zeros(len(r["t"]), bool)
        for s in r["sines"]:
            if s["f"] <= 0.5:
                m |= (r["t"] >= s["t0"] + 1.0 / s["f"]) & (r["t"] <= s["t1"])
        pooled.append((fit_percent(r["pos"][m], r["prediction"][m]), rms(r["residual"][m]),
                       fit_percent(r["pos"][m], last_goal(r, r["t"])[m])))
    print("  0.1–0.5 Hz together: fit %.2f %%, RMS %.3f deg, command taken as position %.2f %%" % tuple(np.mean(pooled, 0)))
    return recs, tables


def additional_measurement(tables):
    print("\nB) SESSION 3")
    recs = [load(DATA / "session_3" / f"{n}.csv", pico_clock=True) for n in SESSION_3]
    out, repeat = [], 0
    for r in recs:
        x = sine_table(r)
        n = x["f"].nunique()
        x["repeat"] = repeat + 1 + np.arange(len(x)) // n
        repeat = int(x["repeat"].max())
        out.append(x)
    x = pd.concat(out, ignore_index=True)
    x["used"] = x["command_gap_s"] <= MAX_GAP_S
    print(x[["repeat", "f", "rms", "max", "alarms", "command_gap_s", "late_percent", "used"]].round(3).to_string(index=False))
    u = x[x["used"]].groupby("f")
    print(u[["rms", "fit", "max", "plan_part", "motor_part", "plan_lead_ms"]].agg(["min", "mean", "max"]).round(3).T.to_string())
    print(u[["at_limit_percent"] + [f"max_period_{k}" for k in range(1, 5)]].mean().round(3).to_string())
    print("  repeats used:", u.size().to_dict(), " repeats with an alarm:", u["alarms"].apply(lambda a: int((a > 0).sum())).to_dict())
    counts, spans = [], []
    for r in recs:
        start = [tc for tc, text in r["lines"] if text.startswith("#SCENARIO_START")]
        end = [tc for tc, text in r["lines"] if text.startswith("#SCENARIO_END")]
        counts += [int(((r["t_pc"] >= a) & (r["t_pc"] <= b)).sum()) for a, b in zip(start, end)]
        spans += [b - a for a, b in zip(start, end)]
    inside = [np.any([(r["t"] >= s["t0"]) & (r["t"] <= s["t1"]) for s in r["sines"]], axis=0) for r in recs]
    v = np.concatenate([r["d"]["voltage"].to_numpy()[m] / 10.0 for r, m in zip(recs, inside)])
    c = [r["d"]["temp"].to_numpy()[m] for r, m in zip(recs, inside)]
    print(f"  measurements in the sweeps {sum(counts)} ({np.mean(spans):.1f} s per repeat), missing {sum(int((r['d']['seq'].diff().dropna() - 1).sum()) for r in recs)}, "
          f"voltage {np.percentile(v, 0.5):.1f}–{np.percentile(v, 99.5):.1f} V, median temperature {[float(np.median(q)) for q in c]}, "
          f"bus read {np.median(np.concatenate([r['d']['read_us'].to_numpy()[m] for r, m in zip(recs, inside)])):.0f} us")
    check = pd.concat([sine_table(session(2, k, pico_clock=True)).assign(repeat=k) for k in REPEATS])
    diff = (check["rms"] - tables["rms"]).abs()
    print(f"  Session 2 with the Pico clock: largest change of the RMS error {diff.max():.3f} deg, up to 0.5 Hz {diff[tables['f'] <= 0.5].max():.3f} deg")
    return recs, x


def residual_reduction():
    print("\nC) RESIDUAL OF SESSION 1 (° RMS, mean of the repeats)")
    cu, cd = STOP_UP_DEG / STEP_DEG, STOP_DOWN_DEG / STEP_DEG

    def errors(rec, stop):
        t, est = rec["t"], rec["prediction"].copy()
        if stop:
            i = np.searchsorted(rec["goal_t"] + 0.042, t, side="right") - 1
            ok = (i >= 1) & rec["monitoring"] & (t - rec["goal_t"][i] > 0.042 + STOP_WAIT_S)
            goal, before = rec["goal"][i], rec["goal"][np.maximum(i - 1, 0)]
            up, down = ok & (goal > before), ok & (goal < before)
            est[up] = np.minimum(est[up], goal[up] - cu)
            est[down] = np.maximum(est[down], goal[down] + cd)
        return (rec["pos"] - est) * STEP_DEG

    variants = (("model of the thesis", dict(), False), ("+ stop short of the target", dict(), True),
                ("+ Pico clock", dict(pico_clock=True), True), ("+ parameters fitted together", dict(pico_clock=True, **REFINED), True))
    for name, kw, stop in variants:
        s1 = {k: session(1, k, **kw) for k in REPEATS}
        e = {k: errors(r, stop)[r["moves"] & r["monitoring"]] for k, r in s1.items()}
        s2 = {}
        for k in REPEATS:
            r = session(2, k, **kw)
            q = errors(r, stop)
            for s in r["sines"]:
                s2.setdefault(s["f"], []).append(rms(q[(r["t"] >= s["t0"] + 1.0 / s["f"]) & (r["t"] <= s["t1"])]))
        print(f"  {name:30s} RMS {np.mean([rms(v) for v in e.values()]):.3f}  mean of the largest {np.mean([np.abs(v).max() for v in e.values()]):.2f}  "
              f"largest {max(np.abs(v).max() for v in e.values()):.2f}  repeats 2 and 4 {np.mean([rms(e[2]), rms(e[4])]):.3f}  "
              f"Session 2: " + ", ".join(f"{f:g} Hz {np.mean(v):.2f}" for f, v in s2.items()))


def planar_arm(recs):
    print(f"\nD) PLANAR ARM, links of {LINK_MM:.0f} mm (mm)")
    grid = np.arange(2.0, 8.0, 0.005)                          # time inside a section, first 2 s left out
    joint = {}
    for k, r in recs.items():
        for s in r["sines"]:
            if s["t1"] - s["t0"] < 5.5:
                continue
            g, x = grid[grid <= s["t1"] - s["t0"] - 0.02], r["t"] - s["t0"]
            deg = lambda z: (np.interp(g, x, z) - 2048.0) * STEP_DEG
            joint[k, s["f"]] = (-30.0 * np.cos(2 * np.pi * s["f"] * g), deg(r["pos"]), deg(r["prediction"]))

    def tip(angles):
        a = np.cumsum(np.deg2rad(np.array(angles) + np.array(JOINT_OFFSETS_DEG[:len(angles)])[:, None]), axis=0)
        return np.c_[LINK_MM * np.cos(a).sum(0), LINK_MM * np.sin(a).sum(0)]

    rows = []
    for freqs in ARM_CASES:
        o = []
        for k in range(5):                                     # every joint uses another repeat
            sets = [joint[(k + i) % 5 + 1, f] for i, f in enumerate(freqs)]
            n = min(len(s[0]) for s in sets)
            command, measured, twin = (tip([s[j][:n] for s in sets]) for j in range(3))
            path = tip([-30.0 * np.cos(2 * np.pi * f * np.arange(0, 60, 0.005)) for f in freqs])
            e_twin, e_command = (np.linalg.norm(q - measured, axis=1) for q in (twin, command))
            off_path = max(np.linalg.norm(path - p, axis=1).min() for p in measured[::20])
            o.append((rms(e_twin), e_twin.max(), rms(e_command), off_path))
        rows.append((len(freqs), "/".join(f"{f:g}" for f in freqs), *np.mean(o, 0)))
    print(pd.DataFrame(rows, columns=["joints", "f (Hz)", "twin RMS", "twin max", "command RMS", "largest distance from the path"]).round(2).to_string(index=False))
    for n in (1, 2, 3):
        reach = LINK_MM * np.arange(n, 0, -1).sum()
        print(f"  {n} joint(s), stretched arm: 0.23 deg in every joint {np.deg2rad(0.23) * reach:.2f} mm, "
              f"42 ms at 94 deg/s {np.deg2rad(94.2) * 0.042 * reach:.1f} mm")


def main():
    recs, tables = model_fit()
    additional_measurement(tables)
    residual_reduction()
    planar_arm(recs)


if __name__ == "__main__":
    main()
