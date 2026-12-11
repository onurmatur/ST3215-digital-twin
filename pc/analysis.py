# analysis.py — Computes the results of the paper from a recording made with bridge.py (offline)
#
# Reads a measurement recording and the _commands.csv file next to it, and reports:
#   A) Data pipeline: sampling, lost samples, servo read time, PC–Pico clock drift,
#      extra delay reaching the PC, RoboDK update rate and time                      (Table 2)
#   B) Moves (Session 1): response and steady-state error by approach direction (hysteresis)
#   C) Parameter identification (Session 1): speed and acceleration scales, acceleration ceiling,
#      command delay, start speed and motor delay                                    (Table 3)
#   D) Load and current versus speed and acceleration (regression, plot)
#   E) Sine sweep (Session 2): measured frequency response                          (Table 4)
#   F) Twin validation: the twin predicts the position from the commands only; prediction error by
#      test section, and measured vs. predicted frequency response on the sine sweep (Table 4)
#
# Requirements:  pip install -r ../requirements.txt
# Running:
#   python analysis.py                                         # newest recording in "recordings"
#   python analysis.py ../data/session_1/session_1_twin_20261205_212028.csv
#
# Outputs (next to the recording):
#   <recording>_analysis.txt          the report
#   <recording>_moves.csv             one row per step move (B)
#   <recording>_parameters.csv        parameter sweeps (C)
#   <recording>_load_speed.png        load–speed and current–speed plots (D)
#   <recording>_sine.csv / .png       measured frequency response (E)
#   <recording>_twin_validation.csv   twin prediction error per test section (F)
#   <recording>_sine_model.csv / .png measured vs. twin frequency response (F)
#
# Twin error on the sine sweep: each frequency runs four periods; the first period (transient)
# is discarded and the error is computed over the remaining three.

import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")                     # draw to files without opening a window
import matplotlib.pyplot as plt

import twin_model
from twin_model import replay, STEP_DEG

LOG_DIR = Path(__file__).resolve().parent / "recordings"

# Move analysis (same criteria as the bridge's step scenario)
TOLERANCE         = 4        # target counted as reached within this many steps
MIN_SETTLE_WAIT_S = 0.15     # "arrived" is not declared earlier than this after the command
SETTLE_WINDOW_S   = 0.4      # window after settling over which the steady-state error is measured
TIMEOUT_S         = 6.0      # shortest timeout per move
ACCEL_SETTING_MAX = 50       # largest acceleration setting the servo applies (×100 steps/s²)

BLUE, ORANGE, TEXT2, GRID = "#257de0", "#f47230", "#666666", "#e6e6e6"


# ═══════════════════════════════ helpers ═══════════════════════════════
def pos_diff(a, b):
    """Shortest difference between two positions (steps, −2048 … +2047)."""
    d = (a - b) % 4096
    return d - 4096 if d >= 2048 else d


def estimated_duration(distance, speed, accel):
    """Approximate duration (s) of a move with a trapezoidal speed profile."""
    a = max(1, min(accel, ACCEL_SETTING_MAX)) * 100.0
    v = max(speed, 1)
    if distance <= v * v / a:
        return 2.0 * (distance / a) ** 0.5
    return distance / v + v / a


def newest_recording():
    if not LOG_DIR.exists():
        return None
    candidates = [p for p in LOG_DIR.glob("twin_*.csv") if not p.stem.endswith("_commands")
                  and "_" not in p.stem[len("twin_YYYYMMDD_HHMMSS"):]]
    return max(candidates, key=lambda p: p.stat().st_mtime, default=None)


def _style():
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.color": GRID, "axes.edgecolor": GRID,
                         "xtick.color": TEXT2, "ytick.color": TEXT2,
                         "axes.titlelocation": "left", "axes.titleweight": "bold"})


# ═══════════════════════════════ reading ═══════════════════════════════
def read_measurements(path):
    d = pd.read_csv(path)
    d["t"] = d["pc_perf_s"]                   # PC clock: the same clock as the commands
    d["pico_s"] = d["pico_t_us"] / 1e6        # Pico clock: the measurement instant
    return d


def command_lines(path):
    """All lines of the command file: [(pc_perf_s, text)]."""
    if not path.exists():
        return []
    k = pd.read_csv(path, dtype={"command": str})
    return [(float(t), str(c).strip()) for t, c in zip(k["pc_perf_s"], k["command"].fillna(""))]


def read_commands(lines):
    """Returns:
      steps : step-move G commands in order, (t, target, speed, accel); a separator with target None
              is inserted where the sine sweep starts (the 50 Hz sine G's are not step moves)
      sines : sine sections {f, amplitude, center, t0, t1, commands: [(t, target)]}"""
    steps, sines, sine_mode, section = [], [], False, None
    for t, text in lines:
        if text.startswith("#SCENARIO_START") and "mode=sine" in text:
            sine_mode = True
            steps.append((t, None, None, None))
        elif text.startswith("#SCENARIO_END") and "mode=sine" in text:
            sine_mode = False
        elif text.startswith("#SINE_START"):
            a = dict(re.findall(r"(\w+)=(\S+)", text))
            section = {"f": float(a["f"]), "amplitude": int(a["amplitude"]),
                       "center": int(a["center"]), "t0": t, "t1": None, "commands": []}
        elif text.startswith("#SINE_END"):
            if section is not None:
                section["t1"] = t
                sines.append(section)
                section = None
        elif text.upper().startswith("G,"):
            p = text.split(",")
            try:
                target = int(p[1])
                speed = int(p[2]) if len(p) > 2 else None
                accel = int(p[3]) if len(p) > 3 else None
            except (ValueError, IndexError):
                continue
            if sine_mode:
                if section is not None:
                    section["commands"].append((t, target))
            else:
                steps.append((t, target, speed, accel))
    return steps, sines


def time_labels(d, lines):
    """Test section of each measurement: scenario mode ('random', 'sine' or '') and sine frequency."""
    t = d["t"].to_numpy()
    events = []
    for tk, text in lines:
        a = dict(re.findall(r"(\w+)=(\S+)", text))
        if text.startswith("#SCENARIO_START"):
            events.append((tk, "mode", a.get("mode", "")))
        elif text.startswith("#SCENARIO_END"):
            events.append((tk, "mode", ""))
        elif text.startswith("#SINE_START"):
            events.append((tk, "sine_f", float(a["f"])))
        elif text.startswith("#SINE_END"):
            events.append((tk, "sine_f", np.nan))
    lab = pd.DataFrame({"mode": [""] * len(t), "sine_f": np.nan})
    for field in ("mode", "sine_f"):
        ev = [(tk, v) for tk, f_, v in events if f_ == field]
        if not ev:
            continue
        idx = np.searchsorted(np.array([e[0] for e in ev]), t, side="right") - 1
        vals = np.array([e[1] for e in ev], dtype=object)
        col = lab[field].to_numpy(dtype=object)
        col[idx >= 0] = vals[idx[idx >= 0]]
        lab[field] = col
    lab["sine_f"] = lab["sine_f"].astype(float)
    return lab


def section_name(mode, sine_f):
    if mode == "random":
        return "random step test"
    if mode == "sine":
        return f"sine {sine_f:g} Hz" if np.isfinite(sine_f) else ""   # "" = between frequencies
    return "manual commands"


# ═══════════════════════════════ A) data pipeline ═══════════════════════════════
def data_pipeline(d):
    s = {}
    duration = d["pico_s"].iloc[-1] - d["pico_s"].iloc[0]
    s["duration_s"] = duration
    s["samples"] = len(d)
    s["hz"] = (len(d) - 1) / duration if duration > 0 else np.nan
    dt = np.diff(d["pico_s"].to_numpy()) * 1000
    s["period_ms"] = (np.mean(dt), np.std(dt))
    shares = pd.Series(np.round(dt)).value_counts(normalize=True)   # if the rate changed (sine: 200 Hz)
    s["periods"] = [(float(k), float(v)) for k, v in shares.items() if v >= 0.05]
    seq_diff = np.diff(d["seq"].to_numpy())
    s["lost"] = int(np.sum(seq_diff[seq_diff > 1] - 1))
    s["read_us"] = np.percentile(d["read_us"], [50, 99])
    # extra delay reaching the PC: remove the linear clock drift from the difference of the two
    # clocks and take the best case as zero
    offset = (d["t"] - d["pico_s"]).to_numpy()
    x = d["pico_s"].to_numpy() - d["pico_s"].iloc[0]
    slope, intercept = np.polyfit(x, offset, 1)
    resid = offset - (slope * x + intercept)
    extra = (resid - np.percentile(resid, 0.1)) * 1000
    s["clock_drift_ppm"] = slope * 1e6
    s["extra_delay_ms"] = np.percentile(extra, [50, 95, 99])
    g = d[d["robodk_updated"] == 1]
    s["robodk_hz"] = len(g) / duration if duration > 0 else np.nan
    if len(g):
        s["robodk_ms"] = np.percentile(g["robodk_ms"].astype(float), [50, 95, 99])
        s["robodk_latency_ms"] = np.percentile(g["robodk_latency_ms"].astype(float), [50, 95, 99])
    return s


# ═══════════════════════════════ B) moves ═══════════════════════════════
class Move:
    """Follows the measurements after a G command: response, settling, steady-state error."""

    def __init__(self, no, tc, target, speed, accel, k0):
        self.no, self.tc, self.target, self.speed, self.accel, self.k0 = no, tc, target, speed, accel, k0
        self.direction = 1 if target >= k0 else -1     # the servo does not cross 0/4095
        self.t_start = self.t_settle = None
        self.settle_errors = []
        self.last_pos = k0
        self.done = False
        self.status = "ok"
        duration = estimated_duration(abs(target - k0), speed, accel) if speed and accel else 4.0
        self.timeout = max(TIMEOUT_S, 1.5 * duration + 1.5)

    def feed(self, t, pos, moving):
        if self.t_start is None and abs(pos_diff(pos, self.k0)) >= 2:
            self.t_start = t
        diff = pos_diff(pos, self.target)
        self.last_pos = pos
        if self.t_settle is None:
            if t - self.tc >= MIN_SETTLE_WAIT_S and moving == 0 and abs(diff) <= TOLERANCE:
                self.t_settle = t
            elif t - self.tc > self.timeout:
                self.status, self.done = "timeout", True
        else:
            if t - self.t_settle >= 0.1:
                self.settle_errors.append(diff)
            if t - self.t_settle >= SETTLE_WINDOW_S:
                self.done = True

    def result(self):
        if self.t_settle is None and self.status == "ok":
            self.status = "interrupted"
        err = (float(np.median(self.settle_errors)) if self.settle_errors
               else float(pos_diff(self.last_pos, self.target)))
        ms = lambda t: round((t - self.tc) * 1000.0, 1) if t is not None else np.nan
        return {"no": self.no, "cmd_pc_perf_s": self.tc, "start_pos": self.k0, "target": self.target,
                "speed": self.speed, "accel": self.accel,
                "direction": "up" if self.direction > 0 else "down",
                "step_size": abs(self.target - self.k0), "response_ms": ms(self.t_start),
                "settle_ms": ms(self.t_settle), "steady_error_steps": round(err, 1),
                "status": self.status}


def extract_moves(d, steps):
    t, pos, moving = d["t"].to_numpy(), d["pos"].to_numpy(), d["moving"].to_numpy()
    results, active, no, ci = [], None, 0, 0
    for i in range(len(t)):
        while ci < len(steps) and steps[ci][0] <= t[i]:
            tc, target, speed, accel = steps[ci]
            ci += 1
            if active:
                results.append(active.result())
                active = None
            if target is None:                         # sine sweep started
                continue
            k0 = int(pos[i - 1]) if i > 0 else int(pos[i])
            if abs(pos_diff(target, k0)) > TOLERANCE:
                no += 1
                active = Move(no, tc, target, speed, accel, k0)
        if active:
            active.feed(t[i], int(pos[i]), int(moving[i]))
            if active.done:
                results.append(active.result())
                active = None
    if active:
        results.append(active.result())
    return pd.DataFrame(results)


def summary_by_direction(moves):
    rows = []
    for direction, name in (("up", "from below (position increasing)"),
                            ("down", "from above (position decreasing)")):
        x = moves.loc[moves["direction"] == direction, "steady_error_steps"].dropna()
        if len(x):
            rows.append(f"  {name:34s} mean {x.mean():+5.2f} steps ({x.mean() * STEP_DEG:+.3f}°)"
                        f"  std {x.std(ddof=1) if len(x) > 1 else 0:4.2f}  n={len(x)}")
    return rows


# ═══════════════════════════════ C) parameter identification ═══════════════════════════════
def profile_fits(d, steps):
    """Fits to the servo's internal profile ("target" column) of each step move:
      v_fit : slope of a straight line fitted to the constant-speed phase (steps/s)
      a_fit : 2 × quadratic coefficient of a parabola fitted to the start of the acceleration phase
    The phase limits use the nominal model (speed limit, acceleration = min(100 × accel, ACCEL_LIMIT))."""
    t, target_reg = d["t"].to_numpy(), d["target"].to_numpy(float)
    rows = []
    moves = [s for s in steps if s[1] is not None]
    for j, (tc, goal, speed, accel) in enumerate(moves):
        if speed is None or accel is None:
            continue
        t_next = moves[j + 1][0] if j + 1 < len(moves) else t[-1]
        m = (t > tc) & (t < t_next)
        i0 = np.searchsorted(t, tc) - 1
        if i0 < 0 or m.sum() < 5:
            continue
        p0 = target_reg[i0]
        dist = abs(goal - p0)
        if dist < 2:
            continue
        tt, p = t[m], np.sign(goal - p0) * (target_reg[m] - p0)    # distance travelled
        d_acc = speed ** 2 / (2 * min(accel * 100.0, twin_model.ACCEL_LIMIT))
        cm = (p > d_acc * 1.15) & (p < dist - d_acc * 1.15)          # constant-speed phase
        v_fit = np.polyfit(tt[cm], p[cm], 1)[0] if cm.sum() >= 4 else np.nan
        am = (p > 1) & (p < 0.7 * min(d_acc, dist / 2))               # early acceleration phase
        a_fit = 2 * np.polyfit(tt[am] - tt[am][0], p[am], 2)[0] if am.sum() >= 4 else np.nan
        rows.append({"cmd_pc_perf_s": tc, "distance": dist, "speed": speed, "accel": accel,
                     "v_fit": v_fit, "a_fit": a_fit})
    return pd.DataFrame(rows)


SWEEPS = [  # (parameter, values, criterion: position or profile RMS)
    ("cmd_delay", [x / 1000 for x in range(0, 11)], "profile"),
    ("start_speed", list(range(0, 101, 10)), "profile"),
    ("motor_delay", [x / 1000 for x in range(32, 43)], "position"),
    ("accel_limit", list(range(5000, 5241, 20)), "position"),
]


def parameter_sweeps(d, lines, mask):
    """Twin error on Session 1 while one parameter is changed and the others are kept at their values.
    position: RMS(measured position − twin prediction); profile: RMS(servo "target" − twin profile)."""
    t, pos, prof = d["t"].to_numpy(), d["pos"].to_numpy(), d["target"].to_numpy(float)
    rows = []
    for name, values, crit in SWEEPS:
        for v in values:
            r = replay(t, pos, lines, **{name: v})
            m = np.asarray(r["monitoring"]) & mask
            e_pos = np.asarray(r["residual"])[m]
            e_prof = (np.asarray(r["profile"]) - prof)[m] * STEP_DEG
            rows.append({"parameter": name, "value": v, "criterion": crit,
                         "position_rms_deg": float(np.sqrt(np.mean(e_pos ** 2))),
                         "profile_rms_deg": float(np.sqrt(np.mean(e_prof ** 2)))})
    return pd.DataFrame(rows)


# ═══════════════════════════════ D) load, current, speed ═══════════════════════════════
def load_speed(d):
    speed = d["speed"].to_numpy() * STEP_DEG                 # °/s
    t = d["pico_s"].to_numpy()
    accel = np.full_like(speed, np.nan)                      # ±2-sample central difference
    accel[2:-2] = (speed[4:] - speed[:-4]) / (t[4:] - t[:-4])
    load = d["load"].to_numpy() / 10.0                       # %
    current = d["current"].to_numpy() * 6.5                  # mA
    is_moving = (d["moving"].to_numpy() == 1) & np.isfinite(accel)
    s = {"n_moving": int(is_moving.sum())}
    if s["n_moving"] < 20:
        return s, None
    h, y, a, cur = speed[is_moving], load[is_moving], accel[is_moving], current[is_moving]
    s["r_load_speed"] = float(np.corrcoef(y, h)[0, 1])
    s["r_current_speed"] = float(np.corrcoef(cur, np.abs(h))[0, 1])
    s["load_speed_slope"], s["load_speed_intercept"] = np.polyfit(h, y, 1)
    # multiple regression: value = b1·|speed| + b2·|accel| + c; standardized β shows which one dominates
    X = np.c_[np.abs(h), np.abs(a), np.ones(len(h))]
    for name, v in (("current", cur), ("load", np.abs(y))):
        c = np.linalg.lstsq(X, v, rcond=None)[0]
        r2 = 1 - np.sum((v - X @ c) ** 2) / np.sum((v - v.mean()) ** 2)
        beta = (c[0] * X[:, 0].std() / v.std(), c[1] * X[:, 1].std() / v.std())
        s[f"reg_{name}"] = (c[0], c[1], c[2], r2, beta[0], beta[1])
    return s, (h, y, cur)


def plot_load_speed(data, s, path):
    h, y, cur = data
    sel = np.random.default_rng(0).choice(len(h), size=min(len(h), 6000), replace=False)
    _style()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    ax1.scatter(h[sel], y[sel], s=6, color=BLUE, alpha=0.35, linewidths=0)
    xx = np.linspace(h.min(), h.max(), 2)
    ax1.plot(xx, s["load_speed_slope"] * xx + s["load_speed_intercept"], color="#191919", lw=1.5)
    ax1.set_title(f"Load – speed  (r = {s['r_load_speed']:.2f})")
    ax1.set_xlabel("speed (°/s)")
    ax1.set_ylabel("load (%)")
    ax2.scatter(np.abs(h[sel]), cur[sel], s=6, color=BLUE, alpha=0.35, linewidths=0)
    ax2.set_title(f"Current – |speed|  (r = {s['r_current_speed']:.2f})")
    ax2.set_xlabel("|speed| (°/s)")
    ax2.set_ylabel("current (mA)")
    fig.tight_layout()
    fig.savefig(path, dpi=200, facecolor="white")
    plt.close(fig)


# ═══════════════════════════════ E) sine sweep ═══════════════════════════════
def _fit_sine(t, y, w, t_ref):
    """y ≈ A·sin(w(t − t_ref) + φ) + c  →  (A, φ)"""
    x = w * (np.asarray(t) - t_ref)
    X = np.c_[np.sin(x), np.cos(x), np.ones(len(x))]
    c = np.linalg.lstsq(X, np.asarray(y, float), rcond=None)[0]
    return float(np.hypot(c[0], c[1])), float(np.arctan2(c[1], c[0]))


def _delay_ms(phi_before, phi_after, w):
    """Phase difference as a time delay in [0, one period). The phase is only known up to a full
    turn; the response cannot lead the command, so the causal value is used (valid while the true
    delay is shorter than one period; at 1.5 Hz: 392 ms < 667 ms)."""
    return (phi_before - phi_after) % (2 * np.pi) / w * 1000.0


def _sine_window(d, b):
    """Window of a sine section without its first period: (begin, end, commands, measurement mask)."""
    f = b["f"]
    begin, end = b["t0"] + 1.0 / f, b["t1"]
    if end is None or end - begin < 0.9 / f:
        return None
    ck = [(tc, h) for tc, h in b["commands"] if begin <= tc <= end]
    t = d["t"].to_numpy()
    m = (t >= begin) & (t <= end)
    if len(ck) < 10 or m.sum() < 10:
        return None
    return ck, m


def sine_analysis(d, sines):
    """Amplitude ratio and delays at each frequency (PC clock: command sent / measurement received)."""
    t = d["t"].to_numpy()
    rows = []
    for b in sines:
        win = _sine_window(d, b)
        if win is None:
            continue
        ck, m = win
        f, w = b["f"], 2 * np.pi * b["f"]
        tc, hc = zip(*ck)
        A_cmd, p_cmd = _fit_sine(tc, hc, w, b["t0"])
        _, p_prof = _fit_sine(t[m], d["target"].to_numpy()[m], w, b["t0"])
        A_pos, p_pos = _fit_sine(t[m], d["pos"].to_numpy()[m], w, b["t0"])
        ideal = b["center"] - b["amplitude"] * np.cos(w * (t[m] - b["t0"]))
        tracking = (d["pos"].to_numpy()[m] - ideal) * STEP_DEG
        rows.append({"f_hz": f, "cmd_amplitude_deg": A_cmd * STEP_DEG,
                     "amplitude_ratio": A_pos / A_cmd,
                     "amplitude_ratio_db": 20 * np.log10(A_pos / A_cmd),
                     "delay_cmd_profile_ms": _delay_ms(p_cmd, p_prof, w),
                     "delay_profile_pos_ms": _delay_ms(p_prof, p_pos, w),
                     "delay_cmd_pos_ms": _delay_ms(p_cmd, p_pos, w),
                     "tracking_error_rms_deg": float(np.sqrt(np.mean(tracking ** 2))),
                     "tracking_error_max_deg": float(np.max(np.abs(tracking))),
                     "cmd_hz": (len(ck) - 1) / (ck[-1][0] - ck[0][0])})
    return pd.DataFrame(rows)


def plot_sine(sn, path):
    _style()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    ax1.plot(sn["f_hz"], sn["amplitude_ratio"], color=BLUE, lw=2, marker="o", ms=6)
    ax1.axhline(1.0, color=TEXT2, lw=1)
    ax1.set_title("Amplitude ratio (measured position / command)")
    ax2.plot(sn["f_hz"], sn["delay_cmd_pos_ms"], color=BLUE, lw=2, marker="o", ms=6,
             label="command → position")
    ax2.plot(sn["f_hz"], sn["delay_profile_pos_ms"], color=ORANGE, lw=2, marker="s", ms=6,
             label="profile → position (motor only)")
    ax2.set_title("Delay (ms)")
    ax2.legend(frameon=False, fontsize=8)
    for a in (ax1, ax2):
        a.set_xscale("log")
        a.set_xlabel("frequency (Hz)")
        a.set_xticks(sn["f_hz"], [f"{f:g}" for f in sn["f_hz"]])
        a.minorticks_off()
    fig.tight_layout()
    fig.savefig(path, dpi=200, facecolor="white")
    plt.close(fig)


# ═══════════════════════════════ F) twin validation ═══════════════════════════════
def twin_validation(d, lines, labels):
    """Replays the twin from the command file (same code and rules as the live twin in bridge.py)."""
    t = d["t"].to_numpy()
    rp = replay(t, d["pos"].to_numpy(), lines)
    d["twin_offline"] = rp["prediction"]
    d["residual_offline"] = rp["residual"]
    mon = np.array(rp["monitoring"], bool)
    extra = {}
    if "twin_pos" in d.columns:                    # live twin recorded by the bridge
        diff = np.abs(d["twin_pos"].astype(float).to_numpy() - d["twin_offline"].to_numpy())
        if mon.any():
            extra["live_diff"] = (float(np.median(diff[mon])) * STEP_DEG,
                                  float(np.percentile(diff[mon], 99)) * STEP_DEG)
    section = pd.Series([section_name(m, f) for m, f in zip(labels["mode"], labels["sine_f"])])
    resid = np.asarray(rp["residual"])
    rows = []
    for name in pd.unique(section[mon & (section != "").to_numpy()]):
        s = mon & (section == name).to_numpy()
        if s.sum() < 20:
            continue
        x = resid[s]
        rows.append({"section": name, "samples": int(s.sum()),
                     "rms_deg": float(np.sqrt(np.mean(x ** 2))),
                     "p95_deg": float(np.percentile(np.abs(x), 95)),
                     "max_deg": float(np.max(np.abs(x)))})
    return pd.DataFrame(rows), extra, mon


def compare_sine_model(d, sines):
    """Measured and twin-predicted amplitude ratio and delay (command → position), and the twin error,
    on each sine frequency without its first period."""
    t = d["t"].to_numpy()
    rows = []
    for b in sines:
        win = _sine_window(d, b)
        if win is None:
            continue
        ck, m = win
        f, w = b["f"], 2 * np.pi * b["f"]
        tc, hc = zip(*ck)
        A_cmd, p_cmd = _fit_sine(tc, hc, w, b["t0"])
        A_pos, p_pos = _fit_sine(t[m], d["pos"].to_numpy()[m], w, b["t0"])
        A_twin, p_twin = _fit_sine(t[m], d["twin_offline"].to_numpy()[m], w, b["t0"])
        err = d["residual_offline"].to_numpy()[m]
        rows.append({"f_hz": f,
                     "amplitude_ratio_measured": A_pos / A_cmd,
                     "amplitude_ratio_model": A_twin / A_cmd,
                     "delay_measured_ms": _delay_ms(p_cmd, p_pos, w),
                     "delay_model_ms": _delay_ms(p_cmd, p_twin, w),
                     "twin_error_rms_deg": float(np.sqrt(np.mean(err ** 2))),
                     "twin_error_max_deg": float(np.max(np.abs(err)))})
    return pd.DataFrame(rows)


def plot_sine_model(sm, path):
    _style()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    ax1.plot(sm["f_hz"], sm["amplitude_ratio_measured"], color=BLUE, lw=2, marker="o", ms=6,
             label="measured")
    ax1.plot(sm["f_hz"], sm["amplitude_ratio_model"], color=ORANGE, lw=2, ls="--", marker="s",
             ms=5, label="twin (commands only)")
    ax1.axhline(1.0, color=TEXT2, lw=1)
    ax1.set_title("Amplitude ratio (position / command)")
    ax2.plot(sm["f_hz"], sm["delay_measured_ms"], color=BLUE, lw=2, marker="o", ms=6,
             label="measured")
    ax2.plot(sm["f_hz"], sm["delay_model_ms"], color=ORANGE, lw=2, ls="--", marker="s",
             ms=5, label="twin")
    ax2.set_title("Delay, command → position (ms)")
    for a in (ax1, ax2):
        a.set_xscale("log")
        a.set_xlabel("frequency (Hz)")
        a.set_xticks(sm["f_hz"], [f"{f:g}" for f in sm["f_hz"]])
        a.minorticks_off()
        a.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=200, facecolor="white")
    plt.close(fig)


# ═══════════════════════════════ report ═══════════════════════════════
def report(path):
    path = Path(path)
    d = read_measurements(path)
    lines = command_lines(path.with_name(path.stem + "_commands.csv"))
    steps, sines = read_commands(lines)
    labels = time_labels(d, lines)
    out = []
    p = out.append
    p(f"ANALYSIS: {path.name}")
    p("=" * 72)

    # A
    s = data_pipeline(d)
    p("\nA) DATA PIPELINE")
    p(f"  duration {s['duration_s']:.1f} s, {s['samples']} samples, mean {s['hz']:.2f} Hz")
    if len(s["periods"]) > 1:
        p("  sampling periods: " + ", ".join(f"{k:.0f} ms ({v * 100:.0f}%)" for k, v in s["periods"])
          + f"; lost samples: {s['lost']}")
    else:
        p(f"  sampling period {s['period_ms'][0]:.3f} ± {s['period_ms'][1]:.3f} ms, "
          f"lost samples: {s['lost']}")
    p(f"  servo read time (bus): median {s['read_us'][0]:.0f} µs, 99% {s['read_us'][1]:.0f} µs")
    p(f"  PC–Pico clock drift: {s['clock_drift_ppm']:+.1f} ppm")
    e = s["extra_delay_ms"]
    p(f"  extra delay reaching the PC (relative to the best case): median {e[0]:.1f} ms, "
      f"95% {e[1]:.1f} ms, 99% {e[2]:.1f} ms")
    if e[0] > 2.0:
        p("  WARNING: the measurement lines reached the PC late (median above 2 ms). The PC time stamps\n"
          "  are disturbed, so the timing results (C: delays, F: twin errors) are not reliable.\n"
          "  Repeat the recording.")
    p(f"  RoboDK update rate: {s['robodk_hz']:.1f} Hz")
    if "robodk_ms" in s:
        r, m = s["robodk_ms"], s["robodk_latency_ms"]
        p(f"  RoboDK setJoints time: median {r[0]:.2f} ms, 95% {r[1]:.2f} ms, 99% {r[2]:.2f} ms")
        p(f"  line arrival → RoboDK updated: median {m[0]:.2f} ms, 99% {m[2]:.2f} ms")

    # B
    moves = extract_moves(d, steps) if any(st[1] is not None for st in steps) else pd.DataFrame()
    p("\nB) STEP MOVES")
    if moves.empty:
        p("  No step moves in this recording.")
    else:
        moves.to_csv(path.with_name(path.stem + "_moves.csv"), index=False)
        p(f"  {len(moves)} moves: " + ", ".join(f"{k} {v}" for k, v in
                                               moves["status"].value_counts().items()))
        ok = moves[moves["status"] == "ok"]
        resp = ok["response_ms"].dropna()
        if len(resp):
            p(f"  response (command → first movement seen on the PC): median {resp.median():.0f} ms, "
              f"min {resp.min():.0f}, max {resp.max():.0f}")
        p("  Steady-state error by approach direction (1 step = 0.088°):")
        out.extend(summary_by_direction(ok))

    # C
    random_mask = (labels["mode"] == "random").to_numpy()
    p("\nC) PARAMETER IDENTIFICATION (random step test)")
    if not random_mask.any():
        p("  No random step test in this recording.")
    else:
        fits = profile_fits(d, steps)
        kv = (fits["v_fit"] / fits["speed"]).dropna()
        p(f"  speed scale: profile speed / commanded speed, constant-speed phase: median {kv.median():.3f} "
          f"(n = {len(kv)})")
        low = fits[fits["accel"] <= ACCEL_SETTING_MAX].dropna(subset=["a_fit"])
        ka = low["a_fit"] / (low["accel"] * 100.0)
        p(f"  acceleration scale: profile acceleration / (100 × accel), accel ≤ {ACCEL_SETTING_MAX}: "
          f"median {ka.median():.3f} (n = {len(ka)})")
        for acc, g in low.groupby("accel"):
            p(f"    accel {acc:3d}: requested {acc * 100:5d}, applied median {g['a_fit'].median():6.0f} "
              f"steps/s² (n = {len(g)})")
        high = fits[fits["accel"] > ACCEL_SETTING_MAX].dropna(subset=["a_fit"])
        for acc, g in high.groupby("accel"):
            p(f"    accel {acc:3d}: requested {acc * 100:5d}, applied median {g['a_fit'].median():6.0f} "
              f"steps/s² (n = {len(g)}, range {g['a_fit'].min():.0f}–{g['a_fit'].max():.0f}): ceiling")
        sw = parameter_sweeps(d, lines, random_mask)
        sw.to_csv(path.with_name(path.stem + "_parameters.csv"), index=False)
        p("  One-at-a-time sweeps (the other parameters at their model values); RMS in degrees:")
        units = {"cmd_delay": ("ms", 1000), "motor_delay": ("ms", 1000),
                 "start_speed": ("steps/s", 1), "accel_limit": ("steps/s²", 1)}
        for name, g in sw.groupby("parameter", sort=False):
            crit = g["criterion"].iloc[0]
            col = "position_rms_deg" if crit == "position" else "profile_rms_deg"
            unit, k = units[name]
            best = g.loc[g[col].idxmin()]
            p(f"    {name:12s} best {best['value'] * k:6.0f} {unit:8s} ({crit} RMS {best[col]:.3f}°);  "
              + "  ".join(f"{v * k:.0f}: {r:.3f}" for v, r in zip(g["value"], g[col])))
        p(f"  model values: cmd_delay {twin_model.CMD_DELAY_S * 1000:.0f} ms, start_speed "
          f"{twin_model.START_SPEED:.0f} steps/s, motor_delay {twin_model.MOTOR_DELAY_S * 1000:.0f} ms, "
          f"accel_limit {twin_model.ACCEL_LIMIT:.0f} steps/s², speed scale {twin_model.SPEED_SCALE}, "
          f"accel scale {twin_model.ACCEL_SCALE}, dead band {twin_model.DEADBAND:.0f} step")

    # D
    s, data = load_speed(d)
    p("\nD) LOAD, CURRENT, SPEED AND ACCELERATION (samples while moving)")
    if data is None:
        p("  Not enough samples while moving.")
    else:
        p(f"  samples: {s['n_moving']};  load–speed r = {s['r_load_speed']:.3f};  "
          f"current–|speed| r = {s['r_current_speed']:.3f}")
        for name, unit in (("current", "mA"), ("load", "%")):
            b1, b2, c, r2, z1, z2 = s[f"reg_{name}"]
            label = "current" if name == "current" else "|load|"
            p(f"  {label:7s} = {b1:.3f}·|speed| {b2:+.4f}·|accel| {c:+.1f} {unit}   R² = {r2:.3f}   "
              f"std β: speed {z1:.2f}, accel {z2:.2f}   (speed °/s, accel °/s²)")
        plot_load_speed(data, s, path.with_name(path.stem + "_load_speed.png"))

    # E
    p("\nE) SINE SWEEP (measured frequency response; first period of each frequency discarded)")
    sn = sine_analysis(d, sines) if sines else pd.DataFrame()
    if sn.empty:
        p("  No sine sweep in this recording.")
    else:
        sn.to_csv(path.with_name(path.stem + "_sine.csv"), index=False)
        p(f"  amplitude ±{sn['cmd_amplitude_deg'].iloc[0]:.1f}°, command rate ~{sn['cmd_hz'].median():.0f} Hz")
        p(f"  {'f (Hz)':>7} {'ampl. ratio':>18} {'cmd→profile':>12} {'profile→pos':>12} "
          f"{'cmd→pos':>10} {'track RMS':>10} {'track max':>10}")
        for _, r in sn.iterrows():
            p(f"  {r['f_hz']:7.2f} {r['amplitude_ratio']:7.3f} ({r['amplitude_ratio_db']:+5.1f} dB)"
              f"{r['delay_cmd_profile_ms']:9.1f} ms {r['delay_profile_pos_ms']:9.1f} ms "
              f"{r['delay_cmd_pos_ms']:7.1f} ms {r['tracking_error_rms_deg']:8.2f}° "
              f"{r['tracking_error_max_deg']:8.2f}°")
        plot_sine(sn, path.with_name(path.stem + "_sine.png"))

    # F
    p("\nF) TWIN VALIDATION (the twin sees only the commands)")
    if not any(c.upper().startswith("G,") for _, c in lines):
        p("  No G commands in this recording.")
    else:
        table, extra, mon = twin_validation(d, lines, labels)
        if "live_diff" in extra:
            p(f"  live twin (bridge) vs. offline replay: median {extra['live_diff'][0]:.4f}°, "
              f"99% {extra['live_diff'][1]:.4f}°")
        if table.empty:
            p("  No section with monitoring on (torque was off).")
        else:
            table.to_csv(path.with_name(path.stem + "_twin_validation.csv"), index=False)
            p("  Whole sections (sine sections include their first period):")
            p(f"  {'section':22s} {'samples':>7} {'RMS':>7} {'95%':>7} {'max':>7}")
            for _, r in table.iterrows():
                p(f"  {r['section']:22s} {r['samples']:7d} {r['rms_deg']:6.2f}° {r['p95_deg']:6.2f}° "
                  f"{r['max_deg']:6.2f}°")
        if sines:
            sm = compare_sine_model(d, sines)
            if len(sm):
                sm.to_csv(path.with_name(path.stem + "_sine_model.csv"), index=False)
                p("  Sine sweep, first period discarded: measured vs. twin")
                p(f"  {'f (Hz)':>7} {'ampl. meas.':>12} {'ampl. twin':>11} {'delay meas.':>12} "
                  f"{'delay twin':>11} {'twin RMS':>9} {'twin max':>9}")
                for _, r in sm.iterrows():
                    p(f"  {r['f_hz']:7.2f} {r['amplitude_ratio_measured']:12.3f} "
                      f"{r['amplitude_ratio_model']:11.3f} {r['delay_measured_ms']:9.1f} ms "
                      f"{r['delay_model_ms']:8.1f} ms {r['twin_error_rms_deg']:8.2f}° "
                      f"{r['twin_error_max_deg']:8.2f}°")
                plot_sine_model(sm, path.with_name(path.stem + "_sine_model.png"))

    text = "\n".join(out)
    print(text)
    path.with_name(path.stem + "_analysis.txt").write_text(text + "\n", encoding="utf-8")


def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else newest_recording()
    if path is None or not path.exists():
        raise SystemExit("No recording found. Usage: python analysis.py <recording.csv>")
    report(path)


if __name__ == "__main__":
    main()
