# deviation_analysis.py — Deviation threshold, false alarms and injected deviations
#
# Uses only the two recordings in ../data and the twin in twin_model.py. No new measurement.
#
#   A) Joint scan of the command delay and the motor delay (Session 1)
#   B) Deviation threshold from Session 1, false alarms on Session 2
#   C) Detection of deviations added to the Session 2 recording by calculation
#
# Threshold: E(t) = E0 + KT * |speed expected by the model|
#   An alarm starts when |residual| stays above E(t) for ON_S
#   and ends when |residual| stays below E(t) / 2 for OFF_S.
#
# C does not create a fault on the servo. The recorded position is changed in the computer:
#   offset : a constant angle is added from a chosen moment on (both directions)
#   stuck  : the position keeps its value at the chosen moment (a blocked output shaft)
# The twin's estimate is not changed. A deviation counts as detected if an alarm starts within WINDOW_S.
#
# Run from the pc folder:  python deviation_analysis.py

from pathlib import Path

import numpy as np
import pandas as pd

import twin_model

E0_DEG   = 1.0      # threshold at rest, degrees
KT_S     = 0.01     # time margin, s
ON_S     = 0.15     # time above the threshold before the alarm starts, s
OFF_S    = 0.50     # time below half the threshold before the alarm ends, s
WINDOW_S = 3.0      # time allowed for detection, s
OFFSETS_DEG = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 5.0)
STARTS_PER_FREQ = 50
SEED = 1
INJECT_FREQS = ("0.1", "0.2", "0.3", "0.5")
ALL_FREQS = ("0.1", "0.2", "0.3", "0.5", "0.7", "1.0", "1.5")

DATA = Path(__file__).resolve().parent.parent / "data"
SESSION_1 = DATA / "session_1" / "session_1_twin_20261205_212028"
SESSION_2 = DATA / "session_2" / "session_2_twin_20261205_214945"
DEG = twin_model.STEP_DEG


def load(base):
    m = pd.read_csv(f"{base}.csv")
    c = pd.read_csv(f"{base}_commands.csv")
    c["command"] = c["command"].astype(str)
    return m, c


def marker(c, text):
    return c.pc_perf_s[c.command.str.startswith(text)].iloc[0]


def replay(m, c, **params):
    r = twin_model.replay(m.pc_perf_s.to_numpy(), m.pos.to_numpy(),
                          list(zip(c.pc_perf_s, c.command)), **params)
    return {k: np.array(v) for k, v in r.items()}


def threshold(speed_steps_s):
    return E0_DEG + KT_S * np.abs(speed_steps_s) * DEG


def alarm_starts(t, residual, limit):
    """Moments at which an alarm starts."""
    alarm, above, below, starts = False, None, None, []
    for ti, r, e in zip(t, np.abs(residual), limit):
        if not alarm:
            above = (ti if above is None else above) if r > e else None
            if above is not None and ti - above >= ON_S:
                alarm, below = True, None
                starts.append(ti)
        else:
            below = (ti if below is None else below) if r < e / 2 else None
            if below is not None and ti - below >= OFF_S:
                alarm, above = False, None
    return starts


def delay_scan(m, c):
    t = m.pc_perf_s.to_numpy()
    w = (t >= marker(c, "#SCENARIO_START")) & (t <= marker(c, "#SCENARIO_END"))
    rows = []
    for cmd in range(0, 11):
        for motor in range(32, 48):
            r = replay(m, c, cmd_delay=cmd / 1000, motor_delay=motor / 1000)
            k = w & r["monitoring"]
            rows.append((cmd, motor, np.sqrt(np.mean(r["residual"][k] ** 2)),
                         np.sqrt(np.mean(((r["profile"] - m.target.to_numpy())[k] * DEG) ** 2))))
    g = pd.DataFrame(rows, columns=["cmd_delay_ms", "motor_delay_ms", "position_rms_deg", "profile_rms_deg"])
    best = g.loc[g.groupby("cmd_delay_ms").position_rms_deg.idxmin()].copy()
    best["sum_ms"] = best.cmd_delay_ms + best.motor_delay_ms
    return best


def main():
    m1, c1 = load(SESSION_1)
    m2, c2 = load(SESSION_2)

    print("A) JOINT DELAY SCAN, SESSION 1 (best motor delay for each command delay)")
    print(delay_scan(m1, c1).round(3).to_string(index=False))

    print("\nB) THRESHOLD AND FALSE ALARMS")
    r1, t1 = replay(m1, c1), m1.pc_perf_s.to_numpy()
    w = (t1 >= marker(c1, "#SCENARIO_START")) & (t1 <= marker(c1, "#SCENARIO_END")) & r1["monitoring"]
    print(f"  Session 1: largest residual {np.abs(r1['residual'][w]).max():.2f} deg, "
          f"alarms {len(alarm_starts(t1[w], r1['residual'][w], threshold(r1['speed'][w])))}")
    r2, t2 = replay(m2, c2), m2.pc_perf_s.to_numpy()
    part = {}
    for f in ALL_FREQS:
        a, b = marker(c2, f"#SINE_START f={f} "), marker(c2, f"#SINE_END f={f}")
        w = (t2 >= a) & (t2 <= b) & r2["monitoring"]
        part[f] = (a, b)
        e = threshold(r2["speed"][w])
        print(f"  Session 2, {f} Hz: largest residual {np.abs(r2['residual'][w]).max():.2f} deg, "
              f"threshold {e.min():.2f}-{e.max():.2f} deg, false alarms {len(alarm_starts(t2[w], r2['residual'][w], e))}")

    print("\nC) DEVIATIONS ADDED BY CALCULATION, SESSION 2")
    rng, rows, pos = np.random.default_rng(SEED), [], m2.pos.to_numpy()
    for f in INJECT_FREQS:
        for start in rng.uniform(part[f][0], part[f][1] - WINDOW_S, STARTS_PER_FREQ):
            w = (t2 >= start) & (t2 < start + WINDOW_S)
            t, res, e = t2[w], r2["residual"][w], threshold(r2["speed"][w])
            cases = [("offset", s * d, res + s * d) for d in OFFSETS_DEG for s in (1, -1)]
            cases.append(("stuck", np.nan, (pos[w][0] - r2["prediction"][w]) * DEG))
            for kind, size, changed in cases:
                a = alarm_starts(t, changed, e)
                rows.append((f, kind, abs(size), np.sign(size), a[0] - start if a else np.nan))
    d = pd.DataFrame(rows, columns=["freq_hz", "kind", "size_deg", "direction", "detection_s"])
    d["detected"] = d.detection_s.notna()
    agg = dict(trials=("detected", "size"), detected_pct=("detected", lambda x: 100 * x.mean()),
               median_s=("detection_s", "median"), longest_s=("detection_s", "max"))
    print(d.groupby(["kind", "size_deg"], dropna=False).agg(**agg).round(2).to_string())
    print(d.groupby(["kind", "size_deg", "freq_hz"], dropna=False).agg(**agg).round(2).to_string())


if __name__ == "__main__":
    main()
