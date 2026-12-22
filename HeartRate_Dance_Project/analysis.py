"""
analysis.py -- per-trial metrics, computed automatically when a trial ends.

  steady    mean and standard deviation over the second half of the hold
  step      for the rise (base -> step) and the fall (step -> base):
              delay  = time from the HR step until the response reaches 10 % of its change
              rise / fall = 10 % -> 90 % time,  t50, settling time (within 5 %), overshoot
  ramp      measured rate of the corset and arm during the ramp vs the rate asked for,
            lag (time shift that best lines up the response with its target), tracking error
  exercise  lag and tracking error, as for ramps

Responses analysed: corset position (deg), arm speed (rpm), maximum force (N).
"""

import csv
from pathlib import Path

import numpy as np

# force uses the unfiltered column: a moving average would add its own delay to the timing metrics
RESPONSES = {"corset": "corset_pos_deg", "arm": "arm_speed_rpm", "force": "force_max_raw_N"}
TARGETS = {"corset": "corset_target_deg", "arm": "arm_target_rpm"}


def _smooth(y, n=5):
    if len(y) < n:
        return y
    pad = np.pad(y, (n // 2, n // 2), mode="edge")
    return np.array([np.nanmedian(pad[i:i + n]) for i in range(len(y))])


def _median(t, y, a, b):
    m = (t >= a) & (t < b) & np.isfinite(y)
    return float(np.median(y[m])) if m.any() else float("nan")


def _edge(t, y, t0, t1, ya, yb):
    """Time characteristics of one transition from ya to yb starting at t0 (window to t1)."""
    d = yb - ya
    if not np.isfinite(d) or abs(d) < 1e-6 or abs(d) < 0.02 * (abs(ya) + abs(yb) + 1e-9):
        return {"change": d}
    m = (t >= t0) & (t <= t1)
    tt, frac = t[m], (y[m] - ya) / d

    def first(level):
        idx = np.nonzero(frac >= level)[0]
        return float(tt[idx[0]] - t0) if len(idx) else float("nan")
    t10, t50, t90 = first(0.1), first(0.5), first(0.9)
    out_band = np.nonzero(np.abs(frac - 1) > 0.05)[0]
    settle = float(tt[out_band[-1]] - t0) if len(out_band) and out_band[-1] < len(tt) - 1 else float("nan")
    return {"change": d, "delay_s": t10, "t50_s": t50, "rise_s": t90 - t10, "settle_5pct_s": settle,
            "overshoot_pct": max(0.0, float(np.nanmax(frac)) - 1) * 100 if len(frac) else float("nan")}


def _lag(t, y, target, max_lag=15.0, step=0.05):
    m = np.isfinite(y) & np.isfinite(target)
    t, y, target = t[m], y[m], target[m]
    if len(t) < 20 or np.ptp(target) < 1e-6:
        return {}
    best = None
    for lag in np.arange(0, max_lag + step, step):
        shifted = np.interp(t - lag, t, target)
        keep = t - lag >= t[0]
        if keep.sum() < 10:
            break
        rms = float(np.sqrt(np.mean((y[keep] - shifted[keep]) ** 2)))
        if best is None or rms < best[1]:
            best = (lag, rms)
    return {"lag_s": float(best[0]), "rms_err_at_lag": best[1],
            "max_err": float(np.max(np.abs(y - target)))}


def _corr_lag(t, y, x, max_lag=20.0, step=0.1):
    """Lag that maximises the correlation of y(t) with x(t - lag) (for force vs heart rate)."""
    m = np.isfinite(y) & np.isfinite(x)
    t, y, x = t[m], y[m], x[m]
    if len(t) < 20 or np.std(x) < 1e-9 or np.std(y) < 1e-9:
        return {}
    best = None
    for lag in np.arange(0, max_lag + step, step):
        keep = t - lag >= t[0]
        if keep.sum() < 10:
            break
        r = np.corrcoef(y[keep], np.interp(t[keep] - lag, t, x))[0, 1]
        if best is None or r > best[1]:
            best = (lag, r)
    return {"lag_s": float(best[0]), "corr": float(best[1])}


def _rate(t, y, a, b):
    m = (t >= a) & (t <= b) & np.isfinite(y)
    if m.sum() < 5:
        return float("nan")
    return float(np.polyfit(t[m], y[m], 1)[0])


def analyze(trial, d, s):
    t = d["t_s"]
    keep = t >= 0
    d = {k: v[keep] for k, v in d.items()}
    t = d["t_s"]
    dur = trial.duration
    p = trial.params
    out = {}
    ys = {k: _smooth(d[c]) for k, c in RESPONSES.items()}

    if trial.kind == "steady":
        for k, y in ys.items():
            m = (t >= dur / 2) & np.isfinite(y)
            out[k] = {"mean": float(np.mean(y[m])) if m.any() else float("nan"),
                      "std": float(np.std(y[m])) if m.any() else float("nan")}
        out["hr"] = {"mean": float(np.nanmean(d["hr_set_bpm"][t >= dur / 2]))}

    elif trial.kind == "step":
        t_on, t_off = p["pre_s"], p["pre_s"] + p["hold_s"]
        for k, y in ys.items():
            y0 = _median(t, y, max(0, t_on - 5), t_on)
            y1 = _median(t, y, t_off - 5, t_off)
            y2 = _median(t, y, dur - 5, dur + 1)
            out[k] = {"base": y0, "high": y1, "end": y2,
                      "up": _edge(t, y, t_on, t_off, y0, y1),
                      "down": _edge(t, y, t_off, dur, y1, y2)}

    elif trial.kind.startswith("ramp"):
        a, b = p["pre_s"], p["pre_s"] + p["ramp_s"]
        mid_a, mid_b = a + 0.2 * (b - a), a + 0.8 * (b - a)
        for k in ("corset", "arm"):
            out[k] = {"rate_target_per_s": _rate(t, d[TARGETS[k]], mid_a, mid_b),
                      "rate_measured_per_s": _rate(t, ys[k], mid_a, mid_b),
                      **_lag(t, ys[k], d[TARGETS[k]])}
        out["force"] = {"rate_measured_per_s": _rate(t, ys["force"], mid_a, mid_b),
                        **_corr_lag(t, ys["force"], d["hr_set_bpm"])}

    else:  # exercise and anything else
        for k in ("corset", "arm"):
            out[k] = _lag(t, ys[k], d[TARGETS[k]])
        out["force"] = {"peak": float(np.nanmax(ys["force"])) if np.isfinite(ys["force"]).any() else float("nan"),
                        **_corr_lag(t, ys["force"], d["hr_set_bpm"])}

    fmax = d["force_max_raw_N"]
    out["force_peak_N"] = float(np.nanmax(fmax)) if np.isfinite(fmax).any() else float("nan")
    out["samples"] = int(len(t))
    return out


def flat(metrics, prefix=""):
    out = {}
    for k, v in (metrics or {}).items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flat(v, key + "."))
        elif isinstance(v, float):
            out[key] = round(v, 3) if np.isfinite(v) else None
        else:
            out[key] = v
    return out


def append_summary(path: Path, row: dict):
    """One line per trial, all days, in data/summary.csv (columns grow as needed)."""
    rows, fields = [], []
    if path.exists():
        with open(path, newline="") as f:
            r = csv.DictReader(f)
            fields = list(r.fieldnames or [])
            rows = list(r)
    for k in row:
        if k not in fields:
            fields.append(k)
    rows.append(row)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
