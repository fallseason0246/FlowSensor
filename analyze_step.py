#!/usr/bin/env python3
"""
analyze_step.py - offline analysis of step_response.py runs (numpy only, runs on the Pi or a PC).

For every PWM step it fits a first-order-plus-dead-time model
    y(t) = y0 + (y1 - y0) * (1 - exp(-(t - theta) / tau)),  t >= theta
by least squares (grid search, no scipy), twice:
    fir : the q_fir column = what the controller sees (theta includes the FIR window delay)
    raw : pulse-by-pulse flow from the edges file (or, if that file is missing, edges
          recovered from where q_raw changes; 1 ms resolution, marked "recon")
Steps that start from standstill or from a segment with no pulses are reported but not
used in the summary. Per pump, the script prints mean theta / tau, the largest gain and
SIMC PI settings (tau_c = 2*theta).

Usage:
  python3 analyze_step.py 20261130_214112=cold 20261130_214759=hot 20261130_213933=cold
  python3 analyze_step.py 20261130_214759            # label read from step_gpio_<run>.json if present, else "?"
  python3 analyze_step.py ... --no-plot
Output (data/):
  step_summary.csv          one row per step (rewritten on each run of this script)
  step_fit_<run>.png        flow + fitted curves + duty, per run (needs matplotlib)
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent / "data"
STEADY_FRAC = 0.4          # last 40 % of a segment = steady state
TH_GRID = np.arange(0.0, 0.401, 0.002)
TAU_GRID = np.exp(np.linspace(np.log(0.02), np.log(1.5), 160))


def fopdt(x, th, tau, y0, y1):
    return np.where(x < th, y0, y0 + (y1 - y0) * (1 - np.exp(-(x - th) / tau)))


def fit(x, y, y0, y1):
    """Least-squares grid search over theta, tau with y0, y1 fixed. Returns theta, tau, rms."""
    best = (np.inf, 0, 0)
    dy = y1 - y0
    for th in TH_GRID:
        s = np.clip(x - th, 0, None)[None, :]
        pred = y0 + dy * (1 - np.exp(-s / TAU_GRID[:, None]))
        pred[:, x < th] = y0
        err = ((pred - y[None, :]) ** 2).mean(axis=1)
        i = err.argmin()
        if err[i] < best[0]:
            best = (err[i], th, TAU_GRID[i])
    return best[1], best[2], float(np.sqrt(best[0]))


def run_prefix(run):
    """'20261130_214759' -> 'gpio_20261130_214759'; 'sim_hot' / 'gpio_...' are kept."""
    run = run.replace("step_edges_", "").replace("step_", "").replace(".csv", "")
    if (DATA / f"step_{run}.csv").exists():
        return run
    return f"gpio_{run}"


def load_run(run):
    pre = run_prefix(run)
    f = DATA / f"step_{pre}.csv"
    if not f.exists() or f.stat().st_size == 0:
        sys.exit(f"missing or empty: {f}")
    d = np.genfromtxt(f, delimiter=",", names=True)
    t, duty, seg = d["t_s"], d["duty_pct"], d["segment"].astype(int)
    qr, qf = d["q_raw_mlmin"], d["q_fir_mlmin"]
    ef = DATA / f"step_edges_{pre}.csv"
    src = "edges"
    if ef.exists() and ef.stat().st_size > 20:
        e = np.genfromtxt(ef, delimiter=",", names=True)
        te = np.atleast_1d(e["t_s"])[np.atleast_1d(e["accepted"]) == 1]
    else:
        src = "recon"
        te = t[np.nonzero(np.diff(qr) != 0)[0] + 1]
    segs = []
    for s in np.unique(seg):
        m = seg == s
        segs.append((t[m][0], t[m][-1], float(duty[m][0])))
    return dict(t=t, duty=duty, qf=qf, te=te, src=src, segs=segs,
                rejected=int(d["rejected_total"][-1]),
                lag_max_ms=float(d["loop_lag_us"].max() / 1000) if "loop_lag_us" in d.dtype.names else 0.0)


def analyze(run, pump):
    r = load_run(run)
    t, qf, te, segs = r["t"], r["qf"], r["te"], r["segs"]
    tm = (te[1:] + te[:-1]) / 2
    fr = 1 / np.diff(te) if len(te) > 1 else np.array([])      # raw pulse frequency, Hz

    def steady(a, b):
        lo = b - STEADY_FRAC * (b - a)
        mq = (t >= lo) & (t <= b)
        mf = (tm >= lo) & (tm <= b)
        return qf[mq].mean(), (fr[mf].mean() if mf.any() else 0.0)

    rows, curves = [], []
    for i in range(1, len(segs)):
        a, b, d1 = segs[i]
        d0 = segs[i - 1][2]
        q0, f0 = steady(*segs[i - 1][:2])
        q1, f1 = steady(a, b)
        row = dict(run=run, pump=pump, step=i + 1, duty_from=d0, duty_to=d1,
                   q_from=round(q0, 1), q_to=round(q1, 1),
                   gain=round((q1 - q0) / (d1 - d0), 3) if d1 != d0 else "",
                   theta_fir="", tau_fir="", rms_fir="", theta_raw="", tau_raw="",
                   raw_src=r["src"], use=1, note="")
        if q0 < 1 or f0 < 1:
            row.update(use=0, note="previous segment had no flow (start-up), not used")
        elif abs(q1 - q0) < 10:
            row.update(use=0, note="change < 10 mL/min, not fitted")
        else:
            m = (t >= a) & (t <= b)
            th, tau, rms = fit(t[m] - a, qf[m], q0, q1)
            row.update(theta_fir=round(th, 3), tau_fir=round(tau, 3), rms_fir=round(rms, 1))
            mr = (tm >= a) & (tm <= b)
            if mr.sum() > 10:
                th2, tau2, _ = fit(tm[mr] - a, fr[mr], f0, f1)
                row.update(theta_raw=round(th2, 3), tau_raw=round(tau2, 3))
            curves.append((a, b, th, tau, q0, q1))
        rows.append(row)
    return r, rows, curves


def simc(kp, th, tau, tc_factor=2.0):
    tc = tc_factor * th
    kc = tau / (kp * (tc + th))
    ti = min(tau, 4 * (tc + th))
    return kc, ti


def plot(run, pump, r, curves):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed, skipping plot")
        return None
    t, qf, te = r["t"], r["qf"], r["te"]
    tm = (te[1:] + te[:-1]) / 2
    fig, ax = plt.subplots(figsize=(12, 5.5))
    if len(te) > 1:
        k_eff = np.median(qf[qf > 0]) / np.median(1 / np.diff(te)) if (qf > 0).any() else 1
        ax.plot(tm, k_eff / np.diff(te), color="#9aa5b1", lw=0.6, label=f"raw pulse flow ({r['src']})")
    ax.plot(t, qf, color="#1f6feb", lw=1.6, label="q_fir (controller view)")
    for a, b, th, tau, q0, q1 in curves:
        x = np.linspace(0, b - a, 400)
        ax.plot(a + x, fopdt(x, th, tau, q0, q1), color="#d1242f", lw=1.2, ls="--")
        ax.annotate(f"θ={th:.2f}\nτ={tau:.2f}", (a + th + tau, q0 + 0.632 * (q1 - q0)),
                    xytext=(6, 0), textcoords="offset points", fontsize=8, color="#d1242f")
    ax.plot([], [], color="#d1242f", ls="--", label="FOPDT fit")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Flow (mL/min)")
    ax.grid(alpha=0.3)
    ax2 = ax.twinx()
    ax2.step(t, r["duty"], where="post", color="#f59e0b", lw=1.0, label="PWM duty")
    ax2.set_ylim(0, 105)
    ax2.set_ylabel("Duty (%)")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8)
    ax.set_title(f"Step response {run}  pump={pump}")
    fig.tight_layout()
    png = DATA / f"step_fit_{run_prefix(run).replace('gpio_', '')}.png"
    fig.savefig(png, dpi=130)
    plt.close(fig)
    return png


def main():
    ap = argparse.ArgumentParser(description="offline FOPDT fit of step_response.py runs")
    ap.add_argument("runs", nargs="+", help="RUN or RUN=pump, e.g. 20261130_214112=cold")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    all_rows = []
    for spec in args.runs:
        run, _, pump = spec.partition("=")
        run = run.replace("step_gpio_", "").replace("step_", "").replace(".csv", "")
        meta = DATA / f"step_{run_prefix(run)}.json"
        if not pump and meta.exists():
            pump = json.loads(meta.read_text(encoding="utf-8")).get("sensor", "")
        pump = pump or "?"
        r, rows, curves = analyze(run, pump)
        all_rows += rows
        print(f"\n== {run}  pump={pump}  raw from {r['src']}  rejected={r['rejected']}  "
              f"max loop lag={r['lag_max_ms']:.1f} ms")
        print(f"{'step':>4} {'PWM':>9} {'Q mL/min':>15} {'gain':>6} {'θ_fir':>6} {'τ_fir':>6} "
              f"{'θ_raw':>6} {'τ_raw':>6}  note")
        for w in rows:
            print(f"{w['step']:>4} {w['duty_from']:>4g}→{w['duty_to']:<4g} "
                  f"{w['q_from']:>6}→{w['q_to']:<7} {w['gain']!s:>6} {w['theta_fir']!s:>6} "
                  f"{w['tau_fir']!s:>6} {w['theta_raw']!s:>6} {w['tau_raw']!s:>6}  {w['note']}")
        if not args.no_plot:
            png = plot(run, pump, r, curves)
            if png:
                print(f"plot: data/{png.name}")

    out = DATA / "step_summary.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    print(f"\nwrote data/{out.name} ({len(all_rows)} rows)")

    print("\n== per pump (steps with use=1)")
    for pump in sorted({w["pump"] for w in all_rows}):
        u = [w for w in all_rows if w["pump"] == pump and w["use"] == 1]
        if not u:
            continue
        th = np.array([w["theta_fir"] for w in u], float)
        tau = np.array([w["tau_fir"] for w in u], float)
        g = np.array([abs(w["gain"]) for w in u], float)
        kp, thd, taud = g.max(), max(th.mean(), np.percentile(th, 75)), tau.mean()
        kc, ti = simc(kp, thd, taud)
        kc_fast, _ = simc(kp, thd, taud, 1.0)
        print(f"{pump:>5}: n={len(u)}  θ_fir {th.mean():.3f}±{th.std(ddof=1) if len(th) > 1 else 0:.3f} s  "
              f"τ_fir {tau.mean():.3f}±{tau.std(ddof=1) if len(tau) > 1 else 0:.3f} s  "
              f"gain {g.min():.2f}–{g.max():.2f} mL/min/%")
        print(f"       SIMC (Kp={kp:.2f}, θ={thd:.3f}, τ={taud:.3f}): "
              f"Kc={kc:.3f} %/(mL/min), Ti={ti:.3f} s   [faster, τc=θ: Kc={kc_fast:.3f}]")


if __name__ == "__main__":
    main()
