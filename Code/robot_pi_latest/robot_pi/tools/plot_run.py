#!/usr/bin/env python3
"""plot_run.py - turn a robot run log (logs/run_*.csv) into report figures.

Usage (from the robot_pi folder):
    python3 tools/plot_run.py                    # newest log in logs/
    python3 tools/plot_run.py logs/run_X.csv     # a given log
    python3 tools/plot_run.py LOG --t0 5 --t1 25 # only 5 s .. 25 s
    python3 tools/plot_run.py LOG --phi 1.0      # boundary layer drawn on s

Writes into plots/<log name>/ :
    response.png/.pdf  theta, theta_dot, s, tau, duty, estimated wheel speed
    vibration.png/.pdf theta while balancing + its frequency spectrum
    phase.png/.pdf     phase portrait (theta, theta_dot)
    timing.png/.pdf    round-trip time and loop times
    summary.txt        numbers for the report (RMS tilt, vibration frequency, ...)
Needs numpy and matplotlib (on the Pi: sudo apt install python3-matplotlib).
"""
import argparse
import glob
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")  # no screen needed
import matplotlib.pyplot as plt

FLAG_ARMED = 0x01
FLAG_FAULT_TILT = 0x02
FLAG_FAULT_COMM = 0x04
FLAG_FAULT_IMU = 0x20

plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3,
                     "lines.linewidth": 1.0, "savefig.dpi": 200})


def newest_log():
    logs = sorted(glob.glob("logs/run_*.csv"))
    if not logs:
        sys.exit("no logs/run_*.csv found - run from the robot_pi folder or give a file")
    return logs[-1]


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    if d.size < 10:
        sys.exit(f"{path}: only {d.size} rows - nothing to plot")
    return d


def armed_spans(t, armed):
    """[(t_start, t_end), ...] where the motors were armed."""
    spans, start = [], None
    for ti, a in zip(t, armed):
        if a and start is None:
            start = ti
        elif not a and start is not None:
            spans.append((start, ti))
            start = None
    if start is not None:
        spans.append((start, t[-1]))
    return spans


def shade(ax, spans):
    for a, b in spans:
        ax.axvspan(a, b, color="tab:green", alpha=0.08, lw=0)


def save(fig, outdir, name):
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(outdir, f"{name}.{ext}"))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?")
    ap.add_argument("--t0", type=float, default=None, help="start time [s]")
    ap.add_argument("--t1", type=float, default=None, help="end time [s]")
    ap.add_argument("--phi", type=float, default=1.0, help="boundary layer phi_b")
    ap.add_argument("--settle", type=float, default=1.0,
                    help="seconds after arming ignored in the vibration stats")
    args = ap.parse_args()

    path = args.log or newest_log()
    d = load(path)
    t = d["t"] - d["t"][0]
    keep = np.ones_like(t, dtype=bool)
    if args.t0 is not None:
        keep &= t >= args.t0
    if args.t1 is not None:
        keep &= t <= args.t1
    d, t = d[keep], t[keep]

    flags = d["flags"].astype(int)
    armed = (flags & FLAG_ARMED) != 0
    spans = armed_spans(t, armed)
    th = np.degrees(d["theta"])
    thd = np.degrees(d["thetadot"])

    name = os.path.splitext(os.path.basename(path))[0]
    outdir = os.path.join("plots", name)
    os.makedirs(outdir, exist_ok=True)

    # ---------- 1. time response ----------
    fig, ax = plt.subplots(6, 1, figsize=(7, 9), sharex=True)
    ax[0].plot(t, th); ax[0].set_ylabel(r"$\theta$ [deg]")
    ax[1].plot(t, thd); ax[1].set_ylabel(r"$\dot\theta$ [deg/s]")
    ax[2].plot(t, d["s"])
    ax[2].axhline(args.phi, color="k", ls="--", lw=0.7)
    ax[2].axhline(-args.phi, color="k", ls="--", lw=0.7)
    ax[2].set_ylabel(r"$s$")
    ax[3].plot(t, d["tau"]); ax[3].set_ylabel(r"$\tau$ [N m]")
    ax[4].plot(t, d["duty"]); ax[4].set_ylabel("duty")
    ax[5].plot(t, d["xdot_est"]); ax[5].set_ylabel(r"$\hat{\dot x}$ [m/s]")
    ax[5].set_xlabel("t [s]")
    for a in ax:
        shade(a, spans)
    ax[0].set_title("Hardware run (green = armed)")
    save(fig, outdir, "response")

    # ---------- 2. vibration: theta while balancing + spectrum ----------
    lines = [f"log: {path}", f"samples: {len(t)}, duration {t[-1] - t[0]:.1f} s"]
    bal = np.zeros_like(armed)
    for a, b in spans:
        bal |= (t >= a + args.settle) & (t <= b)
    if bal.sum() > 200:  # at least 1 s of balancing
        tb, thb = t[bal], th[bal]
        dt = np.median(np.diff(tb))
        x = thb - thb.mean()
        win = np.hanning(len(x))
        spec = np.abs(np.fft.rfft(x * win)) * 2 / win.sum()
        f = np.fft.rfftfreq(len(x), dt)
        band = f > 0.5  # ignore slow drift
        f_peak = f[band][np.argmax(spec[band])]

        fig, ax = plt.subplots(2, 1, figsize=(7, 5))
        zoom = tb <= tb[0] + 2.0  # 2 s window shows the vibration shape
        ax[0].plot(tb[zoom], thb[zoom], "-", marker=".", ms=2)
        ax[0].set_xlabel("t [s]"); ax[0].set_ylabel(r"$\theta$ [deg]")
        ax[0].set_title("Tilt while balancing (2 s window)")
        ax[1].plot(f, spec)
        ax[1].axvline(f_peak, color="tab:red", ls="--", lw=0.8)
        ax[1].set_xlim(0, 1 / (2 * dt))
        ax[1].set_xlabel("frequency [Hz]"); ax[1].set_ylabel(r"$|\theta|$ amplitude [deg]")
        ax[1].set_title(f"Spectrum of $\\theta$ (peak {f_peak:.1f} Hz)")
        save(fig, outdir, "vibration")

        lines += [
            f"balancing time used: {bal.sum() * dt:.1f} s (first {args.settle} s after each arm skipped)",
            f"theta mean: {thb.mean():+.2f} deg",
            f"theta RMS about mean: {x.std():.2f} deg",
            f"theta peak-to-peak: {np.ptp(thb):.2f} deg",
            f"theta_dot RMS: {thd[bal].std():.1f} deg/s",
            f"dominant vibration frequency: {f_peak:.1f} Hz",
            f"tau RMS: {d['tau'][bal].std():.3f} N m, at limit {100 * np.mean(np.abs(d['tau'][bal]) >= 0.149):.0f}% of samples",
            f"|s| <= phi for {100 * np.mean(np.abs(d['s'][bal]) <= args.phi):.0f}% of samples",
            f"|duty| at limit (0.7): {100 * np.mean(np.abs(d['duty'][bal]) >= 0.699):.0f}% of samples",
            f"estimated wheel speed: mean {d['xdot_est'][bal].mean():+.3f} m/s, RMS {d['xdot_est'][bal].std():.3f} m/s",
        ]
    else:
        lines.append("less than 1 s of armed balancing in this log - no vibration analysis")

    # ---------- 3. phase portrait ----------
    fig, ax = plt.subplots(figsize=(4.5, 4))
    ax.plot(th[~armed], thd[~armed], ".", ms=1, color="0.7", label="disarmed")
    ax.plot(th[armed], thd[armed], ".", ms=1.5, label="armed")
    ax.set_xlabel(r"$\theta$ [deg]"); ax.set_ylabel(r"$\dot\theta$ [deg/s]")
    ax.legend(markerscale=6)
    save(fig, outdir, "phase")

    # ---------- 4. timing ----------
    fig, ax = plt.subplots(1, 2, figsize=(7, 2.8))
    rtt = d["rtt_us"] / 1000
    ax[0].hist(rtt[rtt > 0], bins=50)
    ax[0].set_xlabel("round-trip time [ms]"); ax[0].set_ylabel("count")
    ax[1].plot(t, d["uno_loop_us"] / 1000, label="Uno tick")
    ax[1].plot(t, d["pi_us"] / 1000, label="Pi compute")
    ax[1].axhline(5, color="k", ls="--", lw=0.7, label="$T_s$")
    ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("time [ms]"); ax[1].legend()
    save(fig, outdir, "timing")

    seq = d["seq"].astype(np.int64)
    gaps = np.diff(seq) % 65536
    lines += [
        f"round-trip time: mean {rtt[rtt > 0].mean():.2f} ms, max {rtt.max():.2f} ms",
        f"Uno tick: mean {d['uno_loop_us'].mean() / 1000:.2f} ms, Pi compute max {d['pi_us'].max() / 1000:.3f} ms",
        f"lost frames (sequence gaps): {int(np.sum(gaps[gaps < 1000] - 1))}",
        f"tilt cut-offs: {int(np.sum(np.diff((flags & FLAG_FAULT_TILT) != 0) & ((flags[1:] & FLAG_FAULT_TILT) != 0)))}",
        f"comm faults: {int(np.sum(np.diff((flags & FLAG_FAULT_COMM) != 0) & ((flags[1:] & FLAG_FAULT_COMM) != 0)))}",
        f"battery: {d['vbat'][d['vbat'] > 1].mean():.2f} V" if np.any(d["vbat"] > 1) else "battery: not measured",
    ]

    with open(os.path.join(outdir, "summary.txt"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\nfigures saved in {outdir}/")


if __name__ == "__main__":
    main()
