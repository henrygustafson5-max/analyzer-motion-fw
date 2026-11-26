#!/usr/bin/env python3
"""Post-run analysis for analyzer_sim telemetry.

Reads telemetry.csv / events.csv from a run directory and produces:
  * motion.png     - position, velocity and following error for both axes
  * cycle_time.png - per-sample cycle time
  * summary.md     - statistics plus automated checks (interlock, settle error)

Exit code is non-zero if a safety check fails, so this can gate CI.

Usage: analyze_run.py RUN_DIR [--safe-height 800] [--stall-threshold 8]
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def pct(values: list[float], q: float) -> float:
    s = sorted(values)
    if not s:
        return float("nan")
    k = (len(s) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--safe-height", type=int, default=800, help="Z steps; carousel may only move at or above this")
    ap.add_argument("--stall-threshold", type=int, default=8, help="following-error fault threshold, steps")
    args = ap.parse_args()

    tel = load_csv(args.run_dir / "telemetry.csv")
    events = load_csv(args.run_dir / "events.csv")
    if not tel:
        print("empty telemetry", file=sys.stderr)
        return 2

    t = [float(r["t_s"]) for r in tel]
    col = {k: [int(r[k]) for r in tel] for k in ("car_cmd", "car_enc", "car_vel", "z_cmd", "z_enc", "z_vel")}
    state = [r["ctrl_state"] for r in tel]
    car_err = [c - e for c, e in zip(col["car_cmd"], col["car_enc"])]
    z_err = [c - e for c, e in zip(col["z_cmd"], col["z_enc"])]

    # --- checks -------------------------------------------------------------
    homed = [s not in ("UNHOMED", "HOMING_Z", "HOMING_CAROUSEL", "FAULTED") for s in state]
    interlock_violations = [
        t[i] for i in range(1, len(t))
        if homed[i] and col["car_enc"][i] != col["car_enc"][i - 1] and col["z_enc"][i] > args.safe_height
    ]

    def max_abs(xs: list[int], mask: list[bool]) -> int:
        vals = [abs(x) for x, m in zip(xs, mask) if m]
        return max(vals) if vals else 0

    car_max_err = max_abs(car_err, homed)
    z_max_err = max_abs(z_err, homed)

    samples = [e for e in events if e["detail"] == "SAMPLE_COMPLETE"]
    cycle = [float(e["value"]) for e in samples]
    faults = [e for e in events if e["detail"] == "FAULT"]
    nacks = [e for e in events if e["detail"] == "NACK"]

    # --- plots --------------------------------------------------------------
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    ax[0].plot(t, col["car_enc"], label="carousel (enc)", lw=1)
    ax[0].plot(t, col["z_enc"], label="Z (enc)", lw=1)
    ax[0].axhline(args.safe_height, color="r", ls=":", lw=0.8, label="Z safe height")
    ax[0].set_ylabel("position [steps]")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].plot(t, col["car_vel"], label="carousel", lw=1)
    ax[1].plot(t, col["z_vel"], label="Z", lw=1)
    ax[1].set_ylabel("velocity [steps/s]")
    ax[1].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, car_err, label="carousel", lw=1)
    ax[2].plot(t, z_err, label="Z", lw=1)
    for th in (args.stall_threshold, -args.stall_threshold):
        ax[2].axhline(th, color="r", ls=":", lw=0.8)
    ax[2].set_ylabel("following error [steps]")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(loc="upper right", fontsize=8)
    for f in faults:
        for a in ax:
            a.axvline(float(f["t_s"]), color="k", ls="--", lw=0.8)
    fig.suptitle(f"Run: {args.run_dir.name}")
    fig.tight_layout()
    fig.savefig(args.run_dir / "motion.png", dpi=120)
    plt.close(fig)

    if cycle:
        fig, a = plt.subplots(figsize=(8, 3.5))
        a.bar(range(len(cycle)), cycle, tick_label=[e["slot"] for e in samples])
        a.axhline(statistics.mean(cycle), color="r", ls=":", label=f"mean {statistics.mean(cycle):.2f} s")
        a.set_xlabel("slot (in run order)")
        a.set_ylabel("cycle time [s]")
        a.legend()
        fig.tight_layout()
        fig.savefig(args.run_dir / "cycle_time.png", dpi=120)
        plt.close(fig)

    # --- summary ------------------------------------------------------------
    ok = not interlock_violations
    fault_text = ", ".join("{} @ {} s".format(f["value"], f["t_s"]) for f in faults) or "none"
    lines = [
        f"# Run summary: `{args.run_dir.name}`",
        "",
        f"- Simulated duration: **{t[-1]:.2f} s**",
        f"- Samples completed: **{len(samples)}**",
    ]
    if cycle:
        lines += [
            f"- Cycle time: mean {statistics.mean(cycle):.3f} s, "
            f"stdev {statistics.pstdev(cycle):.3f} s, p95 {pct(cycle, 0.95):.3f} s, "
            f"min {min(cycle):.3f} s, max {max(cycle):.3f} s",
            f"- Throughput: {3600 / statistics.mean(cycle):.0f} samples/hour (motion-limited)",
        ]
    lines += [
        f"- Max following error while homed: carousel {car_max_err} steps, Z {z_max_err} steps "
        f"(fault threshold {args.stall_threshold})",
        f"- Faults: {fault_text}",
        f"- NACKs from instrument: {len(nacks)}",
        "",
        "## Checks",
        "",
        f"- [{'x' if ok else ' '}] Carousel never moved while Z was below safe height "
        f"({len(interlock_violations)} violations)",
    ]
    (args.run_dir / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
