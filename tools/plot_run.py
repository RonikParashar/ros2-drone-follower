#!/usr/bin/env python3
"""
plot_run.py

Parses the flight log (JSON-lines) and produces a 2x2 figure:
  1. XY path: drone vs car
  2. Car position message arrival rate (Hz, per 1s bin)
  3. Gazebo real-time factor over time
  4. Drone altitude over time (with floor/target reference lines)

Usage:
    python3 plot_run.py [path/to/flight_log.jsonl] [output.png]
"""

import sys
import json
import os
from datetime import datetime
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")  # headless-safe, needed for CI
import matplotlib.pyplot as plt

DEFAULT_LOG_PATH = os.path.expanduser("~/drone_system/outputs/logs/flight_log.jsonl")
DEFAULT_OUTPUT_PATH = os.path.expanduser("~/drone_system/outputs/logs/run_plot.png")

ALTITUDE_FLOOR_M = 5.0
TARGET_ALTITUDE_M = 20.0


def parse_log(path):
    telemetry = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                entry = json.loads(line)
            except json.JSONDecodeError:
                continue
            if entry.get("type") == "telemetry":
                telemetry.append(entry)
    return telemetry


def to_seconds_since_start(timestamps):
    times = [datetime.fromisoformat(t) for t in timestamps]
    t0 = times[0]
    return [(t - t0).total_seconds() for t in times]


def main():
    log_path = os.path.expanduser(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_LOG_PATH
    out_path = os.path.expanduser(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_OUTPUT_PATH

    if not os.path.exists(log_path):
        print(f"Log file not found: {log_path}")
        sys.exit(1)

    telemetry = parse_log(log_path)
    if not telemetry:
        print("No telemetry entries found in log -- nothing to plot.")
        sys.exit(1)

    drone_state = [t for t in telemetry if t.get("event") == "drone_state"]
    car_state = [t for t in telemetry if t.get("event") == "car_state"]
    car_msgs = [t for t in telemetry if t.get("event") == "car_position_msg"]

    fig, axes = plt.subplots(2, 2, figsize=(12, 10))
    fig.suptitle("Drone-Follows-Car: Run Summary", fontsize=14)

    # --- 1. XY path ---
    ax = axes[0, 0]
    if drone_state:
        dx = [d["x"] for d in drone_state]
        dy = [d["y"] for d in drone_state]
        ax.plot(dx, dy, label="Drone", color="tab:blue", linewidth=1.5)
    if car_state:
        cx = [c["car_x"] for c in car_state]
        cy = [c["car_y"] for c in car_state]
        ax.plot(cx, cy, label="Car", color="tab:orange", linewidth=1.5)
    ax.set_title("XY Path: Drone vs Car")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.axis("equal")
    ax.legend()
    ax.grid(True, alpha=0.3)

    # --- 2. Message arrival rate ---
    ax = axes[0, 1]
    if car_msgs:
        secs = to_seconds_since_start([m["timestamp"] for m in car_msgs])
        bins = defaultdict(int)
        for s in secs:
            bins[int(s)] += 1
        bin_keys = sorted(bins.keys())
        bin_vals = [bins[k] for k in bin_keys]
        ax.bar(bin_keys, bin_vals, color="tab:green", width=0.9)
        ax.axhline(sum(bin_vals) / max(len(bin_vals), 1), color="black",
                   linestyle="--", linewidth=1, label="avg")
        ax.legend()
    ax.set_title("Car Position Message Arrival Rate")
    ax.set_xlabel("Time since start (s)")
    ax.set_ylabel("Messages / s")
    ax.grid(True, alpha=0.3)

    # --- 3. RTF over time ---
    ax = axes[1, 0]
    rtf_entries = [d for d in drone_state if d.get("rtf") is not None]
    if rtf_entries:
        secs = to_seconds_since_start([d["timestamp"] for d in rtf_entries])
        rtfs = [d["rtf"] for d in rtf_entries]
        ax.plot(secs, rtfs, color="tab:red", linewidth=1.2)
        ax.axhline(0.8, color="black", linestyle="--", linewidth=1, label="threshold (0.8)")
        ax.legend()
    ax.set_title("Gazebo Real-Time Factor")
    ax.set_xlabel("Time since start (s)")
    ax.set_ylabel("RTF")
    ax.grid(True, alpha=0.3)

    # --- 4. Altitude over time ---
    ax = axes[1, 1]
    if drone_state:
        secs = to_seconds_since_start([d["timestamp"] for d in drone_state])
        alts = [d["z"] for d in drone_state]
        ax.plot(secs, alts, color="tab:purple", linewidth=1.2)
        ax.axhline(TARGET_ALTITUDE_M, color="green", linestyle="--", linewidth=1, label="target (20m)")
        ax.axhline(ALTITUDE_FLOOR_M, color="red", linestyle="--", linewidth=1, label="floor (5m)")
        ax.legend()
    ax.set_title("Drone Altitude Over Time")
    ax.set_xlabel("Time since start (s)")
    ax.set_ylabel("Altitude (m)")
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")


if __name__ == "__main__":
    main()
