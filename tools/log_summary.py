#!/usr/bin/env python3
"""
log_summary.py

Parses the flight log (JSON-lines) and prints a human-readable summary:
event counts by severity/component, telemetry sample counts by component,
run duration, and first/last timestamps of any ERROR/CRITICAL events.

Usage:
    python3 log_summary.py [path/to/flight_log.jsonl]
"""

import sys
import json
import os
from collections import Counter, defaultdict
from datetime import datetime

DEFAULT_LOG_PATH = os.path.expanduser("~/drone_system/outputs/logs/flight_log.jsonl")


def parse_log(path):
    events = []
    telemetry = []
    malformed = 0

    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                entry = json.loads(line)
            except json.JSONDecodeError:
                malformed += 1
                continue

            if entry.get("type") == "telemetry":
                telemetry.append(entry)
            else:
                events.append(entry)

    return events, telemetry, malformed


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_LOG_PATH
    path = os.path.expanduser(path)

    if not os.path.exists(path):
        print(f"Log file not found: {path}")
        sys.exit(1)

    events, telemetry, malformed = parse_log(path)

    print("=" * 60)
    print(f"FLIGHT LOG SUMMARY: {path}")
    print("=" * 60)

    all_entries = events + telemetry
    if not all_entries:
        print("Log is empty.")
        return

    timestamps = sorted(e["timestamp"] for e in all_entries if "timestamp" in e)
    if timestamps:
        t0 = datetime.fromisoformat(timestamps[0])
        t1 = datetime.fromisoformat(timestamps[-1])
        duration = (t1 - t0).total_seconds()
        print(f"Run start:    {timestamps[0]}")
        print(f"Run end:      {timestamps[-1]}")
        print(f"Duration:     {duration:.1f} s")

    if malformed:
        print(f"Malformed lines skipped: {malformed}")

    print()
    print(f"Total log lines: {len(all_entries)} "
          f"({len(events)} events, {len(telemetry)} telemetry samples)")

    # --- Event breakdown ---
    print()
    print("-- Events by severity --")
    sev_counts = Counter(e.get("severity", "UNKNOWN") for e in events)
    for sev in ("CRITICAL", "ERROR", "WARNING", "INFO"):
        if sev in sev_counts:
            print(f"  {sev:<10} {sev_counts[sev]}")

    print()
    print("-- Events by component --")
    comp_counts = Counter(e.get("component", "unknown") for e in events)
    for comp, count in comp_counts.most_common():
        print(f"  {comp:<20} {count}")

    # --- Errors/criticals detail ---
    problems = [e for e in events if e.get("severity") in ("ERROR", "CRITICAL")]
    if problems:
        print()
        print(f"-- ERROR/CRITICAL events ({len(problems)} total) --")
        print(f"  First: [{problems[0]['timestamp']}] {problems[0]['component']}: {problems[0]['message']}")
        print(f"  Last:  [{problems[-1]['timestamp']}] {problems[-1]['component']}: {problems[-1]['message']}")
        print()
        print("  Full list:")
        for e in problems:
            print(f"    [{e['timestamp']}] {e['severity']:<9} {e['component']:<18} {e['message']}")
    else:
        print()
        print("-- No ERROR/CRITICAL events logged. --")

    # --- Telemetry breakdown ---
    print()
    print("-- Telemetry samples by component --")
    tel_by_comp = defaultdict(list)
    for t in telemetry:
        tel_by_comp[t.get("component", "unknown")].append(t)
    for comp, samples in tel_by_comp.items():
        print(f"  {comp:<20} {len(samples)} samples")

    # RTF sanity check, if present
    rtf_samples = [t["rtf"] for t in tel_by_comp.get("drone_state", [])
                   if t.get("rtf") is not None]
    if rtf_samples:
        print()
        print(f"-- Real-time factor: min={min(rtf_samples):.2f}, "
              f"max={max(rtf_samples):.2f}, avg={sum(rtf_samples)/len(rtf_samples):.2f} --")

    print("=" * 60)


if __name__ == "__main__":
    main()
