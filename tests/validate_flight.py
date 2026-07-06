#!/usr/bin/env python3

import json
import sys
from pathlib import Path
from datetime import datetime, timedelta

LOG_FILE = Path("/drone_system/outputs/logs/flight_log.jsonl")

if not LOG_FILE.exists():
    print("FAIL: flight_log.jsonl not found.")
    sys.exit(1)

records = []

with LOG_FILE.open() as f:
    for line in f:
        line = line.strip()
        if not line:
            continue

        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            pass

if not records:
    print("FAIL: Log file is empty.")
    sys.exit(1)

############################################################
# Check maximum altitude
############################################################

max_altitude = 0.0

for r in records:

    if r.get("type") != "telemetry":
        continue

    if r.get("event") != "drone_state":
        continue

    z = r.get("z")

    if z is None:
        continue

    altitude = -z       # PX4 Local NED

    max_altitude = max(max_altitude, altitude)

print(f"Maximum altitude: {max_altitude:.2f} m")

if max_altitude < 1.0:
    print("FAIL: Drone never climbed above 1 meter.")
    sys.exit(1)

############################################################
# Check last 30 seconds for ERROR logs
############################################################

timestamps = [
    datetime.fromisoformat(r["timestamp"])
    for r in records
    if "timestamp" in r
]

end_time = max(timestamps)
start_time = end_time - timedelta(seconds=30)

errors = []

for r in records:

    if r.get("severity") != "ERROR":
        continue

    t = datetime.fromisoformat(r["timestamp"])

    if t >= start_time:
        errors.append(r)

if errors:
    print(f"FAIL: {len(errors)} ERROR log(s) found in final 30 seconds.")

    for e in errors:
        print(e["message"])

    sys.exit(1)

print("PASS: No ERROR logs during the final 30 seconds.")
print("Integration test PASSED.")

sys.exit(0)