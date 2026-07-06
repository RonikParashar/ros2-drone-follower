"""
logger.py

Shared structured logger for all nodes. Writes one JSON object per line
to a log file (ISO timestamp, severity, component, message) and mirrors
to the ROS2 node logger at the appropriate level.
"""

import json
import os
from datetime import datetime, timezone


class FlightLogger:
    def __init__(self, log_file_path, ros_logger=None):
        self.path = os.path.expanduser(log_file_path)
        self.ros_logger = ros_logger
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self._fh = open(self.path, 'a', buffering=1)  # line-buffered

    def log(self, severity: str, component: str, message: str):
        entry = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "severity": severity.upper(),
            "component": component,
            "message": message,
        }
        self._fh.write(json.dumps(entry) + "\n")

        if self.ros_logger:
            line = f"[{component}] {message}"
            sev = severity.upper()
            if sev in ("ERROR", "CRITICAL"):
                self.ros_logger.error(line)
            elif sev == "WARNING":
                self.ros_logger.warn(line)
            else:
                self.ros_logger.info(line)

    def log_telemetry(self, event: str, **data):
        entry = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "type": "telemetry",
            "event": event,
            **data,
        }
        self._fh.write(json.dumps(entry) + "\n")

    def close(self):
        self._fh.close()
