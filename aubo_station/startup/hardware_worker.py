"""Verify startup prerequisites and read-only ARCS connections."""

import sys
from pathlib import Path

from PySide6.QtCore import QThread, Signal

from ..config import ACTIVE_ROBOTS, AUBO_ARCS_SETTING
from ..services.aubo_sdk_connection import connect_arcs, read_joint_state
from .cleanup_worker import cleanup_ros_processes


class HardwareInitializationWorker(QThread):
    progress = Signal(str, str)
    completed = Signal(bool, str)

    def __init__(self, workspace, parent=None):
        super().__init__(parent)
        self.workspace = Path(workspace)
        self._cancelled = False

    def cancel(self):
        self._cancelled = True

    def _check_cancelled(self):
        if self._cancelled:
            raise RuntimeError("Startup initialization cancelled")

    def run(self):
        active_robots = tuple(int(number) for number in ACTIVE_ROBOTS)
        connected_rpcs = []
        try:
            if not active_robots:
                raise RuntimeError("ACTIVE_ROBOTS must contain at least one robot.")
            if len(set(active_robots)) != len(active_robots) or any(
                number not in (1, 2, 3) for number in active_robots
            ):
                raise RuntimeError(
                    "ACTIVE_ROBOTS must contain unique robot numbers from (1, 2, 3)."
                )
            missing = [
                number for number in active_robots
                if number not in AUBO_ARCS_SETTING
            ]
            if missing:
                raise RuntimeError(
                    "Missing AUBO_ARCS_SETTING entries for robots: "
                    + ", ".join(str(number) for number in missing)
                )

            self.progress.emit("cleanup", "running")
            cleanup_ros_processes()
            self._check_cancelled()
            self.progress.emit("cleanup", "complete")

            self.progress.emit("adapter", "running")
            try:
                import pyaubo_sdk  # noqa: F401
            except ImportError as exc:
                raise RuntimeError(
                    "pyaubo_sdk is not installed in this Python environment."
                ) from exc
            self._check_cancelled()
            self.progress.emit("adapter", "complete")

            verified = []
            for robot_number in active_robots:
                key = f"robot{robot_number}"
                setting = AUBO_ARCS_SETTING[robot_number]
                self.progress.emit(key, "running")
                rpc = None
                try:
                    rpc, _, state = connect_arcs(setting)
                    positions, _ = read_joint_state(state)
                    self._check_cancelled()
                    verified.append(
                        f"Robot {robot_number} ({setting['robot_name']})"
                    )
                    self.progress.emit(key, "complete")
                finally:
                    if rpc is not None:
                        try:
                            rpc.disconnect()
                        except Exception:
                            pass

            message = (
                "All active ARCS connections verified; six measured joint "
                "positions received from " + ", ".join(verified) + "."
            )
            print("AUBO STARTUP READY: " + message, flush=True)
            self.completed.emit(True, message)
        except Exception as exc:
            print(
                f"AUBO STARTUP FAILED: {type(exc).__name__}: {exc}",
                file=sys.stderr,
                flush=True,
            )
            self.completed.emit(False, f"{type(exc).__name__}: {exc}")
        finally:
            for rpc in connected_rpcs:
                try:
                    rpc.disconnect()
                except Exception:
                    pass
