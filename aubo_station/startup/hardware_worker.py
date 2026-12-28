"""Verify startup prerequisites and a read-only ARCS robot connection."""

import sys
from pathlib import Path

from PySide6.QtCore import QThread, Signal

from ..config import (
    ACTIVE_ROBOTS,
    AUBO_REAL_ROBOT_NUMBER,
    AUBO_ARCS_ROBOT_NAME,
)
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
        rpc = None
        try:
            if AUBO_REAL_ROBOT_NUMBER not in (1, 2, 3):
                raise RuntimeError(
                    "AUBO_REAL_ROBOT_NUMBER must be 1, 2, or 3."
                )
            if AUBO_REAL_ROBOT_NUMBER not in ACTIVE_ROBOTS:
                raise RuntimeError(
                    f"Selected Robot {AUBO_REAL_ROBOT_NUMBER} is not in ACTIVE_ROBOTS."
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

            key = f"robot{AUBO_REAL_ROBOT_NUMBER}"
            self.progress.emit(key, "running")
            rpc, _, state = connect_arcs()
            positions, _ = read_joint_state(state)
            self._check_cancelled()
            self.progress.emit(key, "complete")

            message = (
                f"ARCS connected; {AUBO_ARCS_ROBOT_NAME} returned six valid "
                f"joint positions for HMI Robot {AUBO_REAL_ROBOT_NUMBER}."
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
            if rpc is not None:
                try:
                    rpc.disconnect()
                except Exception:
                    pass
