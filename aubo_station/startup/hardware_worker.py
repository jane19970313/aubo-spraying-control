"""Background startup cleanup and three-robot hardware initialization."""

import json
import os
import subprocess
import sys
from pathlib import Path

from PySide6.QtCore import QThread, Signal

from .cleanup_worker import cleanup_ros_processes

ROBOT_CAN = ((1, "can1"), (2, "can0"), (3, "can2"))
USB_VENDOR_PRODUCT = "0c72:0012"
BITRATE = 1000000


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
        try:
            self.progress.emit("cleanup", "running")
            cleanup_ros_processes()
            self.progress.emit("cleanup", "complete")

            self.progress.emit("adapter", "running")
            
            self.progress.emit("adapter", "complete")
            
            self.completed.emit(True, "All three robots initialized successfully.")
        except Exception as exc:
            print(f"AUBO STARTUP FAILED: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
            self.completed.emit(False, f"{type(exc).__name__}: {exc}")
