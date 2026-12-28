"""Embed the RViz window started by the AUBO description launch."""

import os
import re
import shutil
import subprocess
import time

from PySide6.QtCore import QTimer, Signal, Qt
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget


class RvizRenderPanelWidget(QWidget):
    """Attach the RViz2 window owned by the active AUBO launch process."""

    embedded = Signal()
    failed = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("RvizRenderPanelWidget")
        self.setAttribute(Qt.WidgetAttribute.WA_NativeWindow, True)
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet(
            "QWidget#RvizRenderPanelWidget { background:#050A10; "
            "border:0px; padding:0px; margin:0px; }"
        )

        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._layout.setSpacing(0)
        self._placeholder = None
        self._show_placeholder()

        self._launch_pid = None
        self._window_id = None
        self._viewport_window_id = None
        self._reparent_succeeded = False
        self._map_succeeded = False
        self._fit_applied = False
        self._verified_embedded = False
        self._deadline = 0.0
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(400)
        self._poll_timer.timeout.connect(self._try_embed)

        # Keep the foreign X11 child matched to the live HMI viewport geometry.
        self._geometry_timer = QTimer(self)
        self._geometry_timer.setInterval(500)
        self._geometry_timer.timeout.connect(self._sync_embedded_geometry)

    @property
    def is_running(self):
        return self._poll_timer.isActive() or self._window_id is not None

    @property
    def is_embedded(self):
        return self._verified_embedded

    def _show_placeholder(self, message=None):
        if self._placeholder is None:
            self._placeholder = QLabel()
            self._placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self._placeholder.setWordWrap(True)
            self._placeholder.setStyleSheet(
                "background:#050A10; color:#00AFC8; "
                "border:1px solid #173A48; font-weight:600;"
            )
            self._layout.addWidget(self._placeholder)
        self._placeholder.setText(
            message or "AUBO RVIZ VIEW WILL APPEAR HERE."
        )
        self._placeholder.show()

    def start(self, launch_pid=None):
        """Begin locating the RViz window; this method never starts RViz itself."""
        if self.is_embedded or self._poll_timer.isActive():
            return
        if os.environ.get("XDG_SESSION_TYPE", "x11").lower() != "x11":
            self.failed.emit("RViz embedding requires an X11 desktop session.")
            return
        if not shutil.which("xdotool") or not shutil.which("xwininfo"):
            self.failed.emit(
                "RViz embedding requires the xdotool and xwininfo utilities."
            )
            return
        if launch_pid is not None:
            self._launch_pid = int(launch_pid)
        if self._launch_pid is None:
            self.failed.emit("The AUBO viewer launch process is not available.")
            return

        self._window_id = None
        self._viewport_window_id = int(self.winId())
        self._reparent_succeeded = False
        self._map_succeeded = False
        self._fit_applied = False
        self._verified_embedded = False
        self._show_placeholder("CONNECTING TO AUBO RVIZ...")
        self._deadline = time.monotonic() + 30.0
        self._poll_timer.start()
        self._try_embed()

    @staticmethod
    def _run_x11_command(arguments, timeout=0.8):
        try:
            return subprocess.run(
                arguments,
                capture_output=True,
                text=True,
                timeout=timeout,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            return None

    @staticmethod
    def _descendant_pids(root_pid):
        """Return the launch process and all current descendants."""
        try:
            result = subprocess.run(
                ["ps", "-eo", "pid=,ppid="],
                capture_output=True,
                text=True,
                timeout=1.0,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            return {int(root_pid)}
        if result.returncode != 0:
            return {int(root_pid)}

        children = {}
        for line in result.stdout.splitlines():
            fields = line.split()
            if len(fields) != 2:
                continue
            try:
                pid, ppid = int(fields[0]), int(fields[1])
            except ValueError:
                continue
            children.setdefault(ppid, []).append(pid)

        descendants = {int(root_pid)}
        pending = [int(root_pid)]
        while pending:
            parent = pending.pop()
            for child in children.get(parent, ()):
                if child not in descendants:
                    descendants.add(child)
                    pending.append(child)
        return descendants

    WINDOW_ID_FILE = "/tmp/aubo_rviz_renderpanel_host.window_id"

    def _find_rviz_window(self):
        """Read the exact X11 window ID published by the dedicated RViz host."""
        descendants = self._descendant_pids(self._launch_pid)
        try:
            with open(self.WINDOW_ID_FILE, "r", encoding="ascii") as stream:
                value = stream.read().strip()
            window_id = int(value, 10)
        except (OSError, ValueError):
            return None

        pid_result = self._run_x11_command(
            ["xdotool", "getwindowpid", str(window_id)]
        )
        if pid_result is None or pid_result.returncode != 0:
            return None
        try:
            window_pid = int(pid_result.stdout.strip())
        except ValueError:
            return None
        return window_id if window_pid in descendants else None

    def _window_info(self, window_id):
        result = self._run_x11_command(
            ["xwininfo", "-id", hex(window_id)]
        )
        if result is None or result.returncode != 0:
            return None
        parent = re.search(
            r"Parent window id:\s*(0x[0-9a-fA-F]+)", result.stdout
        )
        width = re.search(r"Width:\s*(\d+)", result.stdout)
        height = re.search(r"Height:\s*(\d+)", result.stdout)
        mapped = "Map State: IsViewable" in result.stdout
        if parent is None or width is None or height is None:
            return None
        return {
            "parent": int(parent.group(1), 16),
            "width": int(width.group(1)),
            "height": int(height.group(1)),
            "mapped": mapped,
        }

    def _fit_window(self):
        if self._window_id is None:
            return
        scale = max(1.0, float(self.devicePixelRatioF()))
        width = max(1, round(self.width() * scale))
        height = max(1, round(self.height() * scale))
        info = self._window_info(self._window_id)
        if info is not None and info["width"] == width and info["height"] == height:
            return
        self._run_x11_command([
            "xdotool", "windowsize", hex(self._window_id),
            str(width), str(height),
        ])
        self._run_x11_command([
            "xdotool", "windowmove", hex(self._window_id), "0", "0",
        ])

    def _sync_embedded_geometry(self):
        if self._verified_embedded and self._window_id is not None:
            self._fit_window()

    def _complete_embedding(self):
        self._verified_embedded = True
        self._poll_timer.stop()
        self._fit_window()
        self._geometry_timer.start()
        if self._placeholder is not None:
            self._layout.removeWidget(self._placeholder)
            self._placeholder.hide()
            self._placeholder.deleteLater()
            self._placeholder = None
        self._run_x11_command(["xdotool", "windowraise", hex(self._window_id)])
        self.embedded.emit()

    def _try_embed(self):
        if self._verified_embedded:
            self._poll_timer.stop()
            return

        if self._window_id is None:
            self._window_id = self._find_rviz_window()

        if self._window_id is not None:
            if not self._reparent_succeeded:
                result = self._run_x11_command([
                    "xdotool", "windowreparent",
                    hex(self._window_id), hex(self._viewport_window_id),
                ])
                self._reparent_succeeded = (
                    result is not None and result.returncode == 0
                )
                if not self._reparent_succeeded:
                    self._window_id = None

            if self._window_id is not None and self._reparent_succeeded:
                if not self._map_succeeded:
                    result = self._run_x11_command([
                        "xdotool", "windowmap", hex(self._window_id),
                    ])
                    self._map_succeeded = (
                        result is not None and result.returncode == 0
                    )

                if self._map_succeeded:
                    if not self._fit_applied:
                        self._fit_window()
                        self._fit_applied = True
                    info = self._window_info(self._window_id)
                    if (
                        info is not None
                        and info["parent"] == self._viewport_window_id
                        and info["mapped"]
                        and info["width"] > 0
                        and info["height"] > 0
                    ):
                        self._complete_embedding()
                        return

        if time.monotonic() >= self._deadline:
            self._poll_timer.stop()
            detail = (
                "RViz2 window belonging to the AUBO launch was not found."
                if self._window_id is None
                else "The RViz2 window could not be attached to the HMI view."
            )
            self._show_placeholder("AUBO RVIZ COULD NOT BE EMBEDDED.")
            self.failed.emit(detail)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._window_id is not None and self._verified_embedded:
            QTimer.singleShot(0, self._sync_embedded_geometry)

    def stop_async(self):
        """Detach the foreign window without stopping its owning launch process."""
        self._poll_timer.stop()
        self._geometry_timer.stop()
        self._detach_window()

    def stop(self):
        self._poll_timer.stop()
        self._geometry_timer.stop()
        self._detach_window()

    def _detach_window(self):
        self._geometry_timer.stop()
        if self._window_id is not None:
            self._run_x11_command([
                "xdotool", "windowunmap", hex(self._window_id),
            ])
        self._window_id = None
        self._viewport_window_id = None
        self._reparent_succeeded = False
        self._map_succeeded = False
        self._fit_applied = False
        self._verified_embedded = False
        self._launch_pid = None
        self._show_placeholder()
