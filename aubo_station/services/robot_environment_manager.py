"""Manage one persistent AUBO description viewer for both HMI modes."""

import os
import signal
import subprocess
import time

from PySide6.QtCore import QObject, QTimer, Signal

from .log_manager import log_path as daily_log_path, start_timestamped_reader, write_log


class _ReaderManagedLog:
    @staticmethod
    def close():
        return


class RobotEnvironmentManager(QObject):
    """Start the AUBO viewer once and keep it alive across REAL/SIMULATION."""

    state_changed = Signal(str, str, bool, bool)
    shutdown_progress = Signal(str)
    shutdown_complete = Signal()

    def __init__(self, rviz_widget, parent=None):
        super().__init__(parent)
        self.rviz = rviz_widget
        self._process = None
        self._mode = None
        self._last_mode = None
        self._pending_mode = None
        self._stopping = False
        self._shutdown_requested = False
        self._last_shutdown_status = None
        self._stop_started = 0.0
        self._stop_stage = 0
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(300)
        self._poll_timer.timeout.connect(self._poll_environment)
        self._rviz_restart_timer = QTimer(self)
        self._rviz_restart_timer.setSingleShot(True)
        self._rviz_restart_timer.timeout.connect(self._retry_embedding)
        self.rviz.embedded.connect(self._on_rviz_embedded)
        self.rviz.failed.connect(self._on_rviz_failed)

    @staticmethod
    def _diag(event, **details):
        try:
            detail_text = " ".join(
                f"{key}={value!r}" for key, value in details.items()
            )
            write_log(
                "hmi_diagnostics", event, detail_text,
                source="aubo_environment_manager",
            )
        except OSError:
            pass

    @staticmethod
    def _group_exists(pid):
        if not pid or pid <= 1:
            return False
        try:
            os.killpg(pid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        except OSError:
            return False

    def activate(self, mode):
        """Select the HMI mode without restarting the shared AUBO viewer."""
        mode = str(mode).upper()
        if mode not in ("REAL", "SIMULATION"):
            return

        self._mode = mode
        self._last_mode = mode
        self._diag("MODE_SELECTED", mode=mode)

        if self._stopping:
            self._pending_mode = mode
            return

        if self._process is not None and self._process.poll() is None:
            if self.rviz.is_embedded:
                self.state_changed.emit(
                    "READY", f"{mode} AUBO VIEWER READY.", False, True
                )
            elif not self._rviz_restart_timer.isActive():
                self.state_changed.emit(
                    "STARTING", f"CONNECTING {mode} TO THE AUBO 3D VIEW...",
                    False, True,
                )
                self.rviz.start(self._process.pid)
            return

        self._launch_viewer(mode)

    def retry(self):
        """Retry window embedding first; relaunch only if the launch has exited."""
        mode = self._mode or self._last_mode or "REAL"
        self._mode = mode
        self._last_mode = mode

        if self._stopping:
            self._pending_mode = mode
            return

        if self._process is not None and self._process.poll() is None:
            self._diag("RVIZ_EMBED_RETRY", mode=mode, pid=self._process.pid)
            self.state_changed.emit(
                "STARTING", "RETRYING AUBO RVIZ WINDOW EMBEDDING...", False, True
            )
            self.rviz.start(self._process.pid)
            return

        self._launch_viewer(mode)

    def deactivate(self):
        """Mode/page changes must not stop the shared viewer."""
        self._diag("DEACTIVATE_IGNORED", mode=self._mode)

    def _launch_viewer(self, mode):
        if os.environ.get("XDG_SESSION_TYPE", "x11").lower() != "x11":
            self.state_changed.emit(
                "FAILED", "RViz embedding requires an X11 desktop session.",
                True, False,
            )
            return

        if self._process is not None:
            self._process.poll()
            if self._group_exists(self._process.pid):
                self._pending_mode = mode
                self._begin_stop()
                return
            self._process = None

        command = (
            "source /opt/ros/humble/setup.bash && "
            "source ~/aubo_ws/install/setup.bash && "
            "unset GTK_PATH LD_PRELOAD LD_AUDIT && "
            "exec ros2 launch aubo_description aubo_viewer.launch.py"
        )
        log_file_path = daily_log_path("aubo_viewer")
        try:
            self._process = subprocess.Popen(
                ["/bin/bash", "-lc", command],
                cwd=os.path.expanduser("~/aubo_ws"),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            start_timestamped_reader(
                self._process.stdout, "aubo_viewer", "aubo_viewer"
            )
            self._log_file = _ReaderManagedLog()
        except OSError as exc:
            self._process = None
            self._diag("LAUNCH_FAILED", mode=mode, error=str(exc))
            self.state_changed.emit(
                "FAILED", f"Could not start AUBO viewer: {exc}", True, False
            )
            return

        self._mode = mode
        self._last_mode = mode
        self._stopping = False
        self._diag(
            "AUBO_VIEWER_LAUNCHED",
            mode=mode,
            pid=self._process.pid,
            command="ros2 launch aubo_description aubo_viewer.launch.py",
            log=str(log_file_path),
        )
        self.state_changed.emit(
            "STARTING", "STARTING AUBO DESCRIPTION VIEWER...\nWaiting for RViz embedding.",
            False, True,
        )
        self._poll_timer.start()
        self.rviz.start(self._process.pid)

    def _poll_environment(self):
        if self._stopping:
            self._poll_stop()
            return

        if self._process is None:
            return
        returncode = self._process.poll()
        if returncode is not None:
            mode = self._mode or "ROBOT"
            log_file_path = daily_log_path("aubo_viewer")
            self._diag(
                "AUBO_VIEWER_EXITED",
                mode=mode,
                pid=self._process.pid,
                returncode=returncode,
                rviz_embedded=self.rviz.is_embedded,
            )
            self.state_changed.emit(
                "FAILED",
                f"AUBO viewer exited (code {returncode}). Check {log_file_path}.",
                True, False,
            )
            self._begin_stop()

    def _on_rviz_embedded(self):
        if self._stopping or self._mode is None:
            return
        self._rviz_restart_timer.stop()
        self._diag(
            "AUBO_RVIZ_EMBEDDED",
            mode=self._mode,
            launch_pid=self._process.pid if self._process else None,
        )
        self.state_changed.emit(
            "READY", f"{self._mode} AUBO VIEWER READY.", False, True
        )

    def _on_rviz_failed(self, message):
        if self._stopping or self._mode is None:
            return
        self._diag(
            "AUBO_RVIZ_EMBED_FAILED",
            mode=self._mode,
            message=message,
            launch_pid=self._process.pid if self._process else None,
        )
        self.state_changed.emit(
            "FAILED",
            f"AUBO RVIZ EMBEDDING FAILED\n{message}",
            True, False,
        )

    def _retry_embedding(self):
        if self._stopping or self._mode is None:
            return
        if self._process is None or self._process.poll() is not None:
            self.retry()
            return
        self.rviz.start(self._process.pid)

    def _begin_stop(self):
        if self._stopping:
            return
        self._stopping = True
        self._poll_timer.start()
        self._stop_started = time.monotonic()
        self._stop_stage = 0
        self.rviz.stop_async()
        if self._process is not None and self._group_exists(self._process.pid):
            try:
                os.killpg(self._process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        else:
            self._process = None

    def _poll_stop(self):
        process = self._process
        alive = process is not None and self._group_exists(process.pid)
        elapsed = time.monotonic() - self._stop_started

        if alive and elapsed >= 2.0 and self._stop_stage < 1:
            self._stop_stage = 1
            self._diag("FORCE_STOP_AUBO_VIEWER", pid=process.pid)
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

        if self._stop_stage >= 1 and elapsed >= 2.5:
            alive = False

        if self._shutdown_requested:
            status = (
                f"RViz: {'STOPPING' if self.rviz.is_running else 'STOPPED'}\n"
                f"AUBO Viewer: {'STOPPING' if alive else 'STOPPED'}"
            )
            if status != self._last_shutdown_status:
                self._last_shutdown_status = status
                self.shutdown_progress.emit(status)

        if alive or self.rviz.is_running:
            return

        self._poll_timer.stop()
        if process is not None:
            process.poll()
        self._process = None
        self._mode = None
        self._stopping = False

        log = getattr(self, "_log_file", None)
        if log is not None:
            log.close()
            self._log_file = None

        pending = self._pending_mode
        self._pending_mode = None
        if self._shutdown_requested:
            self._shutdown_requested = False
            self.shutdown_progress.emit(
                "RViz: STOPPED\nAUBO Viewer: STOPPED\nCleanup complete."
            )
            self.shutdown_complete.emit()
            return
        if pending:
            self._launch_viewer(pending)

    def shutdown_async(self):
        self._diag("SHUTDOWN_REQUEST", mode=self._mode)
        self._pending_mode = None
        self._shutdown_requested = True
        self._last_shutdown_status = None
        self._rviz_restart_timer.stop()
        self.shutdown_progress.emit(
            f"RViz: {'STOPPING' if self.rviz.is_running else 'STOPPED'}\n"
            f"AUBO Viewer: {'STOPPING' if self._process is not None else 'STOPPED'}"
        )
        self._begin_stop()

    def shutdown(self):
        self._diag("SHUTDOWN_REQUEST", mode=self._mode)
        self._pending_mode = None
        self._rviz_restart_timer.stop()
        self._poll_timer.stop()

        process = self._process
        if process is not None and self._group_exists(process.pid):
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if not self._group_exists(process.pid):
                    break
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and self._group_exists(process.pid):
                    time.sleep(0.05)

        self._process = None
        if process is not None:
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.poll()
        self.rviz.stop()

        log = getattr(self, "_log_file", None)
        if log is not None:
            log.close()
            self._log_file = None
