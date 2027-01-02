"""Interpret raw AUBO ARCS state snapshots into one shared HMI status."""

import math

from PySide6.QtCore import QObject, Signal

from ..config import (
    ACTIVE_ROBOTS,
    ROBOT_STATUS_COLORS,
    ROBOT_STATUS_DEFINITIONS,
    ROBOT_STATUS_DISPLAY_MODES,
    ROBOT_STATUS_MOTION_SPEED_THRESHOLD_RAD_S,
    ROBOT_STATUS_TEXTS,
)


class RobotStatusMonitor(QObject):
    """Single source of truth for Main and Analysis robot status displays."""

    status_changed = Signal(int, dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._reset_in_progress = {robot: False for robot in ACTIVE_ROBOTS}
        self._last_status = {}

    def set_reset_in_progress(self, active, robot=None):
        targets = (int(robot),) if robot is not None else ACTIVE_ROBOTS
        for number in targets:
            if number in self._reset_in_progress:
                self._reset_in_progress[number] = bool(active)

    @staticmethod
    def _enum_name(value):
        if value is None:
            return ""
        return str(getattr(value, "name", value)).rsplit(".", 1)[-1].strip().upper()

    def classify(self, snapshot, robot=None):
        """Return normalized status fields; no SDK calls or animation occur here."""
        snapshot = snapshot if isinstance(snapshot, dict) else {}
        if not snapshot.get("connected", False):
            key = "DISCONNECTED"
        else:
            safety = self._enum_name(snapshot.get("safety_mode"))
            mode = self._enum_name(snapshot.get("robot_mode"))
            runtime = self._enum_name(snapshot.get("runtime_state"))
            # Some pyaubo_sdk builds expose pybind enum values as integers.
            runtime = {
                "0": "RUNNING",
                "1": "RETRACTING",
                "2": "PAUSING",
                "3": "PAUSED",
                "4": "STEPPING",
                "5": "STOPPING",
                "6": "STOPPED",
            }.get(runtime, runtime)

            # Highest-severity controller and emergency conditions take priority.
            if mode in {"ERROR", "FAULT"}:
                key = "CONTROLLER_ERROR" if mode == "ERROR" else "FAULT"
            elif safety in {"SYSTEMEMERGENCYSTOP", "ROBOTEMERGENCYSTOP", "FAULT"}:
                key = "EMERGENCY_STOP" if "EMERGENCYSTOP" in safety else "FAULT"
            elif bool(snapshot.get("collision", False)):
                key = "COLLISION"
            elif safety == "PROTECTIVESTOP":
                key = "PROTECTIVE_STOP"
            elif safety == "SAFEGUARDSTOP":
                key = "SAFEGUARD_STOP"
            elif safety == "VIOLATION" or not bool(snapshot.get("within_safety_limits", True)):
                key = "VIOLATION"
            elif safety == "RECOVERY":
                key = "RECOVERY"
            elif mode == "POWEROFF":
                key = "POWER_OFF"
            elif safety == "UNDEFINED" or not safety:
                key = "UNDEFINED"
            elif robot is not None and self._reset_in_progress.get(int(robot), False):
                key = "RESETTING"
            elif runtime in {"PAUSED", "PAUSING"}:
                key = "PAUSED"
            elif mode in {"BOOTING", "CONFIRMSAFETY"}:
                key = "INITIALIZING"
            elif mode in {"POWERON", "BRAKERELEASING"}:
                key = "POWERING_ON"
            elif mode in {"DISCONNECTED", "NOCONTROLLER"}:
                key = "DISCONNECTED"
            else:
                speeds = snapshot.get("joint_speeds") or ()
                try:
                    moving = any(
                        math.isfinite(float(value))
                        and abs(float(value)) >= ROBOT_STATUS_MOTION_SPEED_THRESHOLD_RAD_S
                        for value in speeds
                    )
                except (TypeError, ValueError, OverflowError):
                    moving = False
                key = "MOVING" if moving else "CONNECTED_IDLE"

        color_key, mode_key = ROBOT_STATUS_DEFINITIONS.get(
            key, ROBOT_STATUS_DEFINITIONS["STATUS_UNKNOWN"]
        )
        return {
            "status_key": key,
            "color_key": color_key,
            "color": ROBOT_STATUS_COLORS[color_key],
            "display_mode": ROBOT_STATUS_DISPLAY_MODES[mode_key],
            "text": ROBOT_STATUS_TEXTS.get(key, ROBOT_STATUS_TEXTS["STATUS_UNKNOWN"]),
            "reason": str(snapshot.get("reason", "")),
        }

    def update_snapshot(self, robot, snapshot):
        robot = int(robot)
        if robot not in ACTIVE_ROBOTS:
            return
        result = self.classify(snapshot, robot)
        if self._last_status.get(robot) != result:
            self._last_status[robot] = result
            self.status_changed.emit(robot, result)
