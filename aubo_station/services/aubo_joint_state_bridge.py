"""Publish measured joint states from all active ARCS robots to ROS 2."""

import math
import threading
import time

from PySide6.QtCore import QThread, Signal

from ..config import ACTIVE_ROBOTS, AUBO_ARCS_SETTING
from .aubo_sdk_connection import connect_arcs, read_joint_state


JOINT_SUFFIXES = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)


class AuboJointStateBridge(QThread):
    """Read-only bridge with independent reconnect handling for each robot."""

    connection_changed = Signal(bool, str)
    robot_state_snapshot = Signal(int, dict)
    motion_ready_changed = Signal(int, bool, str)
    error_occurred = Signal(str)

    def __init__(self, parent=None, poll_interval_s=0.1):
        super().__init__(parent)
        self.poll_interval_s = max(0.05, float(poll_interval_s))
        self._stop_event = threading.Event()

    def stop(self):
        self._stop_event.set()

    def shutdown(self):
        self.stop()
        self.wait(5000)

    @staticmethod
    def _read_motion_readiness(state):
        """Evaluate only whether the existing START readiness gate is satisfied."""
        safety_value = state.getSafetyModeType()
        safety_mode = getattr(safety_value, "name", str(safety_value).rsplit(".", 1)[-1])
        robot_mode_value = state.getRobotModeType()
        robot_mode = getattr(
            robot_mode_value, "name", str(robot_mode_value).rsplit(".", 1)[-1]
        )
        powered = bool(state.isPowerOn())
        collision = bool(state.isCollisionOccurred())
        within_limits = bool(state.isWithinSafetyLimits())
        steady = bool(state.isSteady())
        ready = (
            robot_mode.strip().lower() == "running"
            and safety_mode.strip().lower() == "normal"
            and powered and steady and not collision and within_limits
        )
        if ready:
            return True, "ARCS motion state is ready."
        reasons = []
        if robot_mode.strip().lower() != "running":
            reasons.append(f"robot mode is {robot_mode}, not Running")
        if safety_mode.strip().lower() != "normal":
            reasons.append(f"safety mode is {safety_mode}")
        if not powered:
            reasons.append("robot power is OFF")
        if not steady:
            reasons.append("robot is not steady")
        if collision:
            reasons.append("collision detected")
        if not within_limits:
            reasons.append("outside safety limits")
        return False, "; ".join(reasons)

    @staticmethod
    def _disconnect(entry):
        rpc = entry.get("rpc")
        if rpc is not None:
            try:
                rpc.disconnect()
            except Exception:
                pass
        entry["rpc"] = None
        entry["robot"] = None
        entry["next_retry"] = time.monotonic() + 2.0

    def run(self):
        import rclpy
        from rclpy.context import Context
        from sensor_msgs.msg import JointState

        context = Context()
        node = None
        try:
            rclpy.init(context=context)
            node = rclpy.create_node(
                "aubo_arcs_joint_state_bridge",
                context=context,
            )
            publisher = node.create_publisher(JointState, "/joint_states", 10)

            robots = {}
            for robot_number in ACTIVE_ROBOTS:
                robots[robot_number] = {
                    "rpc": None,
                    "robot": None,
                    "positions": None,
                    "speeds": None,
                    "next_retry": 0.0,
                }

            joint_names = [
                f"robot{robot_number}_{suffix}"
                for robot_number in ACTIVE_ROBOTS
                for suffix in JOINT_SUFFIXES
            ]

            while not self._stop_event.is_set():
                for robot_number in ACTIVE_ROBOTS:
                    if self._stop_event.is_set():
                        break

                    entry = robots[robot_number]
                    if entry["rpc"] is None:
                        if time.monotonic() < entry["next_retry"]:
                            continue
                        try:
                            rpc, robot, state = connect_arcs(
                                AUBO_ARCS_SETTING.get(robot_number, {})
                            )
                            entry["rpc"] = rpc
                            entry["robot"] = robot
                            entry["positions"], entry["speeds"] = read_joint_state(state)
                            self.connection_changed.emit(
                                True,
                                f"Robot {robot_number}: ARCS connected "
                                f"({AUBO_ARCS_SETTING[robot_number]['robot_name']}).",
                            )
                        except Exception as exc:
                            entry["next_retry"] = time.monotonic() + 2.0
                            self.connection_changed.emit(
                                False,
                                f"Robot {robot_number}: ARCS connection failed: {exc}",
                            )
                            self.robot_state_snapshot.emit(robot_number, {"connected": False, "reason": str(exc)})
                            self.motion_ready_changed.emit(robot_number, False, "ARCS is disconnected.")
                            self.error_occurred.emit(
                                f"Robot {robot_number}: {type(exc).__name__}: {exc}"
                            )
                            continue

                    try:
                        state = entry["robot"].getRobotState()
                        positions, speeds = read_joint_state(state)
                        entry["positions"] = positions
                        entry["speeds"] = speeds
                        runtime_state = "UNKNOWN"
                        try:
                            runtime_machine = entry["rpc"].getRuntimeMachine()
                            for runtime_getter in (
                                "getRuntimeState", "getStatus", "getExecutionStatus"
                            ):
                                getter = getattr(runtime_machine, runtime_getter, None)
                                if getter is None:
                                    continue
                                try:
                                    runtime_value = getter()
                                    runtime_name = getattr(
                                        runtime_value, "name",
                                        str(runtime_value).rsplit(".", 1)[-1],
                                    )
                                    runtime_name = str(runtime_name).strip()
                                    if runtime_name and runtime_name.upper() not in {
                                        "UNKNOWN", "NONE"
                                    }:
                                        runtime_state = runtime_name
                                        break
                                except Exception:
                                    continue
                        except Exception:
                            pass
                        joint_temperatures = None
                        joint_temperature_error = ""
                        try:
                            values = [float(value) for value in state.getJointTemperatures()]
                            if len(values) != 6 or not all(math.isfinite(value) for value in values):
                                raise RuntimeError(
                                    f"Expected six finite joint temperatures, received {len(values)} values."
                                )
                            joint_temperatures = values
                        except Exception as temperature_exc:
                            joint_temperature_error = str(temperature_exc)

                        try:
                            safety_value = state.getSafetyModeType()
                            robot_mode_value = state.getRobotModeType()
                            snapshot = {
                                "connected": True,
                                "safety_mode": getattr(safety_value, "name", str(safety_value).rsplit(".", 1)[-1]),
                                "robot_mode": getattr(robot_mode_value, "name", str(robot_mode_value).rsplit(".", 1)[-1]),
                                "runtime_state": runtime_state,
                                "power_on": bool(state.isPowerOn()),
                                "collision": bool(state.isCollisionOccurred()),
                                "within_safety_limits": bool(state.isWithinSafetyLimits()),
                                "steady": bool(state.isSteady()),
                                "joint_positions": list(positions),
                                "joint_speeds": list(speeds),
                                "joint_temperatures": joint_temperatures,
                                "joint_temperature_error": joint_temperature_error,
                            }
                        except Exception as status_exc:
                            snapshot = {"connected": True, "reason": f"Status read incomplete: {status_exc}"}
                        self.robot_state_snapshot.emit(robot_number, snapshot)
                        motion_ready, motion_reason = self._read_motion_readiness(state)
                        self.motion_ready_changed.emit(robot_number, motion_ready, motion_reason)
                    except Exception as exc:
                        self._disconnect(entry)
                        self.connection_changed.emit(
                            False,
                            f"Robot {robot_number}: ARCS state read lost; reconnecting.",
                        )
                        self.robot_state_snapshot.emit(robot_number, {"connected": False, "reason": "ARCS state unavailable"})
                        self.motion_ready_changed.emit(robot_number, False, "ARCS robot state is unavailable.")
                        self.error_occurred.emit(
                            f"Robot {robot_number}: {type(exc).__name__}: {exc}"
                        )

                # Publish only after every active robot has supplied a real sample.
                # On a later disconnect, retain that robot's last measured sample
                # while its own RPC connection retries; never substitute zeroes.
                if all(
                    robots[number]["positions"] is not None
                    and robots[number]["speeds"] is not None
                    for number in ACTIVE_ROBOTS
                ):
                    message = JointState()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.name = list(joint_names)
                    message.position = [
                        value
                        for number in ACTIVE_ROBOTS
                        for value in robots[number]["positions"]
                    ]
                    message.velocity = [
                        value
                        for number in ACTIVE_ROBOTS
                        for value in robots[number]["speeds"]
                    ]
                    publisher.publish(message)

                self._stop_event.wait(self.poll_interval_s)
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok(context=context):
                rclpy.shutdown(context=context)
