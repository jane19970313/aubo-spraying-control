"""Publish measured joint states from all active ARCS robots to ROS 2."""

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
                            self.error_occurred.emit(
                                f"Robot {robot_number}: {type(exc).__name__}: {exc}"
                            )
                            continue

                    try:
                        state = entry["robot"].getRobotState()
                        positions, speeds = read_joint_state(state)
                        entry["positions"] = positions
                        entry["speeds"] = speeds
                    except Exception as exc:
                        self._disconnect(entry)
                        self.connection_changed.emit(
                            False,
                            f"Robot {robot_number}: ARCS state read lost; reconnecting.",
                        )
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
