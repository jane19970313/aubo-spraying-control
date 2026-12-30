#!/usr/bin/env python3
"""Plan an AUBO HOME move with MoveIt and optionally execute via ARCS trackJoint.

The target is six zero-radian joint positions. The default mode is plan-only;
physical execution requires the explicit --execute flag. MoveIt plans only.
ARCS trackJoint is the sole motion executor.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import pyaubo_sdk
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE))

from aubo_station.config import ACTIVE_ROBOTS, AUBO_ARCS_SETTING
from aubo_control.modules import (
    START_STATE_MATCH_TOLERANCE_RAD,
    joint_names,
    request_joint_motion_plan,
)

REQUEST_TIMEOUT_MS = 30000
TRACK_SMOOTH_SCALE = 0.5
TRACK_DELAY_SCALE = 1.0
PLAN_TIMEOUT_S = 20.0
JOINT_STATE_TIMEOUT_S = 8.0
MOTION_TIMEOUT_S = 300.0
POLL_PERIOD_S = 0.05
SETTLE_TIME_S = 0.5
TARGET_TOLERANCE_RAD = math.radians(0.5)

HOME_JOINTS_RAD = [0.0] * 6


def check_rc(ret, operation):
    if ret != 0:
        raise RuntimeError(f"{operation} failed: return code {ret}")


def read_robot_state(robot):
    state = robot.getRobotState()
    return {
        "joints": list(state.getJointPositions()),
        "steady": bool(state.isSteady()),
        "collision": bool(state.isCollisionOccurred()),
        "within_limits": bool(state.isWithinSafetyLimits()),
        "safety": state.getSafetyModeType(),
        "mode": state.getRobotModeType(),
        "power": bool(state.isPowerOn()),
    }


def require_robot_ready(robot, motion):
    state = read_robot_state(robot)
    if state["mode"] != pyaubo_sdk.RobotModeType.Running:
        raise RuntimeError(f"ARCS robot mode is not Running: {state['mode']}")
    if state["safety"] != pyaubo_sdk.SafetyModeType.Normal:
        raise RuntimeError(f"ARCS safety mode is not Normal: {state['safety']}")
    if not state["power"]:
        raise RuntimeError("ARCS robot power is OFF")
    if not state["steady"]:
        raise RuntimeError("ARCS robot is not steady")
    if state["collision"] or not state["within_limits"]:
        raise RuntimeError("ARCS reports collision or a safety-limit condition")
    if motion.getQueueSize() != 0 or motion.getTrajectoryQueueSize() != 0:
        raise RuntimeError("ARCS motion queue is not empty")
    if len(state["joints"]) != 6:
        raise RuntimeError("Expected six measured joints from ARCS")
    return state


def validate_home_limits(config, start):
    physical_min = list(config.getJointMinPositions())
    physical_max = list(config.getJointMaxPositions())
    active_min = list(config.getLimitJointMinPositions())
    active_max = list(config.getLimitJointMaxPositions())
    if not all(
        len(values) == 6
        for values in (physical_min, physical_max, active_min, active_max)
    ):
        raise RuntimeError("Expected six-axis joint limits from ARCS")

    lower = [max(physical_min[i], active_min[i]) for i in range(6)]
    upper = [min(physical_max[i], active_max[i]) for i in range(6)]
    for i, target in enumerate(HOME_JOINTS_RAD):
        if not (lower[i] <= target <= upper[i]):
            raise RuntimeError(
                f"HOME J{i + 1}=0 deg is outside ARCS active limits "
                f"[{math.degrees(lower[i]):.3f}, {math.degrees(upper[i]):.3f}] deg"
            )
        if not (lower[i] <= start[i] <= upper[i]):
            raise RuntimeError(
                f"Measured start J{i + 1} is outside ARCS active limits"
            )


def wait_for_joint_states(node, active_robots):
    required = {
        name
        for robot_id in active_robots
        for name in joint_names(robot_id)
    }
    latest = {"names": set()}

    def callback(message):
        latest["names"] = set(message.name)

    subscription = node.create_subscription(
        JointState, "/joint_states", callback, 10
    )
    deadline = time.monotonic() + JOINT_STATE_TIMEOUT_S
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if required.issubset(latest["names"]):
                return
        missing = sorted(required - latest["names"])
        raise TimeoutError(
            "MoveIt joint-state monitor input is incomplete; missing from "
            f"/joint_states: {missing}"
        )
    finally:
        node.destroy_subscription(subscription)


def stream_track_joint(motion, samples, period):
    if not hasattr(motion, "trackJoint"):
        raise RuntimeError("ARCS MotionControl has no trackJoint method")
    if not samples or len(samples) < 2:
        raise RuntimeError("No valid trackJoint samples were generated")

    start_time = time.monotonic()
    max_lateness = 0.0
    max_call_time = 0.0

    # The first sample is the measured start state; stream the remaining samples.
    for index, target in enumerate(samples[1:], start=1):
        deadline = start_time + (index - 1) * period
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            if remaining > 0.002:
                time.sleep(remaining - 0.001)
            else:
                while time.monotonic() < deadline:
                    pass
                break

        call_start = time.monotonic()
        lateness = call_start - deadline
        max_lateness = max(max_lateness, lateness)
        if lateness > 0.001:
            print(
                f"WARNING: trackJoint sample {index}/{len(samples) - 1} "
                f"started {lateness * 1000.0:.3f}ms late; continuing."
            )

        check_rc(
            motion.trackJoint(
                target,
                period,
                TRACK_SMOOTH_SCALE,
                TRACK_DELAY_SCALE,
            ),
            f"trackJoint sample {index}/{len(samples) - 1}",
        )
        max_call_time = max(
            max_call_time, time.monotonic() - call_start
        )

    end_time = start_time + (len(samples) - 1) * period
    while time.monotonic() < end_time:
        time.sleep(min(0.001, max(0.0, end_time - time.monotonic())))

    print(
        "TRACKJOINT TIMING: "
        f"planned={(len(samples) - 1) * period:.6f}s, "
        f"max_start_lateness={max_lateness * 1000.0:.3f}ms, "
        f"max_call_duration={max_call_time * 1000.0:.3f}ms"
    )


def wait_for_home(robot, motion):
    deadline = time.monotonic() + MOTION_TIMEOUT_S
    settled_since = None

    while time.monotonic() < deadline:
        state = read_robot_state(robot)
        if state["collision"] or not state["within_limits"]:
            raise RuntimeError(
                "ARCS safety condition detected while moving to HOME"
            )

        errors = [
            abs(state["joints"][i] - HOME_JOINTS_RAD[i])
            for i in range(6)
        ]
        queues_empty = (
            motion.getQueueSize() == 0
            and motion.getTrajectoryQueueSize() == 0
        )
        settled = (
            state["steady"]
            and queues_empty
            and max(errors) <= TARGET_TOLERANCE_RAD
        )

        if settled:
            if settled_since is None:
                settled_since = time.monotonic()
            elif time.monotonic() - settled_since >= SETTLE_TIME_S:
                return state
        else:
            settled_since = None

        print(
            "HOME joint errors [deg]:",
            [round(math.degrees(error), 3) for error in errors],
            f"steady={state['steady']}, queues_empty={queues_empty}",
        )
        time.sleep(POLL_PERIOD_S)

    raise TimeoutError(
        "ARCS did not confirm the zero-radian HOME position before timeout"
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Plan an AUBO zero-radian HOME move with MoveIt; "
            "execute only with --execute"
        )
    )
    parser.add_argument(
        "--robot-id", type=int, default=1, choices=(1, 2, 3),
        help="Robot number from ACTIVE_ROBOTS (default: 1)",
    )
    parser.add_argument(
        "--execute", action="store_true",
        help="Execute the planned path through ARCS trackJoint",
    )
    args = parser.parse_args()

    robot_id = args.robot_id
    if robot_id not in ACTIVE_ROBOTS:
        raise RuntimeError(
            f"Robot {robot_id} is not in ACTIVE_ROBOTS={ACTIVE_ROBOTS}"
        )

    setting = AUBO_ARCS_SETTING[robot_id]
    rpc = pyaubo_sdk.RpcClient()
    connected = False
    node = None

    try:
        print("Connecting to configured ARCS endpoint...")
        rpc.setRequestTimeout(REQUEST_TIMEOUT_MS)
        check_rc(
            rpc.connect(setting["host"], int(setting["port"])),
            "ARCS RPC connect",
        )
        connected = True
        rpc.login(setting["username"], setting["password"])

        robot_name = setting["robot_name"]
        available = rpc.getRobotNames()
        print("Available robots:", available)
        if robot_name not in available:
            raise RuntimeError(
                f"ARCS robot '{robot_name}' is not available; found {available}"
            )

        robot = rpc.getRobotInterface(robot_name)
        motion = robot.getMotionControl()
        config = robot.getRobotConfig()
        state = require_robot_ready(robot, motion)
        start = state["joints"]
        validate_home_limits(config, start)

        movement_deg = [
            math.degrees(HOME_JOINTS_RAD[i] - start[i])
            for i in range(6)
        ]

        print("\n========== MOVEIT HOME APPROACH TEST ==========")
        print(f"Robot: {robot_name} (Robot {robot_id})")
        print(f"Planning group: robot{robot_id}_arm")
        print("Target HOME joints [deg]: [0, 0, 0, 0, 0, 0]")
        print("ARCS start joints [deg]:",
              [round(math.degrees(value), 3) for value in start])
        print("Joint movement [deg]:",
              [round(value, 3) for value in movement_deg])
        print(
            "Mode:",
            "PLAN + EXECUTE via ARCS trackJoint"
            if args.execute else "PLAN ONLY (no robot motion)",
        )
        print("===============================================\n")

        if max(abs(value) for value in start) <= TARGET_TOLERANCE_RAD:
            print("Robot is already at the zero-radian HOME position.")
            return 0

        rclpy.init()
        node = Node(f"moveit_home_approach_test_robot{robot_id}")
        wait_for_joint_states(node, ACTIVE_ROBOTS)

        times, positions, samples, period = request_joint_motion_plan(
            node,
            robot_id,
            start,
            HOME_JOINTS_RAD,
            plan_timeout_s=PLAN_TIMEOUT_S,
        )

        print("MoveIt plan: SUCCESS")
        print(f"Time-parameterized duration: {times[-1]:.6f}s")
        print(f"TrackJoint targets: {len(samples)}")
        print(f"Uniform TrackJoint interval: {period * 1000.0:.3f}ms")
        print(
            "Planned final joints [deg]:",
            [round(math.degrees(value), 3) for value in positions[-1]],
        )

        if not args.execute:
            print("PLAN ONLY: no motion command was sent to ARCS.")
            return 0

        # Recheck the physical state immediately before the first motion command.
        fresh = require_robot_ready(robot, motion)
        drift = max(
            abs(fresh["joints"][i] - start[i]) for i in range(6)
        )
        if drift > START_STATE_MATCH_TOLERANCE_RAD:
            raise RuntimeError(
                "Robot moved after planning; refusing to execute stale plan "
                f"(max drift={math.degrees(drift):.3f} deg)"
            )

        print("Starting ARCS trackJoint execution of the MoveIt HOME plan...")
        stream_track_joint(motion, samples, period)
        final_state = wait_for_home(robot, motion)

        print("\nPASS: all six joints reached zero and the robot is steady.")
        print(
            "Final joints [deg]:",
            [round(math.degrees(value), 3) for value in final_state["joints"]],
        )
        return 0

    except Exception as exc:
        print(
            f"MOVEIT HOME APPROACH ERROR: {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        return 1

    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if connected:
            try:
                rpc.disconnect()
                print("ARCS RPC disconnected.")
            except Exception as exc:
                print(f"ARCS RPC disconnect warning: {exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
