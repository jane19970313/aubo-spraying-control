#!/usr/bin/env python3
"""Plan an AUBO initial approach with MoveIt and optionally stream it via ARCS.

The default mode is plan-only. Physical execution requires the explicit
--execute flag. MoveIt is used only for planning; ARCS trackJoint is the
only motion executor.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import pyaubo_sdk
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes

WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE))
from aubo_station.config import ACTIVE_ROBOTS, AUBO_ARCS_SETTING

REQUEST_TIMEOUT_MS = 30000
TRACK_SAMPLE_PERIOD_S = 0.04
TRACK_SMOOTH_SCALE = 0.5
TRACK_DELAY_SCALE = 1.0
PLAN_TIMEOUT_S = 20.0
JOINT_STATE_TIMEOUT_S = 8.0
MOTION_TIMEOUT_S = 300.0
POLL_PERIOD_S = 0.05
SETTLE_TIME_S = 0.5
TARGET_TOLERANCE_RAD = math.radians(0.5)
START_MATCH_TOLERANCE_RAD = math.radians(2.0)
JOINT_SUFFIXES = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)


def check_rc(ret, operation):
    if ret != 0:
        raise RuntimeError(f"{operation} failed: return code {ret}")


def joint_names(robot_id):
    prefix = f"robot{robot_id}_"
    return [prefix + suffix for suffix in JOINT_SUFFIXES]


def load_first_json_target(path):
    import json

    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Joint JSON not found: {path}")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"Could not read joint JSON: {exc}") from exc

    if not isinstance(data, list) or not data:
        raise ValueError("Expected a non-empty JSON list of robot groups")
    group = data[0]
    if not isinstance(group, dict):
        raise ValueError("The first JSON group must be an object")
    joints = group.get("joints")
    if not isinstance(joints, list) or not joints:
        raise ValueError("The first JSON group has no joint waypoints")
    target = joints[0]
    if not isinstance(target, list) or len(target) != 6:
        raise ValueError("The first JSON joint waypoint must contain six values")
    try:
        target = [float(value) for value in target]
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Invalid joint value in first JSON waypoint: {exc}") from exc
    if not all(math.isfinite(value) for value in target):
        raise ValueError("The first JSON joint waypoint contains a non-finite value")
    return target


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


def validate_target_limits(config, start, target):
    physical_min = list(config.getJointMinPositions())
    physical_max = list(config.getJointMaxPositions())
    active_min = list(config.getLimitJointMinPositions())
    active_max = list(config.getLimitJointMaxPositions())
    if not all(len(values) == 6 for values in
               (physical_min, physical_max, active_min, active_max)):
        raise RuntimeError("Expected six-axis joint limits from ARCS")

    lower = [max(physical_min[i], active_min[i]) for i in range(6)]
    upper = [min(physical_max[i], active_max[i]) for i in range(6)]
    for i in range(6):
        if not (lower[i] <= target[i] <= upper[i]):
            raise RuntimeError(
                f"JSON target J{i + 1}={math.degrees(target[i]):.3f} deg "
                f"is outside ARCS active limits "
                f"[{math.degrees(lower[i]):.3f}, {math.degrees(upper[i]):.3f}] deg"
            )
        if not (lower[i] <= start[i] <= upper[i]):
            raise RuntimeError(f"Measured start J{i + 1} is outside ARCS active limits")


def wait_for_joint_states(node, active_robots):
    required = {name for robot_id in active_robots for name in joint_names(robot_id)}
    latest = {"names": set()}

    def callback(message):
        latest["names"] = set(message.name)

    subscription = node.create_subscription(JointState, "/joint_states", callback, 10)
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


def make_goal(robot_id, start, target):
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = f"robot{robot_id}_arm"
    request.planner_id = "RRTConnectkConfigDefault"
    request.num_planning_attempts = 5
    request.allowed_planning_time = 10.0
    request.max_velocity_scaling_factor = 0.5
    request.max_acceleration_scaling_factor = 0.5

    request.start_state.is_diff = True
    request.start_state.joint_state.name = joint_names(robot_id)
    request.start_state.joint_state.position = list(start)

    constraints = Constraints()
    for name, value in zip(joint_names(robot_id), target):
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = value
        constraint.tolerance_above = 0.001
        constraint.tolerance_below = 0.001
        constraint.weight = 1.0
        constraints.joint_constraints.append(constraint)
    request.goal_constraints.append(constraints)

    # MoveGroup must return a plan only. The robot is never executed by MoveIt.
    goal.planning_options.plan_only = True
    goal.planning_options.replan = False
    return goal


def duration_seconds(duration):
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def extract_timed_trajectory(robot_id, trajectory, start):
    jt = trajectory.joint_trajectory
    expected_names = joint_names(robot_id)
    if set(jt.joint_names) != set(expected_names) or len(jt.joint_names) != 6:
        raise RuntimeError(
            "MoveIt returned an unexpected joint set: "
            f"{jt.joint_names}; expected {expected_names}"
        )
    order = [jt.joint_names.index(name) for name in expected_names]
    times = []
    positions = []
    for index, point in enumerate(jt.points):
        if len(point.positions) != 6:
            raise RuntimeError(f"MoveIt trajectory point {index} has no six joint positions")
        times.append(duration_seconds(point.time_from_start))
        positions.append([float(point.positions[j]) for j in order])
    if len(times) < 2:
        raise RuntimeError("MoveIt returned fewer than two trajectory points")
    if not all(math.isfinite(t) for t in times):
        raise RuntimeError("MoveIt trajectory contains a non-finite timestamp")
    for index in range(1, len(times)):
        if times[index] <= times[index - 1]:
            raise RuntimeError("MoveIt trajectory timestamps are not strictly increasing")
    if times[0] > 1e-6:
        raise RuntimeError(f"MoveIt trajectory does not start at t=0 ({times[0]:.6f}s)")

    start_error = max(abs(positions[0][i] - start[i]) for i in range(6))
    if start_error > START_MATCH_TOLERANCE_RAD:
        raise RuntimeError(
            "MoveIt trajectory start does not match the measured ARCS state: "
            f"max difference={math.degrees(start_error):.3f} deg"
        )
    return times, positions


def interpolate_trajectory(times, positions, sample_time, segment_index):
    while segment_index < len(times) - 2 and times[segment_index + 1] < sample_time:
        segment_index += 1
    t0, t1 = times[segment_index], times[segment_index + 1]
    ratio = min(1.0, max(0.0, (sample_time - t0) / (t1 - t0)))
    q0, q1 = positions[segment_index], positions[segment_index + 1]
    return ([q0[j] + ratio * (q1[j] - q0[j]) for j in range(6)], segment_index)


def resample_trajectory(times, positions):
    duration = times[-1]
    if not math.isfinite(duration) or duration <= 0.0:
        raise RuntimeError("MoveIt trajectory duration must be positive")
    intervals = max(1, int(math.ceil(duration / TRACK_SAMPLE_PERIOD_S)))
    period = duration / intervals
    samples = []
    segment_index = 0
    for index in range(intervals + 1):
        sample_time = duration if index == intervals else index * period
        sample, segment_index = interpolate_trajectory(
            times, positions, sample_time, segment_index
        )
        samples.append(sample)
    samples[0] = list(positions[0])
    samples[-1] = list(positions[-1])
    return samples, period


def stream_track_joint(motion, samples, period):
    if not hasattr(motion, "trackJoint"):
        raise RuntimeError("ARCS MotionControl has no trackJoint method")
    if not samples or len(samples) < 2:
        raise RuntimeError("No valid trackJoint samples were generated")

    start_time = time.monotonic()
    max_lateness = 0.0
    max_call_time = 0.0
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
        max_call_time = max(max_call_time, time.monotonic() - call_start)

    end_time = start_time + (len(samples) - 1) * period
    while time.monotonic() < end_time:
        time.sleep(min(0.001, max(0.0, end_time - time.monotonic())))

    print(
        "TRACKJOINT TIMING: "
        f"planned={(len(samples) - 1) * period:.6f}s, "
        f"max_start_lateness={max_lateness * 1000.0:.3f}ms, "
        f"max_call_duration={max_call_time * 1000.0:.3f}ms"
    )


def wait_for_target(robot, motion, target):
    deadline = time.monotonic() + MOTION_TIMEOUT_S
    settled_since = None
    while time.monotonic() < deadline:
        state = read_robot_state(robot)
        if state["collision"] or not state["within_limits"]:
            raise RuntimeError("ARCS safety condition detected while settling")
        errors = [abs(state["joints"][i] - target[i]) for i in range(6)]
        queues_empty = motion.getQueueSize() == 0 and motion.getTrajectoryQueueSize() == 0
        settled = state["steady"] and queues_empty and max(errors) <= TARGET_TOLERANCE_RAD
        if settled:
            if settled_since is None:
                settled_since = time.monotonic()
            elif time.monotonic() - settled_since >= SETTLE_TIME_S:
                return state
        else:
            settled_since = None
        time.sleep(POLL_PERIOD_S)
    raise TimeoutError("ARCS did not settle at the planned initial-approach target")


def main():
    parser = argparse.ArgumentParser(
        description="Plan an AUBO initial approach with MoveIt; execute only with --execute"
    )
    parser.add_argument("--robot-id", type=int, default=1, choices=(1, 2, 3))
    parser.add_argument("--json", required=True, help="Path to the .joints.json trajectory file")
    parser.add_argument("--execute", action="store_true", help="Stream the MoveIt plan to ARCS trackJoint")
    args = parser.parse_args()

    robot_id = args.robot_id
    if robot_id not in ACTIVE_ROBOTS:
        raise RuntimeError(f"Robot {robot_id} is not in ACTIVE_ROBOTS={ACTIVE_ROBOTS}")
    target = load_first_json_target(args.json)
    setting = AUBO_ARCS_SETTING[robot_id]

    rpc = pyaubo_sdk.RpcClient()
    connected = False
    node = None
    try:
        rpc.setRequestTimeout(REQUEST_TIMEOUT_MS)
        check_rc(rpc.connect(setting["host"], int(setting["port"])), "ARCS RPC connect")
        connected = True
        rpc.login(setting["username"], setting["password"])
        robot_name = setting["robot_name"]
        available = rpc.getRobotNames()
        if robot_name not in available:
            raise RuntimeError(f"ARCS robot '{robot_name}' is not available; found {available}")

        robot = rpc.getRobotInterface(robot_name)
        motion = robot.getMotionControl()
        config = robot.getRobotConfig()
        state = require_robot_ready(robot, motion)
        start = state["joints"]
        validate_target_limits(config, start, target)

        print("\n========== MOVEIT INITIAL APPROACH TEST ==========")
        print(f"Robot: {robot_name} (Robot {robot_id})")
        print(f"Planning group: robot{robot_id}_arm")
        print(f"JSON target [deg]: {[round(math.degrees(v), 3) for v in target]}")
        print(f"ARCS start [deg]:  {[round(math.degrees(v), 3) for v in start]}")
        print("Mode:", "PLAN + EXECUTE via ARCS trackJoint" if args.execute else "PLAN ONLY (no robot motion)")
        print("==================================================\n")

        rclpy.init()
        node = Node(f"moveit_initial_approach_test_robot{robot_id}")
        wait_for_joint_states(node, ACTIVE_ROBOTS)
        client = ActionClient(node, MoveGroup, "/move_action")
        if not client.wait_for_server(timeout_sec=10.0):
            raise TimeoutError("MoveIt /move_action server is not available")

        goal = make_goal(robot_id, start, target)
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=5.0)
        if not send_future.done():
            raise TimeoutError("Timed out while submitting the MoveIt planning request")
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("MoveIt rejected the initial-approach planning request")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=PLAN_TIMEOUT_S + 5.0)
        if not result_future.done():
            goal_handle.cancel_goal_async()
            raise TimeoutError("MoveIt planning timed out")
        wrapped = result_future.result()
        result = wrapped.result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt planning failed with error code {result.error_code.val}")

        times, positions = extract_timed_trajectory(robot_id, result.planned_trajectory, start)
        samples, period = resample_trajectory(times, positions)
        duration = times[-1]
        print("MoveIt plan: SUCCESS")
        print(f"Time-parameterized duration: {duration:.6f}s")
        print(f"TrackJoint targets: {len(samples)}")
        print(f"Uniform TrackJoint interval: {period * 1000.0:.3f}ms")
        print(f"Planned final joints [deg]: {[round(math.degrees(v), 3) for v in positions[-1]]}")

        if not args.execute:
            print("PLAN ONLY: no motion command was sent to ARCS.")
            return 0

        # Recheck the physical state immediately before the first motion command.
        fresh = require_robot_ready(robot, motion)
        drift = max(abs(fresh["joints"][i] - start[i]) for i in range(6))
        if drift > START_MATCH_TOLERANCE_RAD:
            raise RuntimeError(
                "Robot moved after planning; refusing to execute stale plan "
                f"(max drift={math.degrees(drift):.3f} deg)"
            )

        print("Starting ARCS trackJoint execution of the MoveIt plan...")
        stream_track_joint(motion, samples, period)
        final_state = wait_for_target(robot, motion, positions[-1])
        print("PASS: initial approach completed and final joint position settled.")
        print("Final joints [deg]:", [round(math.degrees(v), 3) for v in final_state["joints"]])
        return 0

    except Exception as exc:
        print(f"MOVEIT INITIAL APPROACH ERROR: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if connected:
            try:
                rpc.disconnect()
            except Exception as exc:
                print(f"ARCS RPC disconnect warning: {exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
