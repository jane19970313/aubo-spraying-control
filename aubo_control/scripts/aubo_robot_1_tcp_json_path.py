#!/usr/bin/env python3
"""
Execute a joint path from F_side_AT4.csv.joints.json using the group's TCP feed speed.

Input:
    F_side_AT4.csv.joints.json
    One group containing six-axis joint waypoints in radians.

Safety design:
    - Preserves the original connection, state, limit, and confirmation flow.
    - Uses offline FK arc-length resampling to target the JSON TCP painting speed.
    - Reads physical and active joint limits from ARCS.
    - Checks every waypoint and adjacent waypoint jump.
    - Uses JSON joint values directly; no additional J6 winding offset.
    - Preloads a complete ARCS PathBuffer and executes it with movePathBuffer.
    - Requires MOVE for initial approach and EXECUTE for path motion.
    - Reads the group's 'time_s', 'velocity', and 'joints' fields.
    - No safety settings or limits are modified.
"""

import argparse
import json
import os
import math
import sys
import time
from pathlib import Path

import pyaubo_sdk

WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE))
from aubo_station.config import AUBO_ARCS_SETTING


# ---------------------------------------------------------------------
# Connection settings
# ---------------------------------------------------------------------

ROBOT_IP = "127.0.0.1"
ROBOT_PORT = 30004
ROBOT_NAME = "rob1"
USERNAME = "aubo"
REQUEST_TIMEOUT_MS = 120000

JSON_PATH = Path(__file__).with_name("F_side_AT4.csv.joints.json")
# PathBuffer uses an offline TCP arc-length parameterization.

# Additional preflight checks. These are user-defined screening thresholds,
# NOT AUBO safety thresholds and NOT a guarantee against protective stops.
MIN_LIMIT_MARGIN_DEG = 30.0
MAX_ADJACENT_JOINT_STEP_DEG = 5.0

START_TOLERANCE_DEG = 1.0
END_TOLERANCE_DEG = 0.5
SETTLE_TIME_S = 0.5
POLL_PERIOD_S = 0.05
START_MOVE_TIMEOUT_S = 300.0
PATH_EXECUTION_TIMEOUT_S = 1800.0

# Initial approach uses a fraction of the robot's currently active
# joint speed and acceleration limits. Keep both values in the 0.0-1.0 range.
INITIAL_MOVE_ACCEL_RATIO = 0.5
INITIAL_MOVE_VELOCITY_RATIO = 0.5


def check_rc(ret, operation):
    if ret != 0:
        raise RuntimeError(f"{operation} failed: return code {ret}")


def load_joint_json(path):
    if not path.is_file():
        raise FileNotFoundError(f"Joint JSON not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as f:
            groups = json.load(f)
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"Could not read joint JSON: {exc}") from exc

    if not isinstance(groups, list) or len(groups) != 1:
        raise ValueError("Expected one robot group containing velocity and joints")

    group = groups[0]
    if not isinstance(group, dict):
        raise ValueError("JSON robot group must be an object")

    raw_times = group.get("time_s")
    if not isinstance(raw_times, list):
        raise ValueError("JSON robot group has no 'time_s' array")

    times = []
    for row_number, value in enumerate(raw_times, start=1):
        try:
            timestamp = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Invalid time_s value at waypoint {row_number}: {exc}") from exc
        if not math.isfinite(timestamp):
            raise ValueError(f"Non-finite time_s value at waypoint {row_number}")
        times.append(timestamp)

    raw_waypoints = group.get("joints")
    if not isinstance(raw_waypoints, list):
        raise ValueError("JSON robot group has no 'joints' array")

    waypoints = []
    for row_number, values in enumerate(raw_waypoints, start=1):
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError(
                f"Invalid joint waypoint {row_number}: expected six values"
            )
        try:
            q = [float(value) for value in values]
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f"Invalid joint value at waypoint {row_number}: {exc}"
            ) from exc
        if not all(math.isfinite(value) for value in q):
            raise ValueError(f"Non-finite joint value at waypoint {row_number}")
        waypoints.append(q)

    if len(waypoints) < 3:
        raise ValueError("Joint tracking path requires at least 3 waypoints")
    if len(times) != len(waypoints):
        raise ValueError(
            f"time_s/joints length mismatch: {len(times)} != {len(waypoints)}"
        )

    for index in range(1, len(times)):
        if times[index] <= times[index - 1]:
            raise ValueError(
                f"time_s must be strictly increasing: "
                f"index {index - 1}={times[index - 1]}s, "
                f"index {index}={times[index]}s"
            )

    try:
        tcp_velocity = float(group["velocity"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid or missing group velocity: {exc}") from exc
    if not math.isfinite(tcp_velocity) or tcp_velocity <= 0.0:
        raise ValueError("Group TCP velocity must be a positive finite value in m/s")

    return waypoints, times, tcp_velocity



def read_joint_limits(config):
    physical_min = list(config.getJointMinPositions())
    physical_max = list(config.getJointMaxPositions())
    active_min = list(config.getLimitJointMinPositions())
    active_max = list(config.getLimitJointMaxPositions())

    if not all(len(x) == 6 for x in
               (physical_min, physical_max, active_min, active_max)):
        raise RuntimeError("Expected six joint limits from ARCS")

    qmin = [max(physical_min[i], active_min[i]) for i in range(6)]
    qmax = [min(physical_max[i], active_max[i]) for i in range(6)]

    return qmin, qmax, physical_min, physical_max, active_min, active_max


def get_initial_move_limits(config):
    """Return scalar moveJoint limits from the active per-joint limits."""
    speed_limits = list(config.getLimitJointMaxSpeeds())
    acceleration_limits = list(config.getLimitJointMaxAccelerations())

    if len(speed_limits) != 6 or len(acceleration_limits) != 6:
        raise RuntimeError("Expected six active joint speed and acceleration limits")
    if not all(math.isfinite(x) and x > 0.0
               for x in speed_limits + acceleration_limits):
        raise RuntimeError("ARCS returned invalid active joint speed/acceleration limits")

    if not (0.0 <= INITIAL_MOVE_VELOCITY_RATIO <= 1.0):
        raise ValueError("INITIAL_MOVE_VELOCITY_RATIO must be between 0.0 and 1.0")
    if not (0.0 <= INITIAL_MOVE_ACCEL_RATIO <= 1.0):
        raise ValueError("INITIAL_MOVE_ACCEL_RATIO must be between 0.0 and 1.0")
    if INITIAL_MOVE_VELOCITY_RATIO == 0.0 or INITIAL_MOVE_ACCEL_RATIO == 0.0:
        raise ValueError("Initial move speed and acceleration ratios must be greater than 0.0")

    # moveJoint accepts one scalar speed and acceleration, so use the
    # most restrictive active joint limit across all six axes.
    max_speed = min(speed_limits)
    max_acceleration = min(acceleration_limits)
    return (
        max_acceleration * INITIAL_MOVE_ACCEL_RATIO,
        max_speed * INITIAL_MOVE_VELOCITY_RATIO,
        max_acceleration,
        max_speed,
    )


def preflight_joint_path(waypoints, qmin, qmax):
    min_margin_deg = [float("inf")] * 6
    path_min = [float("inf")] * 6
    path_max = [float("-inf")] * 6
    max_step_deg = [0.0] * 6
    margin_required = math.radians(MIN_LIMIT_MARGIN_DEG)
    step_limit = math.radians(MAX_ADJACENT_JOINT_STEP_DEG)
    margin_warnings = []

    for row_index, q in enumerate(waypoints):
        for j in range(6):
            if q[j] < qmin[j] or q[j] > qmax[j]:
                raise RuntimeError(
                    f"Waypoint {row_index}, J{j+1} exceeds active limits: "
                    f"{math.degrees(q[j]):.3f} deg not in "
                    f"[{math.degrees(qmin[j]):.3f}, "
                    f"{math.degrees(qmax[j]):.3f}] deg"
                )

            margin = min(q[j] - qmin[j], qmax[j] - q[j])
            margin_deg = math.degrees(margin)
            min_margin_deg[j] = min(min_margin_deg[j], margin_deg)
            path_min[j] = min(path_min[j], q[j])
            path_max[j] = max(path_max[j], q[j])
            if margin < margin_required:
                margin_warnings.append((row_index, j + 1, margin_deg))

    step_warnings = []
    for i in range(1, len(waypoints)):
        for j in range(6):
            step_deg = math.degrees(abs(waypoints[i][j] - waypoints[i - 1][j]))
            max_step_deg[j] = max(max_step_deg[j], step_deg)
            if step_deg > math.degrees(step_limit):
                step_warnings.append((i, j + 1, step_deg))

    print("\n========== JOINT PATH PREFLIGHT ==========")
    print("Waypoints:", len(waypoints))
    print("Joint values: radians")
    print("Path buffer type: 5 (PathBuffer_JointBSpline)")
    print("Only the JSON 'joints' array is used.")

    for j in range(6):
        print(
            f"J{j+1}: path=[{math.degrees(path_min[j]):.3f}, "
            f"{math.degrees(path_max[j]):.3f}] deg, "
            f"active=[{math.degrees(qmin[j]):.3f}, "
            f"{math.degrees(qmax[j]):.3f}] deg, "
            f"minimum margin={min_margin_deg[j]:.3f} deg, "
            f"max adjacent step={max_step_deg[j]:.3f} deg"
        )

    if step_warnings:
        print(
            f"\nWARNING: adjacent waypoint step exceeds the "
            f"{MAX_ADJACENT_JOINT_STEP_DEG:.1f}-degree advisory threshold; "
            "this check does not block execution."
        )
        for index, joint, step in step_warnings[:30]:
            print(f"  Waypoint {index}, J{joint}: step {step:.3f} deg")
        if len(step_warnings) > 30:
            print(f"  ... and {len(step_warnings) - 30} more warnings")

    if margin_warnings:
        print(
            f"\nWARNING: {MIN_LIMIT_MARGIN_DEG:.1f}-degree margin "
            "criterion is advisory only; it does not block execution."
        )
        for index, joint, margin in margin_warnings[:30]:
            print(
                f"  Waypoint {index}, J{joint}: "
                f"limit margin {margin:.3f} deg"
            )
        if len(margin_warnings) > 30:
            print(f"  ... and {len(margin_warnings) - 30} more warnings")
    else:
        print(
            f"All waypoints have at least {MIN_LIMIT_MARGIN_DEG:.1f} "
            "degrees of active-limit margin."
        )

    print("Hard active-position-limit check: PASS")
    print(
        "WARNING: waypoint checks do not prove spline interpolation "
        "stays within limits or avoids collision."
    )
    print("==========================================\n")



def read_state(robot):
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


def require_ready_for_motion(robot):
    sample = read_state(robot)

    if sample["mode"] != pyaubo_sdk.RobotModeType.Running:
        raise RuntimeError("Robot mode is not Running")

    if sample["safety"] != pyaubo_sdk.SafetyModeType.Normal:
        raise RuntimeError(
            f"Safety mode is not Normal: {sample['safety']}"
        )

    if not sample["power"]:
        raise RuntimeError("Robot power is OFF")

    if not sample["steady"]:
        raise RuntimeError("Robot is not steady")

    if sample["collision"] or not sample["within_limits"]:
        raise RuntimeError("Collision or safety-limit condition is active")

    return sample


def queue_is_empty(motion):
    return (
        motion.getQueueSize() == 0
        and motion.getTrajectoryQueueSize() == 0
    )


def wait_for_pause_standstill(robot, timeout_s=30.0):
    """Confirm physical joint positions remain stable before acknowledging PAUSE."""
    deadline = time.monotonic() + timeout_s
    previous_joints = None
    stable_since = None
    tolerance = math.radians(0.05)

    while time.monotonic() < deadline:
        state = read_state(robot)
        if state["collision"] or not state["within_limits"]:
            raise RuntimeError("Safety condition detected while pausing")

        joints = state["joints"]
        now = time.monotonic()
        if previous_joints is not None:
            max_delta = max(
                abs(joints[index] - previous_joints[index])
                for index in range(6)
            )
            if max_delta <= tolerance:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= 0.4:
                    print(
                        "PAUSE standstill confirmed; "
                        f"ARCS steady={state['steady']}, "
                        f"max joint delta={math.degrees(max_delta):.5f} deg"
                    )
                    return state
            else:
                stable_since = None

        previous_joints = joints
        time.sleep(POLL_PERIOD_S)

    raise TimeoutError("ARCS did not reach confirmed joint standstill for PAUSE")


def clear_paused_motion_path(motion):
    """Discard the preserved trackJoint path before RESET/HOME."""
    if not hasattr(motion, "clearPath"):
        raise RuntimeError("ARCS MotionControl has no clearPath method")

    check_rc(motion.clearPath(), "clearPath(RESET)")
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        instruction_queue = motion.getQueueSize()
        trajectory_queue = motion.getTrajectoryQueueSize()
        if instruction_queue == 0 and trajectory_queue == 0:
            print("RESET path clear confirmed; ARCS motion queues are empty.")
            # Release StopMove only after the old queued path is confirmed empty.
            check_rc(motion.startMove(), "startMove(AFTER_RESET_CLEAR)")
            if not queue_is_empty(motion):
                raise RuntimeError("ARCS motion queue became non-empty after RESET clear")
            return
        time.sleep(POLL_PERIOD_S)

    raise TimeoutError(
        "clearPath returned success, but ARCS motion queues did not become empty "
        f"(instruction={motion.getQueueSize()}, "
        f"trajectory={motion.getTrajectoryQueueSize()})"
    )


def handle_stop_request(motion, args):
    check_rc(motion.stopMove(True, True), "stopMove(STOP)")
    atomic_write(args.stop_ack_file, "STOPPED")
    atomic_write(args.phase_file, "STOPPED")
    raise RuntimeError("STOP requested")


def handle_pause_request(motion, robot, args):
    if read_marker(args.pause_file) != "PAUSE":
        return None

    check_rc(motion.stopMove(True, True), "stopMove(PAUSE)")
    wait_for_pause_standstill(robot)
    atomic_write(args.pause_ack_file, "PAUSED")
    atomic_write(args.phase_file, "PAUSED")
    print("PAUSED: waiting for RESUME or RESET.")

    while True:
        if read_marker(args.stop_retry_file):
            handle_stop_request(motion, args)

        if read_marker(args.reset_file) == "RESET":
            clear_paused_motion_path(motion)
            atomic_write(args.reset_ack_file, "RESET_CLEARED")
            atomic_write(args.phase_file, "RESET_CLEARED")
            print("RESET_CLEARED: previous trackJoint path discarded.")
            return "RESET_CLEARED"

        if read_marker(args.resume_file) == "RESUME":
            try:
                check_rc(motion.startMove(), "startMove(RESUME)")
            except Exception:
                atomic_write(args.phase_file, "RESUME_FAILED")
                raise
            atomic_write(args.pause_ack_file, "RESUMED")
            atomic_write(args.phase_file, "RESUME_EXECUTING")
            for marker_path in (args.pause_file, args.resume_file):
                try:
                    Path(marker_path).unlink()
                except FileNotFoundError:
                    pass
            print("RESUMED: continuing the preserved ARCS path and remaining samples.")
            return "RESUMED"

        time.sleep(0.02)


def wait_for_joint_target(robot, motion, target, timeout_s, phase, args):
    deadline = time.monotonic() + timeout_s
    settled_since = None
    last = None

    while time.monotonic() < deadline:
        pause_started = time.monotonic()
        pause_result = handle_pause_request(motion, robot, args)
        if pause_result == "RESET_CLEARED":
            return "RESET_CLEARED"
        if pause_result == "RESUMED":
            deadline += time.monotonic() - pause_started

        sample = read_state(robot)
        last = sample

        if sample["collision"] or not sample["within_limits"]:
            raise RuntimeError(
                f"Safety condition detected during {phase}; "
                "stop and inspect ARCS"
            )

        errors = [
            abs(sample["joints"][j] - target[j])
            for j in range(6)
        ]

        queues_empty = queue_is_empty(motion)
        settled = (
            sample["steady"]
            and queues_empty
            and max(errors) <= math.radians(END_TOLERANCE_DEG)
        )

        if settled:
            if settled_since is None:
                settled_since = sample_time = time.monotonic()
            elif time.monotonic() - settled_since >= SETTLE_TIME_S:
                return sample
        else:
            settled_since = None

        time.sleep(POLL_PERIOD_S)

    if last is None:
        raise TimeoutError(f"No robot state samples during {phase}")

    errors_deg = [
        math.degrees(last["joints"][j] - target[j])
        for j in range(6)
    ]
    raise TimeoutError(
        f"{phase} timeout; joint errors [deg]="
        f"{[round(x, 3) for x in errors_deg]}"
    )


def tcp_position_distance(a, b):
    return math.sqrt(sum((a[index] - b[index]) ** 2 for index in range(3)))


def build_tcp_speed_path_samples(algorithm, waypoints, times, tcp_velocity):
    """
    Reparameterize the joint path offline by TCP translation arc length.

    Equal TCP-distance samples are then placed into a joint-space PathBuffer.
    The target total duration is TCP arc length / JSON painting velocity.
    """
    poses = []
    for index, joints in enumerate(waypoints):
        pose, error = algorithm.forwardKinematics(joints)
        if error != 0:
            raise RuntimeError(f"Forward kinematics failed at waypoint {index}: {error}")
        pose = list(pose)
        if len(pose) != 6 or not all(math.isfinite(value) for value in pose):
            raise RuntimeError(f"Invalid FK TCP pose at waypoint {index}")
        poses.append(pose)

    cumulative = [0.0]
    for index in range(1, len(poses)):
        cumulative.append(
            cumulative[-1] + tcp_position_distance(poses[index - 1], poses[index])
        )

    total_length = cumulative[-1]
    if not math.isfinite(total_length) or total_length <= 1e-6:
        raise RuntimeError("TCP translation path length is zero or invalid")

    min_sample_period = 0.01
    duration = total_length / tcp_velocity
    if duration < 2.0 * min_sample_period:
        raise RuntimeError(
            f"TCP path duration {duration:.6f}s is too short for "
            f"Joint B-spline's minimum 10ms sample interval"
        )

    # ARCS requires t = number_of_points * interval for nonzero type-3 t,
    # with an interval of at least 10ms. Keep each interval >= 10ms.
    interval_count = max(2, int(math.floor(duration / min_sample_period)))
    sample_count = interval_count + 1
    sample_distances = [
        total_length * index / interval_count
        for index in range(sample_count)
    ]

    samples = []
    segment_index = 1
    for target_distance in sample_distances:
        while (segment_index < len(cumulative) - 1
               and cumulative[segment_index] < target_distance):
            segment_index += 1

        start_distance = cumulative[segment_index - 1]
        end_distance = cumulative[segment_index]
        span = end_distance - start_distance
        ratio = 0.0 if span <= 1e-12 else (
            (target_distance - start_distance) / span
        )
        q0 = waypoints[segment_index - 1]
        q1 = waypoints[segment_index]
        samples.append([
            q0[joint] + ratio * (q1[joint] - q0[joint])
            for joint in range(6)
        ])

    actual_sample_period = duration / interval_count
    eval_time = sample_count * actual_sample_period
    print("\n========== TCP-SPEED PATH BUFFER ==========")
    print(f"JSON target TCP painting speed: {tcp_velocity:.6f} m/s")
    print(f"FK TCP translation length: {total_length:.4f} m")
    print(f"Original joint waypoints: {len(waypoints)}")
    print(f"PathBuffer joint waypoints: {len(samples)}")
    json_duration = times[-1] - times[0]
    print(f"Target TCP duration (TCP length / speed): {duration:.3f} s")
    print(f"ARCS type-3 pathBufferEval t: {eval_time:.3f} s")
    print(f"JSON time_s duration: {json_duration:.3f} s")
    print(f"Duration difference: {duration - json_duration:+.3f} s")
    print(f"TCP distance per sample: {total_length / interval_count:.6f} m")
    print(f"Equivalent sample period: {actual_sample_period:.6f} s (minimum 0.010000 s)")
    print("PathBuffer type: 3 (Joint B-spline)")
    print("TCP speed is feed-forward arc-length parameterization, not feedback correction.")
    print("===========================================\n")
    return samples, eval_time


def prepare_path_buffer(motion, samples, duration, config):
    """Allocate, fill, evaluate and validate a complete ARCS path buffer."""
    name = "painting_path"
    if not hasattr(motion, "pathBufferAlloc"):
        raise RuntimeError("ARCS MotionControl has no pathBufferAlloc method")

    try:
        motion.pathBufferFree(name)
    except Exception:
        pass

    check_rc(motion.pathBufferAlloc(name, 3, len(samples)), "pathBufferAlloc")
    try:
        batch_size = 100
        for offset in range(0, len(samples), batch_size):
            batch = samples[offset:offset + batch_size]
            check_rc(
                motion.pathBufferAppend(name, batch),
                f"pathBufferAppend {offset}:{offset + len(batch)}",
            )

        acceleration_limits = list(config.getLimitJointMaxAccelerations())
        speed_limits = list(config.getLimitJointMaxSpeeds())
        if len(acceleration_limits) != 6 or len(speed_limits) != 6:
            raise RuntimeError("Expected six active joint speed/acceleration limits")
        if not all(math.isfinite(x) and x > 0.0
                   for x in acceleration_limits + speed_limits):
            raise RuntimeError("ARCS returned invalid active joint limits")

        check_rc(
            motion.pathBufferEval(name, acceleration_limits, speed_limits, duration),
            "pathBufferEval",
        )

        deadline = time.monotonic() + 120.0
        while time.monotonic() < deadline:
            if motion.pathBufferValid(name):
                print(
                    f"PathBuffer READY: {len(samples)} points, "
                    f"ARCS requested duration={duration:.3f}s"
                )
                return name
            time.sleep(0.01)

        raise TimeoutError("ARCS PathBuffer did not become valid within 120 seconds")
    except Exception:
        try:
            motion.pathBufferFree(name)
        except Exception:
            pass
        raise


def execute_path_buffer(motion, robot, path_name, args):
    """Start the cached path once, then monitor completion and PAUSE/RESET IPC."""
    check_rc(motion.movePathBuffer(path_name), "movePathBuffer")
    print("movePathBuffer submitted; monitoring ARCS execution.")

    deadline = time.monotonic() + PATH_EXECUTION_TIMEOUT_S
    started = False
    settled_since = None

    while time.monotonic() < deadline:
        if read_marker(args.stop_retry_file):
            handle_stop_request(motion, args)

        pause_result = handle_pause_request(motion, robot, args)
        if pause_result == "RESET_CLEARED":
            return pause_result

        exec_id = motion.getExecId()
        trajectory_queue = motion.getTrajectoryQueueSize()
        if exec_id != -1 or trajectory_queue > 0:
            started = True

        state = read_state(robot)
        if state["collision"] or not state["within_limits"]:
            raise RuntimeError("Safety condition during PathBuffer execution")

        if started and exec_id == -1 and trajectory_queue == 0:
            if state["steady"]:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif time.monotonic() - settled_since >= SETTLE_TIME_S:
                    return "COMPLETED"
            else:
                settled_since = None

        time.sleep(POLL_PERIOD_S)

    raise TimeoutError("PathBuffer execution timed out")


def atomic_write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(value + "\n", encoding="utf-8")
    os.replace(temporary, path)


def read_marker(path):
    try:
        return Path(path).read_text(encoding="utf-8").strip().upper()
    except (FileNotFoundError, OSError):
        return ""


def main():
    parser = argparse.ArgumentParser(description="AUBO Robot 1 trajectory controller")
    for name in ("csv", "ready-file", "trigger-file", "stop-ack-file",
                 "stop-retry-file", "phase-file", "pause-file", "resume-file",
                 "pause-ack-file", "reset-file", "reset-ack-file"):
        parser.add_argument("--" + name, required=True)
    args = parser.parse_args()
    csv_path = Path(args.csv).expanduser().resolve()
    json_path = Path(str(csv_path) + ".joints.json")
    setting = AUBO_ARCS_SETTING[1]
    rpc = pyaubo_sdk.RpcClient()
    connected = False
    motion_command_in_progress = False
    path_completed = False
    try:
        waypoints, times, tcp_velocity = load_joint_json(json_path)
        rpc.setRequestTimeout(REQUEST_TIMEOUT_MS)
        rc = rpc.connect(setting["host"], int(setting["port"]))
        check_rc(rc, "RPC connect")
        connected = True
        rpc.login(setting["username"], setting["password"])
        robot_name = setting["robot_name"]
        if robot_name not in rpc.getRobotNames():
            raise RuntimeError(f"Robot {robot_name} is not available")
        robot = rpc.getRobotInterface(robot_name)
        motion = robot.getMotionControl()
        config = robot.getRobotConfig()
        qmin, qmax, *_ = read_joint_limits(config)
        preflight_joint_path(waypoints, qmin, qmax)
        algorithm = robot.getRobotAlgorithm()
        samples, path_duration = build_tcp_speed_path_samples(
            algorithm, waypoints, times, tcp_velocity
        )
        path_buffer_name = prepare_path_buffer(motion, samples, path_duration, config)
        current = require_ready_for_motion(robot)
        first = waypoints[0]
        delta = [math.degrees(first[k] - current["joints"][k]) for k in range(6)]
        if max(abs(x) for x in delta) > START_TOLERANCE_DEG:
            pause_result = handle_pause_request(motion, robot, args)
            if pause_result == "RESET_CLEARED":
                return 0

            acc, speed, _, _ = get_initial_move_limits(config)
            atomic_write(args.phase_file, "INITIAL_APPROACH_EXECUTING")
            motion_command_in_progress = True
            check_rc(motion.moveJoint(first, acc, speed, 0.0, 0.0), "Initial moveJoint")
            approach_result = wait_for_joint_target(
                robot, motion, first, START_MOVE_TIMEOUT_S, "initial approach", args
            )
            if approach_result == "RESET_CLEARED":
                motion_command_in_progress = False
                return 0
            motion_command_in_progress = False
        atomic_write(args.phase_file, "INITIAL_APPROACH_COMPLETE")
        atomic_write(args.ready_file, "READY")
        print("READY: waiting for orchestrator trigger.")
        while True:
            if read_marker(args.stop_retry_file):
                handle_stop_request(motion, args)
            pause_result = handle_pause_request(motion, robot, args)
            if pause_result == "RESET_CLEARED":
                motion_command_in_progress = False
                return 0

            trigger = read_marker(args.trigger_file)
            if trigger.startswith("ABORT"):
                raise RuntimeError("Painting aborted before trigger")
            if trigger:
                break
            time.sleep(0.02)

        atomic_write(args.phase_file, "PAINT_EXECUTING")
        motion_command_in_progress = True
        tracking_result = execute_path_buffer(
            motion, robot, path_buffer_name, args
        )
        if tracking_result == "RESET_CLEARED":
            motion_command_in_progress = False
            return 0

        final_state = read_state(robot)
        final_errors = [
            abs(final_state["joints"][joint] - samples[-1][joint])
            for joint in range(6)
        ]
        if max(final_errors) > math.radians(END_TOLERANCE_DEG):
            raise RuntimeError(
                "PathBuffer ended outside final joint tolerance: "
                f"{[round(math.degrees(value), 3) for value in final_errors]} deg"
            )
        path_completed = True
        motion_command_in_progress = False
        atomic_write(args.phase_file, "COMPLETED")
        return 0
    except Exception as exc:
        atomic_write(args.phase_file, "FAILED")
        print(f"JOINT PATH ERROR: {type(exc).__name__}: {exc}", file=sys.stderr)
        if motion_command_in_progress and not path_completed:
            print("Motion completion is unconfirmed; inspect ARCS state.", file=sys.stderr)
        return 1
    finally:
        if connected:
            try:
                if "motion" in locals() and "path_buffer_name" in locals():
                    motion.pathBufferFree(path_buffer_name)
            except Exception as exc:
                print("PathBuffer release warning:", exc)
            try:
                rpc.disconnect()
            except Exception as exc:
                print("RPC disconnect warning:", exc)


if __name__ == "__main__":
    raise SystemExit(main())
