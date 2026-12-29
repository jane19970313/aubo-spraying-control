#!/usr/bin/env python3
"""
Execute a JSON joint path through 20ms-class trackJoint streaming.

Input:
    F_side_AT4.csv.joints.json
    One or more ordered groups, each containing six-axis joint waypoints in radians.

Safety design:
    - Preserves the original connection, state, limit, and confirmation flow.
    - Processes every JSON group in order, resampling each group independently.
    - Reads physical and active joint limits from ARCS.
    - Checks every waypoint and adjacent waypoint jump.
    - Uses JSON joint values directly; no additional J6 winding offset.
    - Streams joint targets against an absolute, fixed-cadence schedule.
    - Requires MOVE for initial approach and EXECUTE for path motion.
    - Preserves the final JSON time_s duration; ignores 'velocity'.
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
# trackJoint streams interpolated joint targets on a uniform time grid.
TRACK_SAMPLE_PERIOD_S = 0.02
TRACK_SMOOTH_SCALE = 0.5
TRACK_DELAY_SCALE = 1.0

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

    if not isinstance(groups, list) or not groups:
        raise ValueError("Expected one or more robot groups containing joints")

    parsed_groups = []
    for group_index, group in enumerate(groups):
        group_number = group_index + 1
        if not isinstance(group, dict):
            raise ValueError(f"JSON robot group {group_number} must be an object")

        raw_times = group.get("time_s")
        if not isinstance(raw_times, list):
            raise ValueError(f"JSON robot group {group_number} has no 'time_s' array")

        times = []
        for row_number, value in enumerate(raw_times, start=1):
            try:
                timestamp = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"Invalid time_s in group {group_number}, waypoint {row_number}: {exc}"
                ) from exc
            if not math.isfinite(timestamp):
                raise ValueError(
                    f"Non-finite time_s in group {group_number}, waypoint {row_number}"
                )
            times.append(timestamp)

        raw_waypoints = group.get("joints")
        if not isinstance(raw_waypoints, list):
            raise ValueError(f"JSON robot group {group_number} has no 'joints' array")

        waypoints = []
        for row_number, values in enumerate(raw_waypoints, start=1):
            if not isinstance(values, list) or len(values) != 6:
                raise ValueError(
                    f"Invalid joint waypoint in group {group_number}, "
                    f"row {row_number}: expected six values"
                )
            try:
                q = [float(value) for value in values]
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"Invalid joint value in group {group_number}, "
                    f"row {row_number}: {exc}"
                ) from exc
            if not all(math.isfinite(value) for value in q):
                raise ValueError(
                    f"Non-finite joint value in group {group_number}, row {row_number}"
                )
            waypoints.append(q)

        if len(waypoints) < 3:
            raise ValueError(
                f"Joint tracking path in group {group_number} requires at least 3 waypoints"
            )
        if len(times) != len(waypoints):
            raise ValueError(
                f"time_s/joints length mismatch in group {group_number}: "
                f"{len(times)} != {len(waypoints)}"
            )

        for index in range(1, len(times)):
            if times[index] <= times[index - 1]:
                raise ValueError(
                    f"time_s must be strictly increasing in group {group_number}: "
                    f"index {index - 1}={times[index - 1]}s, "
                    f"index {index}={times[index]}s"
                )

        if times[-1] <= times[0]:
            raise ValueError(
                f"Group {group_number} duration must be greater than zero"
            )

        parsed_groups.append((waypoints, times))

    return parsed_groups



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
    print("Execution mode: trackJoint streaming (no PathBuffer)")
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
        "WARNING: waypoint checks do not prove interpolated motion "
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


def build_track_joint_samples(waypoints, times):
    """
    Resample the JSON path on a uniform grid while preserving its total duration.

    The interval count is rounded to the nearest 20ms-class interval count.
    The resulting period is duration / interval_count, so every interval is
    identical and the complete stream duration remains exactly the JSON duration.
    """
    duration = times[-1] - times[0]
    if not math.isfinite(duration) or duration < TRACK_SAMPLE_PERIOD_S:
        raise RuntimeError(
            f"JSON path duration {duration:.6f}s is shorter than the "
            f"minimum trackJoint period {TRACK_SAMPLE_PERIOD_S:.3f}s"
        )

    interval_count = max(
        1, int(round(duration / TRACK_SAMPLE_PERIOD_S))
    )
    sample_period = duration / interval_count
    sample_count = interval_count + 1

    samples = []
    source_index = 1
    for sample_index in range(sample_count):
        target_time = times[0] + sample_index * sample_period

        while (source_index < len(times) - 1
               and times[source_index] < target_time):
            source_index += 1

        t0 = times[source_index - 1]
        t1 = times[source_index]
        q0 = waypoints[source_index - 1]
        q1 = waypoints[source_index]
        ratio = (target_time - t0) / (t1 - t0)
        ratio = min(1.0, max(0.0, ratio))

        samples.append([
            q0[joint] + ratio * (q1[joint] - q0[joint])
            for joint in range(6)
        ])

    samples[0] = list(waypoints[0])
    samples[-1] = list(waypoints[-1])

    print("\n========== TRACKJOINT TIME RESAMPLING ==========")
    print(f"JSON time_s start: {times[0]:.6f} s")
    print(f"JSON total duration: {duration:.6f} s")
    print(f"Original joint waypoints: {len(waypoints)}")
    print(f"trackJoint targets: {len(samples)}")
    print(f"Fixed trackJoint interval: {sample_period:.6f} s")
    print(f"Difference from 20ms: {(sample_period - TRACK_SAMPLE_PERIOD_S) * 1000.0:+.3f} ms")
    print(f"smooth_scale: {TRACK_SMOOTH_SCALE}")
    print(f"delay_scale: {TRACK_DELAY_SCALE}")
    print("================================================\n")
    return samples, sample_period


def execute_track_joint_samples(motion, robot, samples, sample_period, args):
    """
    Send trackJoint targets against one absolute monotonic schedule.

    RPC/state polling is kept out of the streaming loop. Timing overruns are
    reported as warnings, and the remaining targets are still sent.
    """
    if not hasattr(motion, "trackJoint"):
        raise RuntimeError("ARCS MotionControl has no trackJoint method")

    interval_count = len(samples) - 1
    expected_duration = interval_count * sample_period
    print(
        f"Starting fixed-cadence trackJoint stream: {len(samples)} targets, "
        f"period={sample_period:.6f}s, duration={expected_duration:.6f}s"
    )

    # The initial approach already places the robot at samples[0].
    stream_start = time.monotonic()
    max_start_lateness = 0.0
    max_call_duration = 0.0
    deadline_tolerance = 0.001

    for index, target in enumerate(samples[1:], start=1):
        scheduled_start = stream_start + (index - 1) * sample_period

        while True:
            if read_marker(args.stop_retry_file):
                handle_stop_request(motion, args)

            pause_started = time.monotonic()
            pause_result = handle_pause_request(motion, robot, args)
            if pause_result == "RESET_CLEARED":
                return pause_result
            if pause_result == "RESUMED":
                # PAUSE time is excluded from the trajectory's active duration.
                stream_start += time.monotonic() - pause_started
                scheduled_start = stream_start + (index - 1) * sample_period

            remaining = scheduled_start - time.monotonic()
            if remaining <= 0.0:
                break
            if remaining > 0.002:
                time.sleep(remaining - 0.001)
            else:
                # Spin through the final millisecond to reduce sleep jitter.
                while time.monotonic() < scheduled_start:
                    pass
                break

        call_start = time.monotonic()
        start_lateness = call_start - scheduled_start
        max_start_lateness = max(max_start_lateness, start_lateness)
        if start_lateness > deadline_tolerance:
            print(
                f"WARNING: trackJoint start deadline exceeded at sample "
                f"{index}/{interval_count}: "
                f"lateness={start_lateness * 1000.0:.3f}ms; "
                "continuing without stopping the motion."
            )

        check_rc(
            motion.trackJoint(
                target,
                sample_period,
                TRACK_SMOOTH_SCALE,
                TRACK_DELAY_SCALE,
            ),
            f"trackJoint sample {index}/{interval_count}",
        )

        call_duration = time.monotonic() - call_start
        max_call_duration = max(max_call_duration, call_duration)
        next_deadline = stream_start + index * sample_period
        remaining_to_next = next_deadline - time.monotonic()

        if remaining_to_next < -deadline_tolerance:
            print(
                f"WARNING: trackJoint call exceeded the next 20ms-class slot "
                f"at sample {index}/{interval_count}: "
                f"call={call_duration * 1000.0:.3f}ms, "
                f"overrun={-remaining_to_next * 1000.0:.3f}ms; "
                "continuing to send the remaining targets."
            )

    # The final target is assigned one complete interval to reach its endpoint.
    stream_end = stream_start + expected_duration
    while time.monotonic() < stream_end:
        if read_marker(args.stop_retry_file):
            handle_stop_request(motion, args)
        pause_started = time.monotonic()
        pause_result = handle_pause_request(motion, robot, args)
        if pause_result == "RESET_CLEARED":
            return pause_result
        if pause_result == "RESUMED":
            stream_start += time.monotonic() - pause_started
            stream_end = stream_start + expected_duration
        time.sleep(min(0.001, max(0.0, stream_end - time.monotonic())))

    actual_stream_duration = time.monotonic() - stream_start
    print(
        "TRACKJOINT STREAM TIMING: "
        f"expected={expected_duration:.6f}s, "
        f"actual={actual_stream_duration:.6f}s, "
        f"max_start_lateness={max_start_lateness * 1000.0:.3f}ms, "
        f"max_call_duration={max_call_duration * 1000.0:.3f}ms"
    )

    deadline = time.monotonic() + 30.0
    settled_since = None
    while time.monotonic() < deadline:
        if read_marker(args.stop_retry_file):
            handle_stop_request(motion, args)
        pause_started = time.monotonic()
        pause_result = handle_pause_request(motion, robot, args)
        if pause_result == "RESET_CLEARED":
            return pause_result
        if pause_result == "RESUMED":
            deadline += time.monotonic() - pause_started

        state = read_state(robot)
        if state["collision"] or not state["within_limits"]:
            raise RuntimeError("Safety condition detected after trackJoint stream")

        errors = [
            abs(state["joints"][joint] - samples[-1][joint])
            for joint in range(6)
        ]
        if state["steady"] and max(errors) <= math.radians(END_TOLERANCE_DEG):
            if settled_since is None:
                settled_since = time.monotonic()
            elif time.monotonic() - settled_since >= SETTLE_TIME_S:
                return "COMPLETED"
        else:
            settled_since = None
        time.sleep(POLL_PERIOD_S)

    raise TimeoutError("Robot did not settle at the final trackJoint target")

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
        joint_groups = load_joint_json(json_path)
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
        prepared_groups = []
        total_waypoints = 0
        for group_index, (group_waypoints, group_times) in enumerate(joint_groups, start=1):
            print(
                f"Preparing group {group_index}/{len(joint_groups)}: "
                f"{len(group_waypoints)} waypoints"
            )
            preflight_joint_path(group_waypoints, qmin, qmax)
            group_samples, group_sample_period = build_track_joint_samples(
                group_waypoints, group_times
            )
            prepared_groups.append(
                (group_waypoints, group_samples, group_sample_period)
            )
            total_waypoints += len(group_waypoints)

        print(
            f"Prepared {len(prepared_groups)} groups, "
            f"{total_waypoints} original waypoints total."
        )
        current = require_ready_for_motion(robot)
        first = prepared_groups[0][0][0]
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
        for group_index, (group_waypoints, group_samples, group_sample_period) in enumerate(
            prepared_groups, start=1
        ):
            print(
                f"\n========== EXECUTING GROUP "
                f"{group_index}/{len(prepared_groups)} ========== "
            )
            tracking_result = execute_track_joint_samples(
                motion, robot, group_samples, group_sample_period, args
            )
            if tracking_result == "RESET_CLEARED":
                motion_command_in_progress = False
                return 0

        final_waypoints = prepared_groups[-1][0]
        final_state = read_state(robot)
        final_errors = [
            abs(final_state["joints"][joint] - final_waypoints[-1][joint])
            for joint in range(6)
        ]
        if max(final_errors) > math.radians(END_TOLERANCE_DEG):
            raise RuntimeError(
                "trackJoint ended outside final joint tolerance: "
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
                rpc.disconnect()
            except Exception as exc:
                print("RPC disconnect warning:", exc)


if __name__ == "__main__":
    raise SystemExit(main())
