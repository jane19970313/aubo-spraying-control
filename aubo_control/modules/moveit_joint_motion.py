"""Shared MoveIt joint-motion planning and trajectory preparation for AUBO robots."""

import math

import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes

TRACK_SAMPLE_PERIOD_S = 0.04
START_STATE_MATCH_TOLERANCE_RAD = math.radians(2.0)
JOINT_SUFFIXES = (
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
)


def joint_names(robot_id):
    prefix = f"robot{robot_id}_"
    return [prefix + suffix for suffix in JOINT_SUFFIXES]


def make_joint_motion_goal(robot_id, start, target, allowed_planning_time_s):
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = f"robot{robot_id}_arm"
    request.planner_id = "RRTConnectkConfigDefault"
    request.num_planning_attempts = 5
    request.allowed_planning_time = float(allowed_planning_time_s)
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


def extract_timed_joint_trajectory(robot_id, trajectory, start):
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
    if start_error > START_STATE_MATCH_TOLERANCE_RAD:
        raise RuntimeError(
            "MoveIt trajectory start does not match the measured ARCS state: "
            f"max difference={math.degrees(start_error):.3f} deg"
        )
    return times, positions


def interpolate_joint_trajectory(times, positions, sample_time, segment_index):
    while segment_index < len(times) - 2 and times[segment_index + 1] < sample_time:
        segment_index += 1
    t0, t1 = times[segment_index], times[segment_index + 1]
    ratio = min(1.0, max(0.0, (sample_time - t0) / (t1 - t0)))
    q0, q1 = positions[segment_index], positions[segment_index + 1]
    return ([q0[j] + ratio * (q1[j] - q0[j]) for j in range(6)], segment_index)


def resample_joint_trajectory(times, positions):
    duration = times[-1]
    if not math.isfinite(duration) or duration <= 0.0:
        raise RuntimeError("MoveIt trajectory duration must be positive")
    intervals = max(1, int(math.ceil(duration / TRACK_SAMPLE_PERIOD_S)))
    period = duration / intervals
    samples = []
    segment_index = 0
    for index in range(intervals + 1):
        sample_time = duration if index == intervals else index * period
        sample, segment_index = interpolate_joint_trajectory(
            times, positions, sample_time, segment_index
        )
        samples.append(sample)
    samples[0] = list(positions[0])
    samples[-1] = list(positions[-1])
    return samples, period



def request_joint_motion_plan(node, robot_id, start, target):
    """Request a plan, retrying once with a longer bounded planning time.

    Both requests use the same robot group, planner, start state, and target.
    This function only plans; it never commands robot motion.
    """
    endpoint = f"/robot{robot_id}/move_action"
    planning_timeouts = (5.0, 10.0)
    last_error = None

    for attempt, planning_time_s in enumerate(planning_timeouts, start=1):
        client = ActionClient(node, MoveGroup, endpoint)
        goal_handle = None
        try:
            if not client.wait_for_server(timeout_sec=10.0):
                raise TimeoutError(f"MoveIt action server is not available: {endpoint}")

            goal = make_joint_motion_goal(
                robot_id, start, target, planning_time_s
            )
            send_future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, send_future, timeout_sec=5.0)
            if not send_future.done():
                raise TimeoutError(
                    f"Timed out submitting planning request to {endpoint}"
                )
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                raise RuntimeError(
                    f"MoveIt rejected planning request for Robot {robot_id}"
                )

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(
                node, result_future, timeout_sec=planning_time_s + 5.0
            )
            if not result_future.done():
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(
                    node, cancel_future, timeout_sec=2.0
                )
                raise TimeoutError(
                    f"MoveIt planning exceeded {planning_time_s:.0f}s "
                    f"for Robot {robot_id}"
                )

            result = result_future.result().result
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(
                    f"MoveIt planning failed for Robot {robot_id}: "
                    f"error code {result.error_code.val}"
                )

            times, positions = extract_timed_joint_trajectory(
                robot_id, result.planned_trajectory, start
            )
            samples, period = resample_joint_trajectory(times, positions)
            if attempt > 1:
                print(
                    f"MoveIt planning succeeded on retry "
                    f"(attempt {attempt}, planning limit {planning_time_s:.0f}s)."
                )
            return times, positions, samples, period

        except Exception as exc:
            last_error = exc
            if attempt == len(planning_timeouts):
                break
            print(
                f"WARNING: MoveIt planning attempt {attempt}/"
                f"{len(planning_timeouts)} failed for Robot {robot_id} "
                f"({type(exc).__name__}: {exc}); retrying once with "
                f"{planning_timeouts[attempt]:.0f}s planning time."
            )
        finally:
            node.destroy_client(client)

    raise RuntimeError(
        f"MoveIt planning failed for Robot {robot_id} after "
        f"{len(planning_timeouts)} attempts (5s + 10s): {last_error}"
    ) from last_error
