#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import csv
import math
import os
import re
import sys
from collections import defaultdict
from dataclasses import dataclass

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib

if not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import rosbag


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
HYDRUS_SCRIPTS_DIR = os.path.dirname(SCRIPT_DIR)
if HYDRUS_SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, HYDRUS_SCRIPTS_DIR)

from fk import compute_planar_chain_state


MOCAP_TOPIC_RE = re.compile(r"^/(?P<ns>[^/]+)/(?P<rotor>thrust\d+)/mocap/pose$")
DEFAULT_WINDOW_START_SECONDS = 35.59
DEFAULT_WINDOW_END_SECONDS = 47.86
DEFAULT_SERVO_INDICES = (13,)
SERVO_TICKS_PER_REV = 2047.0 * 2.0
REFERENCE_JOINT_NAMES = (
    "soft_joint2",
    "soft_joint3",
    "soft_joint4",
    "soft_joint5",
    "soft_joint7",
    "soft_joint8",
    "soft_joint9",
    "soft_joint10",
    "soft_joint12",
    "soft_joint13",
    "soft_joint14",
    "soft_joint15",
    "soft_joint17",
    "soft_joint18",
    "soft_joint19",
    "soft_joint20",
)
# Geometry used by robots/quad/soft_airframe_202605/robot.urdf.xacro.  The
# first module starts at root; subsequent modules have a 0.150 m connector.
REFERENCE_MODULE_PARAMS = (
    {"parent_to_soft_root_x": 0.0, "servo_size_x": 0.099},
    {"parent_to_soft_root_x": 0.150, "servo_size_x": 0.149},
    {"parent_to_soft_root_x": 0.150, "servo_size_x": 0.099},
    {"parent_to_soft_root_x": 0.150, "servo_size_x": 0.099},
)


@dataclass
class TransformState:
    parent: str
    translation: np.ndarray
    rotation: np.ndarray  # [x, y, z, w]
    stamp: float
    is_static: bool = False


def normalize_name(name):
    return str(name).strip().lstrip("/")


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_quaternion(quat):
    q = np.asarray(quat, dtype=float)
    norm = np.linalg.norm(q)
    if norm == 0.0:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return q / norm


def quaternion_conjugate(quat):
    x, y, z, w = quat
    return np.array([-x, -y, -z, w], dtype=float)


def quaternion_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=float,
    )


def rotate_vector(quat, vec):
    q = normalize_quaternion(quat)
    vq = np.array([vec[0], vec[1], vec[2], 0.0], dtype=float)
    rotated = quaternion_multiply(quaternion_multiply(q, vq), quaternion_conjugate(q))
    return rotated[:3]


def compose_transform(t1, q1, t2, q2):
    q1 = normalize_quaternion(q1)
    q2 = normalize_quaternion(q2)
    t = np.asarray(t1, dtype=float) + rotate_vector(q1, np.asarray(t2, dtype=float))
    q = normalize_quaternion(quaternion_multiply(q1, q2))
    return t, q


def quaternion_to_euler(quat):
    x, y, z, w = normalize_quaternion(quat)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def quaternion_angle_rad(quat):
    q = normalize_quaternion(quat)
    w = max(-1.0, min(1.0, abs(q[3])))
    return 2.0 * math.acos(w)


def extract_stamp(msg, fallback_time):
    header = getattr(msg, "header", None)
    if header is not None and hasattr(header, "stamp"):
        stamp = header.stamp.to_sec()
        if stamp > 0.0:
            return stamp
    return fallback_time


def extract_pose(msg):
    if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
        pose = msg.pose.pose
    elif hasattr(msg, "pose"):
        pose = msg.pose
    elif hasattr(msg, "transform"):
        pose = msg.transform
    else:
        pose = msg

    if hasattr(pose, "position") and hasattr(pose, "orientation"):
        position = pose.position
        orientation = pose.orientation
    elif hasattr(pose, "translation") and hasattr(pose, "rotation"):
        position = pose.translation
        orientation = pose.rotation
    else:
        raise TypeError("Unsupported pose-like message type: {}".format(type(msg).__name__))

    translation = np.array([position.x, position.y, position.z], dtype=float)
    rotation = normalize_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])
    return translation, rotation


def discover_mocap_topics(bag, namespace):
    topics = sorted(bag.get_type_and_topic_info().topics.keys())
    ns = normalize_name(namespace)
    discovered = []
    for topic in topics:
        match = MOCAP_TOPIC_RE.match(topic)
        if not match:
            continue
        if normalize_name(match.group("ns")) != ns:
            continue
        discovered.append(topic)
    return discovered


def topic_to_rotor_frame(topic):
    match = MOCAP_TOPIC_RE.match(topic)
    if not match:
        raise ValueError("Topic '{}' is not a recognized mocap rotor topic".format(topic))
    ns = normalize_name(match.group("ns"))
    rotor = normalize_name(match.group("rotor"))
    return rotor, "{}/{}".format(ns, rotor)


def find_trigger_window(bag_path, trigger_topic, ignore_seconds, plot_duration):
    with rosbag.Bag(bag_path, "r") as bag:
        bag_start = bag.get_start_time()
        bag_end = bag.get_end_time()
        search_start = bag_start + ignore_seconds

        trigger_time = None
        for _, msg, bag_time in bag.read_messages(topics=[trigger_topic]):
            sample_time = extract_stamp(msg, bag_time.to_sec())
            if sample_time >= search_start:
                trigger_time = sample_time
                break

    if trigger_time is None:
        raise RuntimeError(
            "No message on '{}' was found after {:.1f} seconds from bag start.".format(
                trigger_topic, ignore_seconds
            )
        )

    window_end = trigger_time + plot_duration
    if bag_end < window_end:
        raise RuntimeError(
            "Bag ends at {:.3f}, but {:.1f} seconds are required after trigger time {:.3f}.".format(
                bag_end, plot_duration, trigger_time
            )
        )
    print(trigger_time -bag_start, window_end-bag_start)

    return trigger_time, window_end


def find_fixed_window(bag_path, window_start_seconds, window_end_seconds):
    if window_end_seconds <= window_start_seconds:
        raise ValueError(
            "window_end_seconds ({:.3f}) must be greater than window_start_seconds ({:.3f}).".format(
                window_end_seconds, window_start_seconds
            )
        )

    with rosbag.Bag(bag_path, "r") as bag:
        bag_start = bag.get_start_time()
        bag_end = bag.get_end_time()

    window_start = bag_start + window_start_seconds
    window_end = bag_start + window_end_seconds
    if window_end > bag_end:
        raise RuntimeError(
            "Bag ends at {:.3f}, but fixed window end is {:.3f}.".format(bag_end, window_end)
        )

    return bag_start, window_start, window_end


def get_world_to_child(current_transforms, world_frame, child_frame, sample_time, max_age):
    world = normalize_name(world_frame)
    child = normalize_name(child_frame)

    translations = []
    rotations = []
    ages = []
    visited = set()
    current = child

    while current != world:
        if current in visited:
            return None
        visited.add(current)

        state = current_transforms.get(current)
        if state is None:
            return None
        if max_age is not None and not state.is_static and sample_time - state.stamp > max_age:
            return None

        translations.append(state.translation)
        rotations.append(state.rotation)
        if not state.is_static:
            ages.append(sample_time - state.stamp)
        current = state.parent

    translation = np.zeros(3, dtype=float)
    rotation = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    for t, q in reversed(list(zip(translations, rotations))):
        translation, rotation = compose_transform(translation, rotation, t, q)

    return {
        "translation": translation,
        "rotation": rotation,
        "max_age": max(ages) if ages else 0.0,
    }


def collect_error_series(
    bag_path,
    namespace,
    world_frame,
    max_tf_age,
    window_start,
    window_end,
    mocap_topics=None,
    tf_topic="/tf",
    tf_static_topic="/tf_static",
    reference_topic=None,
    reference_frame=None,
    max_reference_age=None,
):
    current_transforms = {}
    series = defaultdict(lambda: defaultdict(list))
    skipped_missing_tf = defaultdict(int)
    skipped_bad_pose = defaultdict(int)
    skipped_missing_reference = defaultdict(int)
    latest_reference = None

    with rosbag.Bag(bag_path, "r") as bag:
        if mocap_topics is None:
            mocap_topics = discover_mocap_topics(bag, namespace)
        if not mocap_topics:
            raise RuntimeError(
                "No mocap topics found under namespace '{}'. Expected topics like /{}/thrust1/mocap".format(
                    namespace, normalize_name(namespace)
                )
            )

        topics_to_read = list(mocap_topics) + [tf_topic, tf_static_topic]
        if reference_topic:
            topics_to_read.append(reference_topic)
        frame_map = {topic: topic_to_rotor_frame(topic) for topic in mocap_topics}

        for topic, msg, bag_time in bag.read_messages(topics=topics_to_read):
            sample_time = bag_time.to_sec()
            if sample_time > window_end:
                break

            if topic == tf_topic or topic == tf_static_topic:
                for transform in msg.transforms:
                    try:
                        translation, rotation = extract_pose(transform)
                    except TypeError:
                        continue
                    child = normalize_name(transform.child_frame_id)
                    parent = normalize_name(transform.header.frame_id)
                    stamp = extract_stamp(transform, sample_time)
                    current_transforms[child] = TransformState(
                        parent=parent,
                        translation=translation,
                        rotation=rotation,
                        stamp=stamp,
                        is_static=(topic == tf_static_topic),
                    )
                continue

            if reference_topic and topic == reference_topic:
                names = list(getattr(msg, "name", []))
                positions = list(getattr(msg, "position", []))
                name_to_position = {
                    str(name): float(position)
                    for name, position in zip(names, positions)
                }
                if all(name in name_to_position for name in REFERENCE_JOINT_NAMES):
                    joints = [name_to_position[name] for name in REFERENCE_JOINT_NAMES]
                elif not names and len(positions) == len(REFERENCE_JOINT_NAMES):
                    joints = [float(position) for position in positions]
                else:
                    continue
                latest_reference = {
                    "stamp": extract_stamp(msg, sample_time),
                    "rotors": compute_planar_chain_state(
                        joints, module_params=REFERENCE_MODULE_PARAMS
                    )["rotors"],
                }
                continue

            rotor_name, rotor_frame = frame_map[topic]
            try:
                mocap_translation, mocap_rotation = extract_pose(msg)
            except TypeError:
                skipped_bad_pose[rotor_name] += 1
                continue

            mocap_time = extract_stamp(msg, sample_time)
            if mocap_time < window_start:
                continue
            if mocap_time > window_end:
                continue

            estimated = get_world_to_child(
                current_transforms=current_transforms,
                world_frame=world_frame,
                child_frame=rotor_frame,
                sample_time=mocap_time,
                max_age=max_tf_age,
            )
            if estimated is None:
                skipped_missing_tf[rotor_name] += 1
                continue

            pos_error_world = estimated["translation"] - mocap_translation
            pos_error = rotate_vector(quaternion_conjugate(mocap_rotation), pos_error_world)
            delta_q = quaternion_multiply(quaternion_conjugate(mocap_rotation), estimated["rotation"])
            roll_err, pitch_err, yaw_err = quaternion_to_euler(delta_q)

            series[rotor_name]["time"].append(mocap_time)
            series[rotor_name]["dx"].append(pos_error[0])
            series[rotor_name]["dy"].append(pos_error[1])
            series[rotor_name]["dxy"].append(float(np.linalg.norm(pos_error[:2])))
            series[rotor_name]["dz"].append(pos_error[2])
            series[rotor_name]["roll_rad"].append(wrap_to_pi(roll_err))
            series[rotor_name]["pitch_rad"].append(
                wrap_to_pi(pitch_err) - math.radians(10.0)
                if rotor_name == "thrust1"
                else wrap_to_pi(pitch_err) + math.radians(10.0)
            )
            # series[rotor_name]["pitch_rad"].append(wrap_to_pi(pitch_err))
            series[rotor_name]["yaw_rad"].append(wrap_to_pi(yaw_err))
            series[rotor_name]["angle_rad"].append(quaternion_angle_rad(delta_q))
            series[rotor_name]["tf_age"].append(estimated["max_age"])
            series[rotor_name]["mocap_x"].append(mocap_translation[0])
            series[rotor_name]["mocap_y"].append(mocap_translation[1])
            series[rotor_name]["est_x"].append(estimated["translation"][0])
            series[rotor_name]["est_y"].append(estimated["translation"][1])

            reference_position = None
            if latest_reference is not None:
                reference_age = mocap_time - latest_reference["stamp"]
                root_pose = get_world_to_child(
                    current_transforms=current_transforms,
                    world_frame=world_frame,
                    child_frame=reference_frame,
                    sample_time=mocap_time,
                    max_age=max_tf_age,
                )
                rotor_index = rotor_sort_key(rotor_name) - 1
                if (
                    root_pose is not None
                    and 0 <= rotor_index < len(latest_reference["rotors"])
                    and reference_age >= 0.0
                    and (max_reference_age is None or reference_age <= max_reference_age)
                ):
                    local_xy = latest_reference["rotors"][rotor_index]
                    local_position = np.array([local_xy[0], local_xy[1], 0.0], dtype=float)
                    reference_position = (
                        root_pose["translation"]
                        + rotate_vector(root_pose["rotation"], local_position)
                    )

            if reference_position is None:
                skipped_missing_reference[rotor_name] += 1
                series[rotor_name]["ref_dx"].append(float("nan"))
                series[rotor_name]["ref_dy"].append(float("nan"))
                series[rotor_name]["ref_dz"].append(float("nan"))
                series[rotor_name]["ref_x"].append(float("nan"))
                series[rotor_name]["ref_y"].append(float("nan"))
                series[rotor_name]["ref_z"].append(float("nan"))
                series[rotor_name]["ref_age"].append(float("nan"))
            else:
                reference_error_world = reference_position - mocap_translation
                reference_error = rotate_vector(
                    quaternion_conjugate(mocap_rotation), reference_error_world
                )
                series[rotor_name]["ref_dx"].append(reference_error[0])
                series[rotor_name]["ref_dy"].append(reference_error[1])
                series[rotor_name]["ref_dz"].append(reference_error[2])
                series[rotor_name]["ref_x"].append(reference_position[0])
                series[rotor_name]["ref_y"].append(reference_position[1])
                series[rotor_name]["ref_z"].append(reference_position[2])
                series[rotor_name]["ref_age"].append(reference_age)

    return series, skipped_missing_tf, skipped_bad_pose, skipped_missing_reference


def rotor_sort_key(name):
    match = re.search(r"(\d+)$", name)
    if match:
        return int(match.group(1))
    return name


def make_rotor_names(rotor_count):
    return ["thrust{}".format(i + 1) for i in range(rotor_count)]


def init_base_thrust_series(rotor_names):
    series = {"time": []}
    for rotor_name in rotor_names:
        series[rotor_name] = []
    return series


def collect_base_thrust_series(bag_path, command_topic, window_start, window_end):
    rotor_names = None
    series = None

    with rosbag.Bag(bag_path, "r") as bag:
        for _, msg, bag_time in bag.read_messages(topics=[command_topic]):
            sample_time = extract_stamp(msg, bag_time.to_sec())
            if sample_time < window_start:
                continue
            if sample_time > window_end:
                break

            base_thrust = list(getattr(msg, "base_thrust", []))
            if not base_thrust:
                continue

            if rotor_names is None:
                rotor_names = make_rotor_names(len(base_thrust))
                series = init_base_thrust_series(rotor_names)
            elif len(base_thrust) != len(rotor_names):
                raise RuntimeError(
                    "base_thrust length changed from {} to {} on topic '{}'.".format(
                        len(rotor_names), len(base_thrust), command_topic
                    )
                )

            series["time"].append(sample_time)
            for rotor_name, thrust in zip(rotor_names, base_thrust):
                series[rotor_name].append(float(thrust))

    return series


def init_servo_series(servo_indices):
    series = {"time": []}
    for servo_index in servo_indices:
        series[int(servo_index)] = []
    return series


def collect_servo_series(bag_path, servo_topic, servo_indices, window_start, window_end):
    servo_indices = [int(idx) for idx in servo_indices]
    series = init_servo_series(servo_indices)

    with rosbag.Bag(bag_path, "r") as bag:
        for _, msg, bag_time in bag.read_messages(topics=[servo_topic]):
            sample_time = extract_stamp(msg, bag_time.to_sec())
            if sample_time < window_start:
                continue
            if sample_time > window_end:
                break

            servo_map = {int(servo.index): float(servo.angle) for servo in getattr(msg, "servos", [])}
            if not servo_map:
                continue

            series["time"].append(sample_time)
            for servo_index in servo_indices:
                series[servo_index].append(servo_map.get(servo_index, float("nan")))

    return series


def servo_ticks_to_rad(values):
    return np.asarray(values, dtype=float) * (2.0 * math.pi / SERVO_TICKS_PER_REV) - (3.14 / 2.0)


def summarize_series(series):
    lines = []
    for rotor_name in sorted(series.keys(), key=rotor_sort_key):
        values = series[rotor_name]
        dx = np.asarray(values["dx"], dtype=float)
        dy = np.asarray(values["dy"], dtype=float)
        dxy = np.asarray(values["dxy"], dtype=float)
        dz = np.asarray(values["dz"], dtype=float)
        angle = np.asarray(values["angle_rad"], dtype=float)
        tf_age = np.asarray(values["tf_age"], dtype=float)
        if len(dx) == 0:
            continue
        lines.append(
            (
                rotor_name,
                len(dx),
                math.sqrt(float(np.mean(dx ** 2))),
                math.sqrt(float(np.mean(dy ** 2))),
                math.sqrt(float(np.mean(dxy ** 2))),
                float(np.max(np.abs(dx))),
                float(np.max(np.abs(dy))),
                float(np.max(dxy)),
                float(np.max(np.abs(dz))),
                float(np.mean(angle)),
                math.sqrt(float(np.mean(angle ** 2))),
                float(np.max(angle)),
                float(np.max(tf_age)),
            )
        )
    return lines


def print_summary(series, skipped_missing_tf, skipped_bad_pose):
    summary = summarize_series(series)
    if not summary:
        print("No synchronized mocap/TF samples were found.")
        return

    print(
        "{:<8s} {:>7s} {:>12s} {:>12s} {:>12s} {:>12s} {:>12s} {:>12s} {:>12s} {:>14s} {:>14s} {:>12s} {:>12s}".format(
            "rotor",
            "samples",
            "rmse_x_mocap[m]",
            "rmse_y_mocap[m]",
            "rmse_xy_mocap[m]",
            "max|x|[m]",
            "max|y|[m]",
            "max_xy[m]",
            "max|z|[m]",
            "mean_att[rad]",
            "rms_att[rad]",
            "max_att[rad]",
            "max_tf_age",
        )
    )
    for row in summary:
        print(
            "{:<8s} {:>7d} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f} {:>14.3f} {:>14.3f} {:>12.3f} {:>12.4f}".format(
                *row
            )
        )

    for rotor_name in sorted(set(list(skipped_missing_tf.keys()) + list(skipped_bad_pose.keys())), key=rotor_sort_key):
        missing_tf = skipped_missing_tf.get(rotor_name, 0)
        bad_pose = skipped_bad_pose.get(rotor_name, 0)
        if missing_tf or bad_pose:
            print(
                "{}: skipped {} samples without valid TF chain, {} samples with unsupported pose type".format(
                    rotor_name, missing_tf, bad_pose
                )
            )


def print_reference_summary(series, reference_topic, skipped_missing_reference):
    rows = []
    for rotor_name in sorted(series.keys(), key=rotor_sort_key):
        values = series[rotor_name]
        dx = np.asarray(values["ref_dx"], dtype=float)
        dy = np.asarray(values["ref_dy"], dtype=float)
        valid = np.isfinite(dx) & np.isfinite(dy)
        if not np.any(valid):
            continue
        dxy = np.hypot(dx[valid], dy[valid])
        rows.append(
            (
                rotor_name,
                int(np.sum(valid)),
                math.sqrt(float(np.mean(dx[valid] ** 2))),
                math.sqrt(float(np.mean(dy[valid] ** 2))),
                math.sqrt(float(np.mean(dxy ** 2))),
                float(np.max(dxy)),
            )
        )

    print("Command-reference rotor position summary from {}:".format(reference_topic))
    if not rows:
        print("No synchronized command-reference/mocap samples were found.")
        return
    print(
        "{:<8s} {:>7s} {:>12s} {:>12s} {:>12s} {:>12s}".format(
            "rotor", "samples", "rmse_x[m]", "rmse_y[m]", "rmse_xy[m]", "max_xy[m]"
        )
    )
    for row in rows:
        print("{:<8s} {:>7d} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f}".format(*row))
    for rotor_name in sorted(skipped_missing_reference.keys(), key=rotor_sort_key):
        skipped = skipped_missing_reference[rotor_name]
        if skipped:
            print(
                "{}: skipped {} command-reference samples (missing/stale command or reference-frame TF)".format(
                    rotor_name, skipped
                )
            )


def summarize_base_thrust_series(series):
    if not series:
        return []

    lines = []
    for rotor_name in sorted([key for key in series.keys() if key != "time"], key=rotor_sort_key):
        values = np.asarray(series[rotor_name], dtype=float)
        if len(values) == 0:
            continue
        lines.append(
            (
                rotor_name,
                len(values),
                float(np.mean(values)),
                math.sqrt(float(np.mean(values ** 2))),
                float(np.min(values)),
                float(np.max(values)),
            )
        )
    return lines


def print_base_thrust_summary(series, command_topic):
    summary = summarize_base_thrust_series(series)
    if not summary:
        print("No base thrust samples were found on '{}'.".format(command_topic))
        return

    print("Base thrust summary from {}:".format(command_topic))
    print(
        "{:<8s} {:>7s} {:>12s} {:>12s} {:>12s} {:>12s}".format(
            "rotor", "samples", "mean[N]", "rms[N]", "min[N]", "max[N]"
        )
    )
    for row in summary:
        print("{:<8s} {:>7d} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f}".format(*row))


def summarize_servo_series(series):
    if not series or not series.get("time"):
        return []

    lines = []
    for servo_index in sorted(key for key in series.keys() if key != "time"):
        values = np.asarray(series[servo_index], dtype=float)
        finite_values = values[np.isfinite(values)]
        if len(finite_values) == 0:
            continue
        lines.append(
            (
                servo_index,
                len(finite_values),
                float(np.mean(finite_values)),
                math.sqrt(float(np.mean(finite_values ** 2))),
                float(np.min(finite_values)),
                float(np.max(finite_values)),
            )
        )
    return lines


def print_servo_summary(series, servo_topic):
    summary = summarize_servo_series(series)
    if not summary:
        print("No servo state samples were found on '{}'.".format(servo_topic))
        return

    print("Servo angle summary from {}:".format(servo_topic))
    print(
        "{:<8s} {:>7s} {:>12s} {:>12s} {:>12s} {:>12s}".format(
            "index", "samples", "mean[tick]", "rms[tick]", "min[tick]", "max[tick]"
        )
    )
    for row in summary:
        print("{:<8d} {:>7d} {:>12.5f} {:>12.5f} {:>12.5f} {:>12.5f}".format(*row))


def write_csv(csv_path, series):
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "rotor",
                "time",
                "dx_mocap",
                "dy_mocap",
                "dxy_mocap",
                "dz_mocap",
                "roll_rad",
                "pitch_rad",
                "yaw_rad",
                "angle_rad",
                "tf_age",
                "mocap_x",
                "mocap_y",
                "est_x",
                "est_y",
                "ref_dx_mocap",
                "ref_dy_mocap",
                "ref_dz_mocap",
                "ref_x",
                "ref_y",
                "ref_z",
                "ref_age",
            ]
        )
        for rotor_name in sorted(series.keys(), key=rotor_sort_key):
            values = series[rotor_name]
            sample_count = len(values["time"])
            for i in range(sample_count):
                writer.writerow(
                    [
                        rotor_name,
                        values["time"][i],
                        values["dx"][i],
                        values["dy"][i],
                        values["dxy"][i],
                        values["dz"][i],
                        values["roll_rad"][i],
                        values["pitch_rad"][i],
                        values["yaw_rad"][i],
                        values["angle_rad"][i],
                        values["tf_age"][i],
                        values["mocap_x"][i],
                        values["mocap_y"][i],
                        values["est_x"][i],
                        values["est_y"][i],
                        values["ref_dx"][i],
                        values["ref_dy"][i],
                        values["ref_dz"][i],
                        values["ref_x"][i],
                        values["ref_y"][i],
                        values["ref_z"][i],
                        values["ref_age"][i],
                    ]
                )


def plot_series(series, base_thrust_series, servo_series, output_path, x_axis_duration):
    rotor_names = sorted(series.keys(), key=rotor_sort_key)
    if not rotor_names:
        raise RuntimeError("Nothing to plot.")
    x_ticks = np.arange(0.0, x_axis_duration, 5.0)

    fig, axes = plt.subplots(
        2,
        len(rotor_names) + 1,
        figsize=(max(4 * (len(rotor_names) + 1), 4), 5.6),
        squeeze=False,
    )
    fig.suptitle("Rotor mocap vs TF/reference position estimate", fontsize=14)

    for col, rotor_name in enumerate(rotor_names):
        values = series[rotor_name]
        t = np.asarray(values["time"], dtype=float)
        if len(t) == 0:
            continue
        t = t - t[0]

        ax_xy = axes[0][col]
        ax_att = axes[1][col]

        ax_xy.plot(
            t,
            values["dx"],
            label="x (estimated)",
            color="#0072B2",
            linewidth=1.2,
            zorder=3,
        )
        ax_xy.plot(
            t,
            values["dy"],
            label="y (estimated)",
            color="#D55E00",
            linewidth=1.2,
            zorder=3,
        )
        if np.any(np.isfinite(np.asarray(values["ref_dx"], dtype=float))):
            ax_xy.plot(
                t,
                values["ref_dx"],
                label="x (commanded)",
                color="#56B4E9",
                linewidth=2.5,
                # linestyle="--",
                # marker="o",
                markersize=3.0,
                markevery=50,
                alpha=0.8,
                zorder=2,
            )
            ax_xy.plot(
                t,
                values["ref_dy"],
                label="y (commanded)",
                color="#E69F00",
                linewidth=2.5,
                # linestyle="--",
                # marker="s",
                markersize=3.0,
                markevery=50,
                alpha=0.8,
                zorder=2,
            )
        # ax_xy.plot(t, values["dxy"], label="xy norm in mocap frame", color="#2ca02c", linewidth=1.4, linestyle="--")
        plot_rotor_name = {
            "thrust1": "Thruster 1",
            "thrust2": "Thruster 2",
            "thrust3": "Thruster 3",
            "thrust4": "Thruster 4",
        }
        # ax_xy.set_title("Position estimation error of {}".format(plot_rotor_name.get(rotor_name, rotor_name)))
        ax_xy.set_xlim(0.0, x_axis_duration)
        ax_xy.set_ylim(-0.25, 0.25)
        ax_xy.set_xticks(x_ticks)
        ax_xy.set_yticks([-0.2, -0.1, 0.0, 0.1, 0.2])
        ax_xy.text(1.0, -0.05, "[s]", transform=ax_xy.transAxes, ha="right", va="top", fontsize=10)
        ax_xy.text(-0.08, 1.0, "[m]", transform=ax_xy.transAxes, ha="left", va="bottom", fontsize=10)
        ax_xy.grid(True, linestyle=":", linewidth=0.8)
        ax_xy.legend(loc="upper center", ncol=2, fontsize=8)

        ax_att.plot(t, values["roll_rad"], label="roll", color="#009E73", linewidth=1.1)
        ax_att.plot(t, values["pitch_rad"], label="pitch", color="#E69F00", linewidth=1.1)
        ax_att.plot(t, values["yaw_rad"], label="yaw", color="#CC79A7", linewidth=1.1)
        # ax_att.plot(t, values["angle_rad"], label="angle norm", color="#d62728", linewidth=1.4, linestyle="--")
        # ax_att.set_title("Attitude estimation error of {}".format(plot_rotor_name.get(rotor_name, rotor_name)))
        ax_att.set_xlim(0.0, x_axis_duration)
        ax_att.set_ylim(-0.3, 0.3)
        ax_att.set_xticks(x_ticks)
        ax_att.set_yticks([-0.2, 0.0, 0.2])
        ax_att.text(1.0, -0.05, "[s]", transform=ax_att.transAxes, ha="right", va="top", fontsize=10)
        ax_att.text(-0.12, 1.0, "[rad]", transform=ax_att.transAxes, ha="left", va="bottom", fontsize=10)
        ax_att.grid(True, linestyle=":", linewidth=0.8)
        ax_att.legend(loc="upper center", ncol=3, fontsize=9)

    ax_servo = axes[0][-1]
    if servo_series and servo_series.get("time"):
        servo_indices = sorted(key for key in servo_series.keys() if key != "time")
        servo_t = np.asarray(servo_series["time"], dtype=float)
        servo_t = servo_t - servo_t[0]
        colors = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9", "#000000", "#F0E442"]
        for idx, servo_index in enumerate(servo_indices):
            ax_servo.plot(
                servo_t,
                servo_ticks_to_rad(servo_series[servo_index]),
                # label="servo[{}]".format(servo_index),
                label="servo angle",
                color=colors[idx % len(colors)],
                linewidth=1.3,
            )

        # ax_servo.set_title("Servo state angle")
        ax_servo.set_xlim(0.0, x_axis_duration)
        # ax_servo.set_ylim(2.5, 4.5)
        ax_servo.set_xticks(x_ticks)
        # ax_servo.set_yticks([2.5, 3.0, 3.5, 4.0])
        ax_servo.text(1.0, -0.05, "[s]", transform=ax_servo.transAxes, ha="right", va="top", fontsize=10)
        ax_servo.text(-0.12, 1.0, "[rad]", transform=ax_servo.transAxes, ha="left", va="bottom", fontsize=10)
        ax_servo.grid(True, linestyle=":", linewidth=0.8)
        ax_servo.legend(loc="upper center", ncol=min(2, len(servo_indices)), fontsize=9)
    else:
        # ax_servo.set_title("Servo state angle")
        ax_servo.text(0.5, 0.5, "No servo state samples", ha="center", va="center", transform=ax_servo.transAxes)
        ax_servo.set_xticks([])
        ax_servo.set_yticks([])
        ax_servo.grid(False)

    ax_thrust = axes[1][-1]
    if base_thrust_series and base_thrust_series.get("time"):
        thrust_rotor_names = sorted(
            [key for key in base_thrust_series.keys() if key != "time"],
            key=rotor_sort_key,
        )
        thrust_t = np.asarray(base_thrust_series["time"], dtype=float)
        thrust_t = thrust_t - thrust_t[0]
        plot_rotor_name = {
            "thrust1": "Thruster 1",
            "thrust2": "Thruster 2",
            "thrust3": "Thruster 3",
            "thrust4": "Thruster 4",
        }
        colors = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9", "#000000", "#F0E442"]
        for idx, rotor_name in enumerate(thrust_rotor_names):
            ax_thrust.plot(
                thrust_t,
                base_thrust_series[rotor_name],
                label=plot_rotor_name.get(rotor_name, rotor_name),
                color=colors[idx % len(colors)],
                linewidth=1.3,
            )

        # ax_thrust.set_title("Target thrust of each rotor")
        ax_thrust.set_xlim(0.0, x_axis_duration)
        ax_thrust.set_ylim(4.0, 20.0)
        ax_thrust.set_xticks(x_ticks)
        ax_thrust.set_yticks([4, 8, 12, 16])
        ax_thrust.text(1.0, -0.05, "[s]", transform=ax_thrust.transAxes, ha="right", va="top", fontsize=10)
        ax_thrust.text(-0.08, 1.0, "[N]", transform=ax_thrust.transAxes, ha="left", va="bottom", fontsize=10)
        ax_thrust.grid(True, linestyle=":", linewidth=0.8)
        ax_thrust.legend(loc="upper center", ncol=min(2, len(thrust_rotor_names)), fontsize=9)
    else:
        ax_thrust.set_title("Target thrust of each rotor")
        ax_thrust.text(0.5, 0.5, "No base thrust samples", ha="center", va="center", transform=ax_thrust.transAxes)
        ax_thrust.set_xticks([])
        ax_thrust.set_yticks([])
        ax_thrust.grid(False)

    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.97])
    fig.savefig(output_path, dpi=160)
    plt.close(fig)


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Compare rotor mocap truth topics like /hydrus/thrust1/mocap with the estimated rotor pose "
            "reconstructed from /tf and /tf_static. Also reconstruct rotor positions from the "
            "soft-joint command reference and plot both xy errors."
        )
    )
    parser.add_argument("bag", help="Input rosbag path")
    parser.add_argument("--namespace", default="hydrus", help="Robot namespace, e.g. hydrus")
    parser.add_argument("--world-frame", default="world", help="World frame name used in TF")
    parser.add_argument(
        "--window-start-seconds",
        type=float,
        default=DEFAULT_WINDOW_START_SECONDS,
        help="Plot window start [s] from bag start",
    )
    parser.add_argument(
        "--window-end-seconds",
        type=float,
        default=DEFAULT_WINDOW_END_SECONDS,
        help="Plot window end [s] from bag start",
    )
    parser.add_argument(
        "--ignore-seconds",
        type=float,
        default=30.0,
        help="Legacy trigger-window mode: ignore the first N seconds from bag start before searching the trigger topic",
    )
    parser.add_argument(
        "--plot-duration",
        type=float,
        default=25.0,
        help="Legacy trigger-window mode: plot this many seconds from the first trigger message after --ignore-seconds",
    )
    parser.add_argument(
        "--trigger-topic",
        help="Trigger topic. Default: /<namespace>/soft_joint_reference_interp",
    )
    parser.add_argument(
        "--reference-topic",
        help="JointState command used for command-based rotor FK. Default: /<namespace>/target_soft_joints_ctrl",
    )
    parser.add_argument(
        "--reference-frame",
        help="TF frame in which command-based planar FK starts. Default: <namespace>/root",
    )
    parser.add_argument(
        "--max-reference-age",
        type=float,
        default=None,
        help=(
            "Optional maximum command age [s] when matching a mocap sample. "
            "By default the latest target command is held until the next command."
        ),
    )
    parser.add_argument(
        "--max-tf-age",
        type=float,
        default=0.2,
        help="Maximum allowed age [s] of dynamic TF segments when matching mocap samples",
    )
    parser.add_argument(
        "--command-topic",
        help="FourAxisCommand topic for base thrust overlay. Default: /<namespace>/four_axes/command",
    )
    parser.add_argument(
        "--servo-topic",
        help="ServoStates topic for servo-angle overlay. Default: /<namespace>/servo/states",
    )
    parser.add_argument(
        "--servo-indices",
        nargs="+",
        type=int,
        default=list(DEFAULT_SERVO_INDICES),
        help="ServoState indices to overlay from the ServoStates topic",
    )
    parser.add_argument("--tf-topic", default="/tf", help="Dynamic TF topic")
    parser.add_argument("--tf-static-topic", default="/tf_static", help="Static TF topic")
    parser.add_argument(
        "--output",
        help="Output PNG path. Default: <bag_basename>_rotor_mocap_estimation_error.png",
    )
    parser.add_argument(
        "--csv",
        help="Optional CSV path for per-sample error export",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    bag_path = os.path.abspath(args.bag)
    bag_stem = os.path.splitext(os.path.basename(bag_path))[0]
    command_topic = args.command_topic or "/{}/four_axes/command".format(normalize_name(args.namespace))
    servo_topic = args.servo_topic or "/{}/servo/states".format(normalize_name(args.namespace))
    reference_topic = args.reference_topic or "/{}/target_soft_joints_ctrl".format(
        normalize_name(args.namespace)
    )
    reference_frame = args.reference_frame or "{}/root".format(normalize_name(args.namespace))

    _, window_start, window_end = find_fixed_window(
        bag_path=bag_path,
        window_start_seconds=args.window_start_seconds,
        window_end_seconds=args.window_end_seconds,
    )
    output_path = args.output or os.path.join(
        os.path.dirname(bag_path), "{}_rotor_mocap_estimation_error.png".format(bag_stem)
    )

    series, skipped_missing_tf, skipped_bad_pose, skipped_missing_reference = collect_error_series(
        bag_path=bag_path,
        namespace=args.namespace,
        world_frame=args.world_frame,
        max_tf_age=args.max_tf_age,
        window_start=window_start,
        window_end=window_end,
        tf_topic=args.tf_topic,
        tf_static_topic=args.tf_static_topic,
        reference_topic=reference_topic,
        reference_frame=reference_frame,
        max_reference_age=args.max_reference_age,
    )
    base_thrust_series = collect_base_thrust_series(
        bag_path=bag_path,
        command_topic=command_topic,
        window_start=window_start,
        window_end=window_end,
    )
    servo_series = collect_servo_series(
        bag_path=bag_path,
        servo_topic=servo_topic,
        servo_indices=args.servo_indices,
        window_start=window_start,
        window_end=window_end,
    )

    if not any(len(values["time"]) > 0 for values in series.values()):
        raise RuntimeError(
            "No valid mocap/TF pairs were found in the requested fixed window [{:.3f}, {:.3f}] seconds.".format(
                args.window_start_seconds, args.window_end_seconds
            )
        )

    plot_series(
        series,
        base_thrust_series,
        servo_series,
        output_path,
        x_axis_duration=args.window_end_seconds - args.window_start_seconds,
    )
    print_summary(series, skipped_missing_tf, skipped_bad_pose)
    print_reference_summary(series, reference_topic, skipped_missing_reference)
    print_base_thrust_summary(base_thrust_series, command_topic)
    print_servo_summary(servo_series, servo_topic)
    print(
        "Plotting fixed bag window [{:.3f}, {:.3f}] seconds (absolute stamps [{:.3f}, {:.3f}]).".format(
            args.window_start_seconds, args.window_end_seconds, window_start, window_end
        )
    )
    print("Command topic: {}".format(command_topic))
    print(
        "Soft-joint reference topic: {} (FK frame: {}, max age: {})".format(
            reference_topic,
            reference_frame,
            "unlimited (zero-order hold)"
            if args.max_reference_age is None
            else "{:.3f} s".format(args.max_reference_age),
        )
    )
    print("Servo topic: {} (indices: {})".format(servo_topic, ", ".join(str(idx) for idx in args.servo_indices)))
    print("Saved plot to {}".format(output_path))

    if args.csv:
        csv_path = os.path.abspath(args.csv)
        write_csv(csv_path, series)
        print("Saved CSV to {}".format(csv_path))


if __name__ == "__main__":
    main()
