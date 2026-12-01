#!/usr/bin/env python3
# Copyright 2026 ZQU-Foray
"""A15: record one clock-driven trajectory and replay only raw inputs.

No localization algorithm is implemented here. Run the simulation with
experiment_zero_noise:=true first, with start_nav2:=false and one cmd_vel owner.
A bag never becomes independent truth merely because it was recorded: the
truth topic comes from Gazebo ECM worldPose, at the lidar snapshot timestamp.
"""

import argparse
import hashlib
import json
import math
import os
import pathlib
import random
import signal
import subprocess
import sys
import time

# ROS 2 Humble bag play --topics supports selecting raw inputs; do not replay
# /aft_mapped_to_init or /localization/state beside a running estimator.
RAW_TOPICS = (
    "/clock",
    "/livox/imu",
    "/livox/lidar",
    "/livox/lidar_points",
    "/sim/lidar_ground_truth",
)
RAW_TYPES = {
    "/clock": "rosgraph_msgs/msg/Clock",
    "/livox/imu": "sensor_msgs/msg/Imu",
    "/livox/lidar": "livox_ros_driver2/msg/CustomMsg",
    "/livox/lidar_points": "sensor_msgs/msg/PointCloud2",
    "/sim/lidar_ground_truth": "geometry_msgs/msg/PoseStamped",
}
RECORD_TOPICS = RAW_TOPICS + (
    "/sim/pose_info",
    "/aft_mapped_to_init",
    "/diesel/sentry/localization/state",
)
# D31: at y=2, x=1 the unobstructed corridor is ~6 m; 0.5 m/s for
# 10 simulated seconds stays within that corridor (not a precision threshold).
TRAJECTORY = (("settle", 3.0, 0.0), ("move", 10.0, 0.5), ("stop", 3.0, 0.0))


def file_sha256(path):
    """Hash a source/config input for an auditable run manifest."""
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def manifest(repository, *, seed=0):
    """Capture source and SDF/config identity; no invented sensor calibration."""
    inputs = (
        "src/diesel_simulation_bringup/models/diesel_sim_robot/model.sdf",
        "src/diesel_simulation_bringup/config/point_lio_sim.yaml",
        "src/diesel_simulation_bringup/config/robots/sentry.yaml",
        "src/diesel_sim_livox/scan_mode/mid360.csv.gz",
        "src/diesel_sim_livox/src/livox_mid360_system.cpp",
        "src/diesel_simulation_bringup/launch/simulation.launch.py",
        "src/diesel_simulation_bringup/scripts/imu_experiment.py",
        "src/diesel_sim_tools/diesel_sim_tools/experiment_eval.py",
    )
    hashes = {name: file_sha256(repository / name) for name in inputs}
    git = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=repository,
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()
    return {
        "schema": 1,
        "git": git,
        "input_sha256": hashes,
        "tracked_inputs_clean": subprocess.run(
            ["git", "diff", "--quiet", "HEAD", "--", *inputs],
            cwd=repository,
            check=False,
        ).returncode
        == 0,
        "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "unset"),
        "gz_partition": os.environ.get(
            "GZ_PARTITION", os.environ.get("IGN_PARTITION", "unset")
        ),
        "seed": seed,
        "zero_noise": "requires experiment_zero_noise:=true; check measured IMU variance",
        "trajectory": TRAJECTORY,
        "raw_topics": RAW_TOPICS,
        "record_topics": RECORD_TOPICS,
        "truth": "Gazebo ECM worldPose(front_mid360), acquisition stamp, map frame",
        "note": "CustomMsg offsets are synthetic; no physical within-frame motion deskew",
    }


def check_bag(path):
    """Read rosbag2 metadata and reject absent raw inputs or empty streams."""
    import yaml

    with open(path / "metadata.yaml", encoding="utf-8") as stream:
        info = yaml.safe_load(stream)["rosbag2_bagfile_information"]
    rows = {
        row["topic_metadata"]["name"]: row for row in info["topics_with_message_count"]
    }
    counts = {name: row["message_count"] for name, row in rows.items()}
    missing = [topic for topic in RAW_TOPICS if counts.get(topic, 0) == 0]
    if missing:
        raise ValueError(f"bag missing required raw streams: {', '.join(missing)}")
    for topic, expected_type in RAW_TYPES.items():
        metadata = rows[topic]["topic_metadata"]
        if metadata.get("type") != expected_type:
            raise ValueError(f"wrong ROS type for {topic}")
        if metadata.get("serialization_format") != "cdr":
            raise ValueError(f"wrong serialization for {topic}")
        if not yaml.safe_load(metadata.get("offered_qos_profiles") or ""):
            raise ValueError(f"missing publisher QoS for {topic}")
    return counts


def check_single_source(node, topics):
    """Fail before playback if a live simulator already publishes raw topics."""
    shared = [topic for topic in topics if node.get_publishers_info_by_topic(topic)]
    if shared:
        raise ValueError(f"live publisher conflicts with replay: {', '.join(shared)}")


def drive(node):
    """Publish a stop/move/stop Twist from /clock, never wall-clock duration."""
    import rclpy
    from geometry_msgs.msg import Twist
    from rosgraph_msgs.msg import Clock

    pub = node.create_publisher(Twist, "/diesel/sentry/cmd_vel", 10)
    clock = [None]

    def on_clock(message):
        clock[0] = message.clock.sec + message.clock.nanosec * 1e-9

    sub = node.create_subscription(Clock, "/clock", on_clock, 10)
    deadline = time.monotonic() + 30.0  # startup wall-time safety bound
    while clock[0] is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if clock[0] is None:
        raise RuntimeError("/clock unavailable: trajectory never started")
    start = clock[0]
    total = sum(duration for _, duration, _ in TRAJECTORY)
    last = start
    try:
        while clock[0] - start < total:
            rclpy.spin_once(node, timeout_sec=0.05)
            if clock[0] < last:
                raise RuntimeError("/clock reset during experiment")
            last = clock[0]
            elapsed = clock[0] - start
            remaining = elapsed
            speed = 0.0
            for _, duration, phase_speed in TRAJECTORY:
                if remaining < duration:
                    speed = phase_speed
                    break
                remaining -= duration
            twist = Twist()
            twist.linear.x = speed
            pub.publish(twist)
            if time.monotonic() > deadline + 120.0:  # stalled simulation guard
                raise RuntimeError("simulation clock stopped during trajectory")
    finally:
        stop = Twist()
        for _ in range(10):  # D31: send repeated zero commands on all exit paths
            pub.publish(stop)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)


def record(directory, repository):
    """Capture raw + baseline status from an already running no-noise chain."""
    import rclpy

    if directory.exists():
        raise ValueError(f"refusing to overwrite existing bag: {directory}")
    rclpy.init()
    node = rclpy.create_node("sim_imu_experiment_record")
    recorder = None
    try:
        # No multiple command publishers: avoid Nav2 idle zero-speed interference.
        check_single_source(node, ("/diesel/sentry/cmd_vel",))
        recorder = subprocess.Popen(
            [
                "ros2",
                "bag",
                "record",
                "--use-sim-time",
                "-o",
                str(directory),
                *RECORD_TOPICS,
            ],
            start_new_session=True,
        )
        # Discovery must be complete before the robot moves; do not infer it
        # from recorder exit status alone. The bag metadata is checked below.
        time.sleep(3.0)
        if recorder.poll() is not None:
            raise RuntimeError("rosbag2 recorder exited before trajectory")
        drive(node)
    finally:
        if recorder is not None and recorder.poll() is None:
            os.killpg(recorder.pid, signal.SIGINT)
            recorder.wait(timeout=30)
        node.destroy_node()
        rclpy.shutdown()
    counts = check_bag(directory)
    result = manifest(repository)
    result["message_counts"] = counts
    (directory / "experiment.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return result


def play(directory):
    """Play only original inputs, never the saved estimator outputs."""
    import rclpy

    check_bag(directory)
    rclpy.init()
    node = rclpy.create_node("sim_imu_experiment_replay_guard")
    try:
        check_single_source(node, RAW_TOPICS)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return subprocess.call(
        [
            "ros2",
            "bag",
            "play",
            str(directory),
            "--disable-keyboard-controls",
            "--topics",
            *RAW_TOPICS,
        ]
    )


def compare(source, output):
    """Replay one bag against isolated point_lio + localization, capture outputs.

    No Gazebo or bridge starts in replay_only. Separate DDS domain must be set
    by the caller; the guard refuses a live /clock or sensor publisher. Store
    the launch log beside the output bag for postmortem if a gate fails.
    """
    if output.exists():
        raise ValueError(f"refusing to overwrite existing bag: {output}")
    check_bag(source)
    log_path = output.with_suffix(".launch.log")
    if log_path.exists():
        raise ValueError(f"refusing to overwrite existing log: {log_path}")
    launcher = None
    recorder = None
    with open(log_path, "w", encoding="utf-8") as log:
        try:
            launcher = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "diesel_simulation_bringup",
                    "localization_sim.launch.py",
                    "replay_only:=true",
                    "point_lio_delay:=0.5",
                    "initial_pose_delay:=6.0",
                    "x:=1.0",
                    "y:=2.0",
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            recorder = subprocess.Popen(
                [
                    "ros2",
                    "bag",
                    "record",
                    "--use-sim-time",
                    "-o",
                    str(output),
                    *RECORD_TOPICS,
                ],
                start_new_session=True,
            )
            # Recorded /clock starts only after the player; process and topic
            # discovery need wall-clock lead time before consuming the 3s settle.
            time.sleep(3.0)
            if launcher.poll() is not None or recorder.poll() is not None:
                raise RuntimeError("baseline launch or recorder exited before playback")
            if play(source) != 0:
                raise RuntimeError("raw-input playback failed")
        finally:
            for process in (recorder, launcher):
                if process is not None and process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=30)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=10)
    if not output.exists():
        raise ValueError("comparator did not record any bag")
    check_bag(output)
    return report(
        output,
        truth_bag=source,
        fault_metadata=(
            source / "fault.json" if (source / "fault.json").exists() else None
        ),
    )


def in_window(stamp, first_stamp, start, duration):
    """Fault interval is half-open, measured in acquisition-time seconds."""
    return first_stamp + start <= stamp < first_stamp + start + duration


def mask_lidar(message):
    """Occlude forward-facing rays (positive sensor-frame x), not timestamps."""
    message.points = [point for point in message.points if point.x <= 0.0]
    message.point_num = len(message.points)
    return message


def mask_cloud(message):
    """Apply the same x<=0 spatial mask to the paired PointCloud2 stream."""
    from sensor_msgs_py import point_cloud2

    fields = message.fields
    names = [field.name for field in fields]
    x_index = names.index("x")
    samples = [
        row
        for row in point_cloud2.read_points(message, field_names=names, skip_nans=False)
        if row[x_index] <= 0.0
    ]
    return point_cloud2.create_cloud(message.header, fields, samples)


def apply_imu_fault(message, fault, value, rng):
    """Alter only gyro.z, preserving IMU stamp, frame and other axes."""
    if fault == "imu-bias":
        message.angular_velocity.z += value
    elif fault == "imu-noise":
        message.angular_velocity.z += rng.gauss(0.0, value)
    else:
        raise ValueError(f"unsupported IMU fault: {fault}")
    return message


def inject(source, target, *, fault, start, duration, value, seed):
    """Rewrite exactly one independent sensor fault into a new ROS 2 bag.

    The source bag is never edited. Gazebo truth, /clock and the other sensor
    remain byte-for-byte unchanged; matched CustomMsg and PointCloud2 get the
    same occlusion/drop interval. Values are experiment inputs, never claimed
    as a measured real-vehicle IMU calibration.
    """
    import rosbag2_py
    from livox_ros_driver2.msg import CustomMsg
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import Imu, PointCloud2

    if target.exists():
        raise ValueError(f"refusing to overwrite existing bag: {target}")
    if (
        not (math.isfinite(start) and math.isfinite(duration))
        or start < 0
        or duration <= 0
    ):
        raise ValueError("fault start must be >=0 and duration >0, both finite")
    if fault in ("imu-bias", "imu-noise") and (
        value is None or not math.isfinite(value) or value <= 0
    ):
        raise ValueError(
            "IMU gyro.z bias/sigma must be a positive explicit rad/s value"
        )
    if fault not in ("imu-bias", "imu-noise", "lidar-drop", "lidar-occlusion"):
        raise ValueError(f"unknown fault: {fault}")
    check_bag(source)
    converter = rosbag2_py.ConverterOptions("cdr", "cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(source), storage_id="sqlite3"), converter
    )
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(target), storage_id="sqlite3"), converter
    )
    for topic in reader.get_all_topics_and_types():
        writer.create_topic(topic)  # preserve ROS type and offered publisher QoS
    rng = random.Random(seed)
    first = None
    mutated = 0
    dropped = 0
    try:
        while reader.has_next():
            topic, payload, bag_stamp = reader.read_next()
            if topic == "/sim/lidar_ground_truth" and first is None:
                from geometry_msgs.msg import PoseStamped

                truth = deserialize_message(payload, PoseStamped)
                first = truth.header.stamp.sec + truth.header.stamp.nanosec * 1e-9
            if first is None or topic not in (
                "/livox/imu",
                "/livox/lidar",
                "/livox/lidar_points",
            ):
                writer.write(topic, payload, bag_stamp)
                continue
            msg_type = {
                "/livox/imu": Imu,
                "/livox/lidar": CustomMsg,
                "/livox/lidar_points": PointCloud2,
            }[topic]
            msg = deserialize_message(payload, msg_type)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not in_window(stamp, first, start, duration):
                writer.write(topic, payload, bag_stamp)
                continue
            if fault == "lidar-drop" and topic in (
                "/livox/lidar",
                "/livox/lidar_points",
            ):
                dropped += 1
                continue
            if fault == "lidar-occlusion" and topic == "/livox/lidar":
                msg = mask_lidar(msg)
            elif fault == "lidar-occlusion" and topic == "/livox/lidar_points":
                msg = mask_cloud(msg)
            elif fault in ("imu-bias", "imu-noise") and topic == "/livox/imu":
                msg = apply_imu_fault(msg, fault, value, rng)
            else:
                writer.write(topic, payload, bag_stamp)
                continue
            writer.write(topic, serialize_message(msg), bag_stamp)
            mutated += 1
    finally:
        writer.close()
    check_bag(target)
    summary = {
        "source": str(source),
        "fault": fault,
        "start_s": start,
        "duration_s": duration,
        "gyro_z_value_rad_s": value,
        "seed": seed,
        "first_truth_stamp_s": first,
        "mutated": mutated,
        "dropped": dropped,
        "status": "generated" if mutated or dropped else "not_applied",
    }
    (target / "fault.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    if summary["status"] != "generated":
        raise ValueError("fault window had no sensor samples")
    return summary


def report(directory, *, fault_metadata=None, truth_bag=None):
    """Evaluate only recorded algorithm messages against Gazebo physics truth.

    Missing estimator output is explicitly NOT_MEASURED rather than zero error.
    Existing A2/A12 thresholds are not reused for fault accuracy verdicts.
    """
    import rosbag2_py
    from ament_index_python.packages import get_package_share_directory
    from diesel_localization_ros.msg import LocalizationState
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    from diesel_sim_tools import experiment_eval, lio_eval, profile

    robot = profile.load_robot_named(
        get_package_share_directory("diesel_simulation_bringup"), ""
    )
    # 1e-9 rad: reject any non-planar SDF/profile rotation beyond float noise.
    if any(abs(angle) > 1e-9 for angle in robot.lidar.pose[3:]):
        raise ValueError("A15 2D truth evaluation requires zero sensor roll/pitch/yaw")
    extrinsic_xy = robot.lidar.pose[:2]
    recorded_counts = check_bag(directory)
    source_counts = check_bag(truth_bag) if truth_bag else recorded_counts
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(directory), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    truth = lio_eval.TruthTrack()
    odom = []
    states = []
    state_poses = []
    zero_stamp_states = 0
    first = None
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        if topic == "/sim/lidar_ground_truth" and not truth_bag:
            msg = deserialize_message(payload, PoseStamped)
            t = experiment_eval.seconds(msg.header.stamp)
            if msg.header.frame_id != "map":
                raise ValueError("truth frame is not map")
            q = msg.pose.orientation
            yaw = lio_eval.yaw_from_quaternion(q.x, q.y, q.z, q.w)
            base = experiment_eval.base_pose_from_lidar(
                msg.pose.position.x, msg.pose.position.y, yaw, *extrinsic_xy
            )
            truth.push(t, *base)
            if first is None:
                first = t
        elif topic == "/aft_mapped_to_init":
            msg = deserialize_message(payload, Odometry)
            t = experiment_eval.seconds(msg.header.stamp)
            q = msg.pose.pose.orientation
            odom.append(
                (
                    t,
                    msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    lio_eval.yaw_from_quaternion(q.x, q.y, q.z, q.w),
                )
            )
        elif topic == "/diesel/sentry/localization/state":
            msg = deserialize_message(payload, LocalizationState)
            if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
                if msg.pose_valid:
                    raise ValueError(
                        "valid localization pose has zero acquisition stamp"
                    )
                zero_stamp_states += 1  # startup status cannot enter timed metrics
                continue
            t = experiment_eval.seconds(msg.header.stamp)
            if msg.header.frame_id != "map":
                raise ValueError("localization state pose frame is not map")
            states.append((t, str(msg.state), bool(msg.pose_valid)))
            if msg.pose_valid:
                q = msg.pose.pose.orientation
                state_poses.append(
                    (
                        t,
                        msg.pose.pose.position.x,
                        msg.pose.pose.position.y,
                        lio_eval.yaw_from_quaternion(q.x, q.y, q.z, q.w),
                    )
                )
    if truth_bag:
        source_reader = rosbag2_py.SequentialReader()
        source_reader.open(
            rosbag2_py.StorageOptions(uri=str(truth_bag), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions("cdr", "cdr"),
        )
        while source_reader.has_next():
            topic, payload, _ = source_reader.read_next()
            if topic != "/sim/lidar_ground_truth":
                continue
            msg = deserialize_message(payload, PoseStamped)
            t = experiment_eval.seconds(msg.header.stamp)
            if msg.header.frame_id != "map":
                raise ValueError("truth frame is not map")
            q = msg.pose.orientation
            yaw = lio_eval.yaw_from_quaternion(q.x, q.y, q.z, q.w)
            truth.push(
                t,
                *experiment_eval.base_pose_from_lidar(
                    msg.pose.position.x, msg.pose.position.y, yaw, *extrinsic_xy
                ),
            )
            if first is None:
                first = t
    if first is None or len(truth) < 2:
        raise ValueError("insufficient independent Gazebo truth")
    details = {
        "truth_samples": len(truth),
        "truth_source": str(truth_bag or directory),
        "raw_capture_counts": {
            topic: {"source": source_counts[topic], "observed": recorded_counts[topic]}
            for topic in RAW_TOPICS
        },
        "odom_samples": len(odom),
        "state_samples": len(states),
        "zero_stamp_states_excluded": zero_stamp_states,
        "trajectory_error": "NOT_MEASURED",
        "state_timeline": "NOT_MEASURED",
        "laser_loss_drift": "NOT_MEASURED",
    }
    fault_path = fault_metadata or directory / "fault.json"
    fault = (
        json.loads(fault_path.read_text(encoding="utf-8"))
        if fault_path.exists()
        else None
    )
    start = fault["first_truth_stamp_s"] + fault["start_s"] if fault else None
    end = start + fault["duration_s"] if fault else None
    if odom:
        evaluator = lio_eval.DriftEvaluator()
        missing_alignment = 0
        for t, x, y, yaw in odom:
            sample = truth.at(t)
            if sample is None:
                missing_alignment += 1
                continue
            phase = "outage" if start is not None and start <= t < end else "observe"
            evaluator.add(phase, t, (x, y, yaw), sample)
        summary = evaluator.summary(phases=("observe", "outage"))
        if summary["samples"]:
            details["trajectory_error"] = summary
            details["unmatched_odom"] = missing_alignment
            if fault and fault["fault"] == "lidar-drop":
                outage = summary["phases"]["outage"]
                details["outage_odom_samples"] = outage["n"] if outage else 0
                # One point does not define drift over an interval. An odometry
                # pause is itself observable, but its within-gap drift is not.
                if outage and outage["n"] >= 2 and outage["span_s"] > 0:
                    details["laser_loss_drift"] = outage
    if state_poses:
        errors = []
        unmatched = 0
        for t, x, y, yaw in state_poses:
            sample = truth.at(t)
            if sample is None:
                unmatched += 1
                continue
            errors.append(
                {
                    "stamp": t,
                    "xy_m": math.hypot(x - sample[0], y - sample[1]),
                    "yaw_deg": math.degrees(abs(lio_eval.angle_diff(yaw, sample[2]))),
                }
            )
        if errors:
            details["localization_error"] = {
                "samples": len(errors),
                "unmatched": unmatched,
                "max_xy_m": max(row["xy_m"] for row in errors),
                "max_yaw_deg": max(row["yaw_deg"] for row in errors),
                "fault_window_max_xy_m": (
                    max(
                        (row["xy_m"] for row in errors if start <= row["stamp"] < end),
                        default=None,
                    )
                    if start is not None
                    else None
                ),
            }
        else:
            details["localization_error"] = "NOT_MEASURED"
    else:
        details["localization_error"] = "NOT_MEASURED"
    if states:
        if fault is not None:
            details["state_timeline"] = experiment_eval.state_timeline(
                states, start, end
            )
        else:
            details["state_timeline"] = {
                "events": experiment_eval.state_timeline(states, first, first)[
                    "events"
                ],
                "fault_metrics": "NOT_APPLICABLE",
            }
    return details


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "mode", choices=("record", "check", "play", "inject", "report", "compare")
    )
    parser.add_argument("bag", type=pathlib.Path)
    parser.add_argument(
        "--output", type=pathlib.Path, help="new fault bag; never overwrites input"
    )
    parser.add_argument(
        "--fault", choices=("imu-bias", "imu-noise", "lidar-drop", "lidar-occlusion")
    )
    parser.add_argument(
        "--start", type=float, default=5.0, help="seconds after first truth frame"
    )
    parser.add_argument(
        "--duration", type=float, default=2.0, help="fault window in sim seconds"
    )
    parser.add_argument("--value", type=float, help="gyro.z bias or noise sigma, rad/s")
    parser.add_argument("--seed", type=int, default=0, help="random noise seed")
    parser.add_argument(
        "--fault-metadata",
        type=pathlib.Path,
        help="fault.json from the injected input bag when reporting a replay-output bag",
    )
    args = parser.parse_args(argv)
    try:
        if args.mode == "compare":
            if args.output is None:
                raise ValueError("compare requires --output for a fresh result bag")
            result = compare(args.bag, args.output)
        elif args.mode == "inject":
            if args.output is None or args.fault is None:
                raise ValueError("inject requires --output and --fault")
            result = inject(
                args.bag,
                args.output,
                fault=args.fault,
                start=args.start,
                duration=args.duration,
                value=args.value,
                seed=args.seed,
            )
        elif args.mode == "record":
            repository = pathlib.Path(__file__).resolve().parents[3]
            result = record(args.bag, repository)
        elif args.mode == "check":
            result = check_bag(args.bag)
        elif args.mode == "report":
            result = report(args.bag, fault_metadata=args.fault_metadata)
        else:
            return play(args.bag)
        print(json.dumps(result, ensure_ascii=False, sort_keys=True))
        return 0
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        print(f"experiment=FAIL reason={error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
