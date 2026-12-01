# Copyright 2026 ZQU-Foray
"""A15 independent-truth time/frame checks (no ROS imports).

The truth is Gazebo ECM's link world pose sampled at the Livox frame time,
not a point_lio or diesel_localization estimate. Never substitute receive time
for a zero or missing acquisition timestamp.
"""

import math
import os
import tempfile
import xml.etree.ElementTree as ET

# The launch process retains these directories until ros_gz_sim/create reads the SDF.
_EXPERIMENT_SDFS = []


def zero_noise_sdf(source):
    """Make a temporary zero-noise SDF; never rewrite the A2 default model."""
    tree = ET.parse(source)
    stddevs = tree.findall(".//sensor//noise/stddev")
    if not stddevs:
        raise ValueError("experiment_zero_noise: SDF has no sensor noise to disable")
    for value in stddevs:
        value.text = "0.0"
    temporary = tempfile.TemporaryDirectory(prefix="diesel-sim-zero-noise-")
    _EXPERIMENT_SDFS.append(temporary)
    target = os.path.join(temporary.name, "model.sdf")
    tree.write(target, encoding="utf-8", xml_declaration=True)
    return target


class ContractError(ValueError):
    """A measurement is unsuitable for time-aligned error evaluation."""


def seconds(stamp):
    """Convert a ROS-style stamp, rejecting zero, negative and invalid times."""
    sec = stamp.sec + stamp.nanosec * 1e-9
    if not math.isfinite(sec) or sec <= 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ContractError("missing or invalid acquisition timestamp")
    return sec


def validate_frame(lidar, cloud, truth, *, previous=None):
    """Require one sampled lidar frame, matching cloud and physics truth.

    CustomMsg.timebase is nanoseconds since Gazebo epoch, while offset_time is
    a synthetic per-point schedule; neither is evidence of physical deskew.
    """
    if lidar.header.frame_id != "front_mid360":
        raise ContractError("lidar frame must be front_mid360")
    if cloud.header.frame_id != lidar.header.frame_id:
        raise ContractError("cloud and CustomMsg frame mismatch")
    if truth.header.frame_id != "map":
        raise ContractError("physics truth must be in map/world frame")
    t = seconds(lidar.header.stamp)
    if seconds(cloud.header.stamp) != t or seconds(truth.header.stamp) != t:
        raise ContractError("frame and independent truth acquisition timestamps differ")
    if lidar.timebase != round(t * 1e9):
        raise ContractError("Livox timebase does not match frame timestamp")
    if lidar.point_num != len(lidar.points) or cloud.width != lidar.point_num:
        raise ContractError("two consumers did not receive the same point count")
    if lidar.point_num == 0:
        raise ContractError("empty point cloud")
    if previous is not None and t <= previous:
        raise ContractError("non-monotonic lidar acquisition timestamp")
    return t


def state_timeline(rows, fault_start, fault_end):
    """Summarize first invalid and recovery times, never infer unobserved events.

    rows are sorted (stamp, state, pose_valid). A recovery requires an observed
    false->true transition after a false sample; lack of recovery stays None.
    """
    invalid = next((t for t, _, valid in rows if t >= fault_start and not valid), None)
    recovered = (
        next((t for t, _, valid in rows if t > invalid and valid), None)
        if invalid is not None
        else None
    )
    events = []
    for t, state, valid in rows:
        if not events or (state, valid) != (
            events[-1]["state"],
            events[-1]["pose_valid"],
        ):
            events.append({"stamp": t, "state": state, "pose_valid": valid})
    return {
        "events": events,
        "first_invalid_s": invalid,
        "first_recovered_s": recovered,
        "invalid_latency_s": invalid - fault_start if invalid is not None else None,
        "recovery_after_fault_end_s": (
            recovered - fault_end if recovered is not None else None
        ),
    }


def base_pose_from_lidar(x, y, yaw, offset_x, offset_y):
    """Invert the profile base_footprint->front_mid360 fixed transform in 2D.

    Offsets must come from config/robots/<robot>.yaml, never a fitted estimator
    alignment or an implicit hard-coded sensor location.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    return x - c * offset_x + s * offset_y, y - s * offset_x - c * offset_y, yaw


def drain_aligned_odometry(pending, truth_track):
    """Pair queued odometry with truth only after the following truth frame arrives.

    A lidar truth frame is produced at 10 Hz, while odometry can reach the
    subscriber before the next frame. Immediate interpolation would discard
    nearly every sample; this queue never extrapolates into unmeasured time.
    Each pending record is (phase, stamp, pose, latency).
    """
    aligned = []
    skipped = 0
    while pending:
        phase, stamp, pose, latency = pending[0]
        if truth_track.start_stamp is None:
            break
        if stamp <= truth_track.start_stamp:
            # Acquisition predates the first usable truth frame: never extrapolate.
            pending.popleft()
            skipped += 1
            continue
        truth = truth_track.at(stamp)
        if truth is None:
            break
        pending.popleft()
        aligned.append((phase, stamp, pose, truth, latency))
    return aligned, skipped


def stamped_base_truth(truth, lidar_pose, *, previous=None):
    """Convert acquisition-stamped Gazebo lidar world pose to planar base truth.

    Reject missing timestamps, frames, invalid poses and unsupported tilted
    extrinsics rather than substituting the subscriber's receive-time /clock.
    The returned sample is (stamp, x, y, yaw) in map/base_footprint.
    """
    if truth.header.frame_id != "map":
        raise ContractError("physics truth must be in map/world frame")
    stamp = seconds(truth.header.stamp)
    if previous is not None and stamp <= previous:
        raise ContractError("non-monotonic physics truth timestamp")
    if len(lidar_pose) != 6 or any(not math.isfinite(v) for v in lidar_pose):
        raise ContractError("invalid lidar extrinsic")
    offset_x, offset_y, _, roll, pitch, offset_yaw = lidar_pose
    if roll != 0 or pitch != 0:
        raise ContractError("planar base truth requires level lidar extrinsic")
    position = truth.pose.position
    rotation = truth.pose.orientation
    components = (
        position.x,
        position.y,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
    )
    if any(not math.isfinite(v) for v in components):
        raise ContractError("non-finite physics truth pose")
    norm = sum(v * v for v in components[2:])
    # 1e-3 tolerates float32 transport rounding, not uninitialized rotations.
    if abs(norm - 1.0) > 1e-3:
        raise ContractError("invalid physics truth orientation")
    yaw_lidar = math.atan2(
        2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )
    yaw_base = math.atan2(
        math.sin(yaw_lidar - offset_yaw), math.cos(yaw_lidar - offset_yaw)
    )
    x, y, yaw = base_pose_from_lidar(
        position.x, position.y, yaw_base, offset_x, offset_y
    )
    return stamp, x, y, yaw
