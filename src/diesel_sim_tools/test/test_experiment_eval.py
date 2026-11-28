# Copyright 2026 ZQU-Foray
"""A15 rejects false truth, invalid clock and mismatched sensor pairs."""

import math
import pathlib
import sys
import xml.etree.ElementTree as ET
from collections import deque
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from diesel_sim_tools import experiment_eval, lio_eval


def packet(ns=1_000_000_000):
    stamp = NS(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)
    lidar = NS(
        header=NS(frame_id="front_mid360", stamp=stamp),
        timebase=ns,
        points=[object()],
        point_num=1,
    )
    cloud = NS(header=NS(frame_id="front_mid360", stamp=stamp), width=1)
    truth = NS(header=NS(frame_id="map", stamp=stamp))
    return lidar, cloud, truth


def test_matching_physics_truth_and_two_consumers():
    assert experiment_eval.validate_frame(*packet()) == 1.0
    assert experiment_eval.validate_frame(*packet(1_100_000_000), previous=1.0) == 1.1


@pytest.mark.parametrize(
    "broken", ["zero", "truth", "frame", "cloud", "count", "order"]
)
def test_reject_untrustworthy_alignment(broken):
    lidar, cloud, truth = packet()
    previous = None
    if broken == "zero":
        truth.header = NS(frame_id="map", stamp=NS(sec=0, nanosec=0))
    elif broken == "truth":
        truth.header = NS(frame_id="map", stamp=NS(sec=2, nanosec=0))
    elif broken == "frame":
        truth.header = NS(frame_id="camera_init", stamp=truth.header.stamp)
    elif broken == "cloud":
        cloud.header = NS(frame_id="body", stamp=cloud.header.stamp)
    elif broken == "count":
        cloud.width = 0
    else:
        previous = 1.0
    with pytest.raises(experiment_eval.ContractError):
        experiment_eval.validate_frame(lidar, cloud, truth, previous=previous)


def test_state_recovery_requires_observed_invalid_to_valid_transition():
    rows = [(6.0, "OK", True), (7.0, "LOST", False), (9.0, "DEGRADED", False)]
    result = experiment_eval.state_timeline(rows, fault_start=5.0, fault_end=8.0)
    assert result["first_invalid_s"] == 7.0
    assert result["first_recovered_s"] is None
    rows.append((10.0, "OK", True))
    assert (
        experiment_eval.state_timeline(rows, 5.0, 8.0)["recovery_after_fault_end_s"]
        == 2.0
    )


def test_profile_extrinsic_not_fitted_to_estimator():
    x, y, yaw = experiment_eval.base_pose_from_lidar(2.08, 3.0, 0.0, 0.08, 0.0)
    assert (x, y, yaw) == (2.0, 3.0, 0.0)


def stamped_truth(ns=1_000_000_000, x=2.08, y=3.0, yaw=0.0):
    return NS(
        header=NS(
            frame_id="map",
            stamp=NS(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000),
        ),
        pose=NS(
            position=NS(x=x, y=y),
            orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
        ),
    )


def test_stamped_base_truth_uses_profile_extrinsic_and_acquisition_time():
    sample = experiment_eval.stamped_base_truth(
        stamped_truth(x=2.0, y=3.08, yaw=math.pi / 2),
        (0.08, 0.0, 0.27962, 0.0, 0.0, 0.0),
    )
    assert sample == pytest.approx((1.0, 2.0, 3.0, math.pi / 2))
    rotated = experiment_eval.stamped_base_truth(
        stamped_truth(yaw=math.pi / 2),
        (0.08, 0.0, 0.27962, 0.0, 0.0, math.pi / 2),
    )
    assert rotated == pytest.approx((1.0, 2.0, 3.0, 0.0))


@pytest.mark.parametrize(
    "broken", ["zero", "frame", "order", "nan", "quaternion", "tilt"]
)
def test_stamped_base_truth_rejects_invalid_measurements(broken):
    truth = stamped_truth()
    pose = (0.08, 0.0, 0.27962, 0.0, 0.0, 0.0)
    previous = None
    if broken == "zero":
        truth.header.stamp = NS(sec=0, nanosec=0)
    elif broken == "frame":
        truth.header.frame_id = "camera_init"
    elif broken == "order":
        previous = 1.0
    elif broken == "nan":
        truth.pose.position.x = float("nan")
    elif broken == "quaternion":
        truth.pose.orientation.w = 0.0
    else:
        pose = (0.08, 0.0, 0.27962, 0.1, 0.0, 0.0)
    with pytest.raises(experiment_eval.ContractError):
        experiment_eval.stamped_base_truth(truth, pose, previous=previous)


def test_delayed_truth_pairs_original_odom_stamp_and_phase_without_extrapolation():
    track = lio_eval.TruthTrack()
    pending = deque(
        [
            ("settle", 0.9, (0.0, 0.0, 0.0), 0.01),
            ("move", 1.05, (1.05, 0.0, 0.0), 0.02),
            ("stop", 1.15, (1.15, 0.0, 0.0), 0.03),
        ]
    )
    assert experiment_eval.drain_aligned_odometry(pending, track) == ([], 0)
    track.push(1.0, 1.0, 0.0, 0.0)
    pairs, skipped = experiment_eval.drain_aligned_odometry(pending, track)
    assert pairs == [] and skipped == 1 and len(pending) == 2
    track.push(1.1, 1.1, 0.0, 0.0)
    pairs, skipped = experiment_eval.drain_aligned_odometry(pending, track)
    assert skipped == 0 and len(pairs) == 1
    assert pairs[0][0] == "move" and pairs[0][1] == 1.05
    assert pairs[0][2] == (1.05, 0.0, 0.0) and pairs[0][4] == 0.02
    assert pairs[0][3] == pytest.approx((1.05, 0.0, 0.0))
    assert pending[0][0] == "stop"
    track.push(1.2, 1.2, 0.0, 0.0)
    pairs, skipped = experiment_eval.drain_aligned_odometry(pending, track)
    assert skipped == 0 and pairs[0][0] == "stop" and not pending


def test_zero_noise_is_separate_from_unchanged_default_sdf():
    root = pathlib.Path(__file__).resolve().parents[2] / "diesel_simulation_bringup"
    source = root / "models/diesel_sim_robot/model.sdf"
    old = [
        float(node.text) for node in ET.parse(source).findall(".//sensor//noise/stddev")
    ]
    assert old and any(level > 0 for level in old)
    output = experiment_eval.zero_noise_sdf(str(source))
    new = [
        float(node.text) for node in ET.parse(output).findall(".//sensor//noise/stddev")
    ]
    assert len(new) == len(old) and all(level == 0 for level in new)
    assert [
        float(node.text) for node in ET.parse(source).findall(".//sensor//noise/stddev")
    ] == old
    experiment_eval._EXPERIMENT_SDFS.clear()
