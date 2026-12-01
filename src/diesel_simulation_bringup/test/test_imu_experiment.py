# Copyright 2026 ZQU-Foray
"""Exercise A15 bag contract and conflicting-live-publisher failure."""

import ast
import importlib.util
import pathlib
import random
import sys
import types
from types import SimpleNamespace

import pytest
import yaml

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "scripts/imu_experiment.py"
spec = importlib.util.spec_from_file_location("imu_experiment", SCRIPT)
experiment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(experiment)


def make_bag(directory, topics):
    directory.mkdir()
    data = {
        "rosbag2_bagfile_information": {
            "topics_with_message_count": [
                {
                    "topic_metadata": {
                        "name": name,
                        "type": experiment.RAW_TYPES[name],
                        "serialization_format": "cdr",
                        "offered_qos_profiles": "- reliability: 2",
                    },
                    "message_count": count,
                }
                for name, count in topics.items()
            ]
        }
    }
    (directory / "metadata.yaml").write_text(yaml.safe_dump(data), encoding="utf-8")


def test_check_bag_requires_all_raw_topics(tmp_path):
    bag = tmp_path / "valid"
    make_bag(bag, dict.fromkeys(experiment.RAW_TOPICS, 4))
    assert experiment.check_bag(bag)["/sim/lidar_ground_truth"] == 4
    assert "/aft_mapped_to_init" not in experiment.RAW_TOPICS
    assert "/diesel/sentry/localization/state" not in experiment.RAW_TOPICS


@pytest.mark.parametrize("missing", experiment.RAW_TOPICS)
def test_check_bag_rejects_missing_or_empty_stream(tmp_path, missing):
    bag = tmp_path / "missing"
    topics = dict.fromkeys(experiment.RAW_TOPICS, 3)
    topics[missing] = 0
    make_bag(bag, topics)
    with pytest.raises(ValueError, match=missing):
        experiment.check_bag(bag)


@pytest.mark.parametrize("fault", ["type", "qos", "serialization"])
def test_check_bag_rejects_incompatible_contract(tmp_path, fault):
    bag = tmp_path / "incompatible"
    make_bag(bag, dict.fromkeys(experiment.RAW_TOPICS, 3))
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    row = metadata["rosbag2_bagfile_information"]["topics_with_message_count"][0]
    key = {
        "type": "type",
        "qos": "offered_qos_profiles",
        "serialization": "serialization_format",
    }[fault]
    row["topic_metadata"][key] = "" if fault == "qos" else "invalid"
    (bag / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    with pytest.raises(ValueError):
        experiment.check_bag(bag)


def test_refuse_live_publisher_during_replay():
    class Graph:
        def get_publishers_info_by_topic(self, topic):
            return [SimpleNamespace()] if topic == "/clock" else []

    with pytest.raises(ValueError, match="/clock"):
        experiment.check_single_source(Graph(), experiment.RAW_TOPICS)


def test_replay_mode_excludes_simulation_include():
    launch = SCRIPT.parents[1] / "launch/localization_sim.launch.py"
    source = launch.read_text(encoding="utf-8")
    syntax = ast.parse(source)
    assert "replay_only" in source
    assert "([] if replay_only else [sim_include])" in source
    assert any(
        isinstance(node, ast.FunctionDef) and node.name == "_assemble"
        for node in syntax.body
    )


def test_imu_bias_and_noise_only_modify_gyro_z_deterministically():
    def imu():
        return SimpleNamespace(
            header=SimpleNamespace(frame_id="front_mid360"),
            linear_acceleration=SimpleNamespace(x=1.0),
            angular_velocity=SimpleNamespace(z=0.5),
        )

    bias = experiment.apply_imu_fault(imu(), "imu-bias", 0.1, random.Random(1))
    assert bias.angular_velocity.z == 0.6
    assert bias.linear_acceleration.x == 1.0
    first = experiment.apply_imu_fault(imu(), "imu-noise", 0.1, random.Random(1))
    second = experiment.apply_imu_fault(imu(), "imu-noise", 0.1, random.Random(1))
    assert first.angular_velocity.z == second.angular_velocity.z
    assert first.header.frame_id == "front_mid360"


def test_compare_refuses_existing_result_without_running_any_process(tmp_path):
    result = tmp_path / "already"
    result.mkdir()
    with pytest.raises(ValueError, match="refusing to overwrite"):
        experiment.compare(tmp_path / "source", result)


def test_fault_window_and_spatial_mask_preserve_time_and_order():
    message = SimpleNamespace(
        points=[
            SimpleNamespace(x=-1.0),
            SimpleNamespace(x=1.0),
            SimpleNamespace(x=0.0),
        ],
        point_num=3,
    )
    assert experiment.in_window(15.0, 10.0, 5.0, 2.0)
    assert not experiment.in_window(17.0, 10.0, 5.0, 2.0)
    assert not experiment.in_window(14.99, 10.0, 5.0, 2.0)
    experiment.mask_lidar(message)
    assert message.point_num == 2
    assert [point.x for point in message.points] == [-1.0, 0.0]


def test_trajectory_is_clock_based_stop_move_stop():
    assert experiment.TRAJECTORY[0][2] == 0
    assert experiment.TRAJECTORY[1][2] > 0
    assert experiment.TRAJECTORY[-1][2] == 0
    assert all(duration > 0 for _, duration, _ in experiment.TRAJECTORY)


@pytest.mark.parametrize("separate_truth", [False, True])
def test_report_uses_profile_extrinsic_with_recorded_or_source_truth(
    tmp_path, monkeypatch, separate_truth
):
    """Exercise the full report reader path without requiring a ROS installation."""
    sys_path = SCRIPT.parents[2] / "diesel_sim_tools"
    monkeypatch.syspath_prepend(str(sys_path))
    from diesel_sim_tools import profile

    monkeypatch.setattr(
        profile,
        "load_robot_named",
        lambda *_: SimpleNamespace(lidar=SimpleNamespace(pose=(1.0, 0.0, 0, 0, 0, 0))),
    )

    def module(name, **members):
        value = types.ModuleType(name)
        value.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, value)
        return value

    def stamp(sec):
        return SimpleNamespace(sec=sec, nanosec=0)

    def truth(sec):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=stamp(sec), frame_id="map"),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=float(sec + 1), y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )

    def state():
        return SimpleNamespace(
            header=SimpleNamespace(stamp=stamp(2), frame_id="map"),
            state="TRACKING",
            pose_valid=True,
            pose=SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=2.0, y=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            ),
        )

    result_bag = tmp_path / "result"
    source_bag = tmp_path / "source"
    make_bag(result_bag, dict.fromkeys(experiment.RAW_TOPICS, 3))
    make_bag(source_bag, dict.fromkeys(experiment.RAW_TOPICS, 3))
    truth_records = [("/sim/lidar_ground_truth", truth(sec), 0) for sec in (1, 2, 3)]
    records = {
        str(result_bag): (
            ([] if separate_truth else truth_records)
            + [("/diesel/sentry/localization/state", state(), 0)]
        ),
        str(source_bag): truth_records,
    }

    class Reader:
        def open(self, storage, _converter):
            self.messages = iter(records[storage.uri])
            self.next_message = next(self.messages, None)

        def has_next(self):
            return self.next_message is not None

        def read_next(self):
            message = self.next_message
            self.next_message = next(self.messages, None)
            return message

    module(
        "rosbag2_py",
        SequentialReader=Reader,
        StorageOptions=lambda **kwargs: SimpleNamespace(**kwargs),
        ConverterOptions=lambda *_: None,
    )
    module("ament_index_python")
    module(
        "ament_index_python.packages",
        get_package_share_directory=lambda _: str(tmp_path),
    )
    module("diesel_localization_ros")
    module(
        "diesel_localization_ros.msg",
        LocalizationState=type("LocalizationState", (), {}),
    )
    module("geometry_msgs")
    module("geometry_msgs.msg", PoseStamped=type("PoseStamped", (), {}))
    module("nav_msgs")
    module("nav_msgs.msg", Odometry=type("Odometry", (), {}))
    module("rclpy")
    module("rclpy.serialization", deserialize_message=lambda payload, _: payload)

    report = experiment.report(
        result_bag, truth_bag=source_bag if separate_truth else None
    )
    assert report["truth_samples"] == 3
    assert report["localization_error"]["samples"] == 1
    assert report["localization_error"]["max_xy_m"] == 0.0
