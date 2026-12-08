"""通过 Humble ROS 接口验证 A14 的 TF 就绪判断和地图重放。"""

import importlib
import importlib.util
import io
import os
import signal
import sys
import tempfile
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as Stamp
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock

WEB = Path(__file__).resolve().parents[1]
# 为 CI 共享执行器上的 DDS 发现预留时间，轮询时按条件提前结束等待。
DISCOVERY_TIMEOUT_S = 5.0


def clock_at(seconds):
    """为指定秒数构造一条仿真时钟消息。"""
    message = Clock()
    message.clock.sec = seconds
    return message


class BrowserNavigationTest(unittest.TestCase):
    """核对 TF 更新和仿真时钟回拨后的观测状态。"""

    def setUp(self):
        # 每个测试进程使用独立命名空间，测试端口由操作系统分配。
        self.namespace = f"/test_browser_nav_{os.getpid()}"
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        profile_dir = str(Path(directory.name) / "profiles")
        accept_script = Path(directory.name) / "accept-test.py"
        accept_script.touch()
        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                "port:=0",
                "-p",
                f"robot_namespace:={self.namespace}",
                "-p",
                f"profile_share:={profile_dir}",
                "-p",
                f"accept_executable:={accept_script}",
                "-r",
                f"/map:={self.namespace}/isolated_map",
            ]
        )
        self.addCleanup(rclpy.try_shutdown)
        module = importlib.import_module("diesel_simulation_web.browser_nav")
        field = SimpleNamespace(
            goal=(2.0, 7.4, 0.0), tunnel_rect=(1.0, 2.0, 3.0, 4.0), web_scene=None
        )
        robot = SimpleNamespace(
            base_frame="base_footprint", lidar=SimpleNamespace(pose=(0.0,) * 6)
        )
        with (
            patch.object(
                module.profile, "load_field_named", return_value=field
            ) as load_field,
            patch.object(
                module.profile, "load_robot_named", return_value=robot
            ) as load_robot,
        ):
            self.observer = module.BrowserNavigation(WEB / "web")
        self.addCleanup(self.observer.destroy_node)
        self.addCleanup(self.observer.server.server_close)
        load_field.assert_called_once_with(profile_dir, "")
        load_robot.assert_called_once_with(profile_dir, "")
        self.assertEqual(
            self.observer.acceptance.argv[:2], [sys.executable, str(accept_script)]
        )

    def spin_until(self, condition):
        """执行观测节点的回调，直到 DDS 条件满足。"""
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(self.observer, timeout_sec=0.1)
        self.assertTrue(condition())

    def add_transform(self, parent, child, seconds):
        """向观测节点的缓冲区插入一条动态 TF 样本。"""
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.header.stamp.sec = seconds
        transform.transform.rotation.w = 1.0
        self.observer.tf_buffer.set_transform(transform, "test")

    def test_tf_samples_need_common_time(self):
        self.observer.clock_seconds = 11
        self.add_transform("map", "odom", 10)
        self.add_transform("odom", "base_footprint", 11)
        status = self.observer._tf_status(clock_ready=True)
        self.assertEqual(status["level"], "waiting")
        self.assertIn("同一时刻", status["detail"])

        self.add_transform("map", "odom", 11)
        self.assertEqual(self.observer._tf_status(clock_ready=True)["level"], "ready")

    def test_clock_rewind_discards_grid_and_replays_durable_sample(self):
        map_service = self.observer.probes["map_server"].client.srv_name
        self.assertEqual(map_service, "/map_server/get_state")
        topic = f"{self.namespace}/isolated_map"
        self.assertEqual(self.observer.map_subscription.topic_name, topic)
        node = Node("test_map_source", use_global_arguments=False)
        self.addCleanup(node.destroy_node)
        publisher = node.create_publisher(
            OccupancyGrid,
            topic,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.width = grid.info.height = 1
        grid.info.resolution = 1.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0]
        publisher.publish(grid)
        self.spin_until(lambda: self.observer.grid is not None)
        original_revision = self.observer.grid_revision

        self.observer._on_clock(clock_at(90))
        self.observer._on_clock(clock_at(0))
        self.assertIsNone(self.observer.grid_json)
        self.assertIsNone(self.observer.grid_revision)
        self.assertEqual(self.observer.grid_status["level"], "waiting")
        self.spin_until(lambda: self.observer.grid is not None)
        self.assertNotEqual(self.observer.grid_revision, original_revision)
        self.assertEqual(self.observer.grid_status["level"], "ready")

        node.destroy_publisher(publisher)
        self.spin_until(lambda: self.observer.count_publishers(topic) == 0)
        self.observer._on_clock(clock_at(90))
        self.observer._on_clock(clock_at(0))
        self.assertIsNone(self.observer.grid)
        self.assertEqual(self.observer.grid_status["level"], "waiting")

    def test_clock_rewind_interrupts_browser_acceptance(self):
        self.observer.acceptance = Mock()
        self.observer._on_clock(clock_at(90))
        self.observer.acceptance.request_stop.assert_not_called()
        self.observer._on_clock(clock_at(0))
        self.observer.acceptance.request_stop.assert_called_once()

    def test_map_replacement_interrupts_only_the_driving_check(self):
        acceptance = self.observer.acceptance = Mock(busy=True)
        acceptance.run = {"check": "a3"}
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.width = grid.info.height = 1
        grid.info.resolution = 1.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0]
        self.observer._on_map(grid)
        self.observer._on_map(grid)
        acceptance.request_stop.assert_not_called()
        grid.data = [100]
        self.observer._on_map(grid)
        acceptance.request_stop.assert_called_once()
        acceptance.request_stop.reset_mock()
        acceptance.run = {"check": "ready"}
        grid.data = [0]
        self.observer._on_map(grid)
        acceptance.request_stop.assert_not_called()

    def test_driving_acceptance_invalidates_an_unexecuted_preview(self):
        self.observer.navigation = Mock(busy=False)
        self.observer.acceptance = Mock()
        self.observer.control_ready = True
        reply = self.observer._command("/api/test/start", {"check": "a3"})
        self.assertEqual(reply, {"ok": True})
        self.observer.acceptance.start.assert_called_once_with("a3")
        self.observer.navigation.invalidate.assert_called_once()


class BrowserAcceptanceTest(unittest.TestCase):
    def test_scene_change_interrupts_a3_and_reports_the_child_exit(self):
        module = importlib.import_module("diesel_simulation_web.browser_nav_tests")
        acceptance = module.AcceptanceRun("accept.py", "/diesel/sentry", "", "")
        child = acceptance.process = Mock()
        child.poll.return_value = None
        acceptance.run = {"check": "a3", "state": "running", "exit_code": None}
        acceptance.output = io.BytesIO(b"a3 result=CANCELED verdict=FAIL\n")

        acceptance.request_stop("导航地图发生变化")
        acceptance.request_stop("仿真时钟回拨")
        child.send_signal.assert_called_once_with(signal.SIGUSR1)
        child.wait.assert_not_called()
        self.assertTrue(acceptance.busy)

        child.poll.return_value = 1
        acceptance.update()
        self.assertEqual(
            (acceptance.run["state"], acceptance.run["exit_code"]), ("failed", 1)
        )
        self.assertIn("导航地图发生变化\na3 result=CANCELED", acceptance.run["output"])
        self.assertFalse(acceptance.busy)

    def test_acceptance_uses_configured_executable_and_returns_its_exit_code(self):
        module = importlib.import_module("diesel_simulation_web.browser_nav_tests")
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "verify.py"
            script.write_text(
                "import sys\nprint(' '.join(sys.argv[1:]))\nsys.exit(7)\n",
                encoding="utf-8",
            )
            acceptance = module.AcceptanceRun(str(script), "/test", "arena", "robot")
            acceptance.start("ready")
            self.addCleanup(acceptance.stop)
            acceptance.process.wait(timeout=3)
            acceptance.update()
            self.assertEqual(acceptance.run["exit_code"], 7)
            self.assertEqual(acceptance.run["state"], "failed")
            self.assertEqual(
                acceptance.run["output"],
                "--namespace /test --field arena --robot robot ready",
            )


class NavigationTaskTest(unittest.TestCase):
    def setUp(self):
        module = importlib.import_module("diesel_simulation_web.browser_nav_actions")
        self.planner = Mock()
        self.navigator = Mock()
        self.task = module.NavigationTask(self.planner, self.navigator, "map")
        self.target = {"x": 0.5, "y": 0.5, "yaw": 0.0}

    def action(self, client):
        sent, finished, canceled = Future(), Future(), Future()
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = finished
        handle.cancel_goal_async.return_value = canceled
        client.send_goal_async.return_value = sent
        return sent, finished, canceled, handle

    def preview(self):
        sent, finished, _, handle = self.action(self.planner)
        task_id = self.task.preview(self.target, "map-1", Stamp(sec=2))
        sent.set_result(handle)
        path = NavPath(poses=[PoseStamped()])
        path.header.frame_id = "map"
        finished.set_result(
            SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED,
                result=SimpleNamespace(path=path),
            )
        )
        self.assertEqual(self.task.task["state"], "previewed")
        return task_id

    def test_preview_does_not_execute_and_stale_revision_is_rejected(self):
        task_id = self.preview()
        self.navigator.send_goal_async.assert_not_called()
        with self.assertRaisesRegex(ValueError, "预览已经失效"):
            self.task.execute(task_id, "map-2", Stamp(sec=3))
        self.navigator.send_goal_async.assert_not_called()

    def test_cancel_during_goal_submission_waits_for_actual_result(self):
        task_id = self.preview()
        sent, finished, canceled, handle = self.action(self.navigator)
        self.task.execute(task_id, "map-1", Stamp(sec=3))
        self.task.cancel(task_id)
        self.assertTrue(self.task.busy)
        sent.set_result(handle)
        self.task.task["distance_remaining"] = 0.3
        handle.cancel_goal_async.assert_called_once()
        canceled.set_result(SimpleNamespace(goals_canceling=[object()]))
        self.assertEqual(self.task.task["state"], "cancelling")
        finished.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        self.assertFalse(self.task.busy)
        self.assertEqual(self.task.task["state"], "canceled")
        self.assertIsNone(self.task.task["distance_remaining"])

    def test_target_validation_uses_rotated_grid_and_rejects_occupied_cells(self):
        validated_target = importlib.import_module(
            "diesel_simulation_web.browser_nav_actions"
        ).validated_target
        grid = {
            "origin": {"x": 2.0, "y": 3.0, "yaw": 1.5707963267948966},
            "resolution": 1.0,
            "width": 2,
            "height": 1,
            "cells": [0, 100],
        }
        target = {"x": 1.5, "y": 3.5, "yaw": 0.0}
        self.assertEqual(validated_target(grid, target), target)
        with self.assertRaisesRegex(ValueError, "占据"):
            validated_target(grid, dict(target, y=4.5))
        with self.assertRaisesRegex(ValueError, "有限"):
            validated_target(grid, dict(target, x=float("nan")))


if __name__ == "__main__":
    if importlib.util.find_spec("diesel_localization_ros") is None:
        print("跳过：缺少 diesel_localization_ros")
        sys.exit(77)
    unittest.main()
