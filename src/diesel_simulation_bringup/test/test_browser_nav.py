"""通过 Humble ROS 接口验证 A14 的 TF 就绪判断和地图重放。"""

import importlib
import importlib.util
import os
import sys
import time
import unittest
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock

BRINGUP = Path(__file__).resolve().parents[1]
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
        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                "port:=0",
                "-p",
                f"robot_namespace:={self.namespace}",
                "-r",
                f"/map:={self.namespace}/isolated_map",
            ]
        )
        self.addCleanup(rclpy.try_shutdown)
        self.observer = importlib.import_module("browser_nav").BrowserNavigation(
            BRINGUP / "web"
        )
        self.addCleanup(self.observer.destroy_node)
        self.addCleanup(self.observer.server.server_close)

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


if __name__ == "__main__":
    if importlib.util.find_spec("diesel_localization_ros") is None:
        print("跳过：缺少 diesel_localization_ros")
        sys.exit(77)
    sys.path.insert(0, str(BRINGUP / "scripts"))
    unittest.main()
