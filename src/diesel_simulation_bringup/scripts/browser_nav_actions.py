"""Manage one browser preview or navigation goal on the ROS executor."""

import math
from uuid import uuid4

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose


def map_cell(grid, x, y):
    """Return the OccupancyGrid cell at a map point, or None outside the grid."""
    origin = grid["origin"]
    dx, dy = x - origin["x"], y - origin["y"]
    cos, sin = math.cos(origin["yaw"]), math.sin(origin["yaw"])
    col = math.floor((cos * dx + sin * dy) / grid["resolution"])
    row = math.floor((-sin * dx + cos * dy) / grid["resolution"])
    if 0 <= col < grid["width"] and 0 <= row < grid["height"]:
        return grid["cells"][row * grid["width"] + col]
    return None


def validated_target(grid, payload):
    """Validate finite XY coordinates, yaw in radians and a known free cell."""
    target = {key: payload.get(key) for key in ("x", "y", "yaw")}
    for key, value in target.items():
        if (
            type(value) not in (int, float)
            or abs(value) > 1e9
            or not math.isfinite(value)
        ):
            raise ValueError(f"{key} 必须是有限的地图坐标或弧度")
    cell = map_cell(grid, target["x"], target["y"])
    if cell is None:
        raise ValueError("目标在地图范围外")
    if cell != 0:
        raise ValueError("目标位于未知或占据栅格")
    return target


class NavigationTask:
    """Own the Action handles and serialize preview, confirmation and cancellation."""

    def __init__(self, planner, navigator, frame):
        self.planner = planner
        self.navigator = navigator
        self.frame = frame
        self.task = None
        self.phase = None
        self.handle = None
        self.cancel_future = None
        self.cancel_requested = False
        self.invalidated = False

    @property
    def busy(self):
        return self.phase is not None

    def _pose(self, stamp):
        target = self.task["target"]
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = stamp
        pose.pose.position.x = float(target["x"])
        pose.pose.position.y = float(target["y"])
        pose.pose.orientation.z = math.sin(target["yaw"] / 2)
        pose.pose.orientation.w = math.cos(target["yaw"] / 2)
        return pose

    def preview(self, target, revision, stamp):
        if self.busy:
            raise ValueError("请等待当前任务结束或先取消")
        if not self.planner.server_is_ready():
            raise ValueError("路径规划 Action 尚未就绪")
        self.task = {
            "id": uuid4().hex,
            "map_revision": revision,
            "target": target,
            "path": [],
            "distance_remaining": None,
        }
        self.invalidated = False
        goal = ComputePathToPose.Goal()
        goal.goal = self._pose(stamp)
        self._send(self.planner, goal, "preview", "previewing")
        return self.task["id"]

    def execute(self, task_id, revision, stamp):
        self._require_task(task_id)
        if self.task["state"] != "previewed" or self.task["map_revision"] != revision:
            raise ValueError("预览已经失效或执行过，请重新预览")
        if not self.navigator.server_is_ready():
            raise ValueError("导航 Action 尚未就绪")
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(stamp)
        self._send(self.navigator, goal, "navigate", "submitting")

    def _require_task(self, task_id):
        if self.task is None or self.task["id"] != task_id:
            raise ValueError("任务已变化，请刷新状态")

    def _send(self, client, goal, phase, state):
        self.phase = phase
        self.task.update(state=state, detail="等待 Nav2 接收目标")
        try:
            feedback = self._feedback if phase == "navigate" else None
            request = client.send_goal_async(goal, feedback_callback=feedback)
        except (RuntimeError, TypeError, ValueError) as error:
            self._finish("failed", str(error))
            return
        request.add_done_callback(self._goal_response)

    def _goal_response(self, request):
        error = request.exception()
        if error is not None:
            self._finish("failed", str(error))
            return
        self.handle = request.result()
        if not self.handle.accepted:
            self._finish("failed", "Nav2 拒绝目标")
            return
        if self.cancel_requested:
            self._send_cancel()
        else:
            state = "navigating" if self.phase == "navigate" else "previewing"
            self.task.update(state=state, detail="Nav2 已接收目标")
        try:
            self.handle.get_result_async().add_done_callback(self._result)
        except RuntimeError as error:
            self.task["detail"] = f"结果查询失败，可请求取消。{error}"

    def _feedback(self, response):
        if self.phase == "navigate" and self.handle is not None:
            if response.goal_id != self.handle.goal_id:
                return
            remaining = response.feedback.distance_remaining
            if math.isfinite(remaining):
                self.task["distance_remaining"] = remaining

    def _result(self, future):
        error = future.exception()
        if error is not None:
            self._finish("failed", str(error))
            return
        response = future.result()
        if response.status == GoalStatus.STATUS_CANCELED:
            self._finish("canceled", "Nav2 已结束取消的任务")
        elif response.status != GoalStatus.STATUS_SUCCEEDED:
            self._finish("failed", f"Nav2 任务失败，Action 状态 {response.status}")
        elif self.phase == "navigate":
            self._finish("succeeded", "Nav2 已到达目标")
        elif self.cancel_requested or self.invalidated:
            self._finish("canceled", "预览已失效，请重新选择目标")
        else:
            path = response.result.path
            points = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            if (
                not points
                or path.header.frame_id != self.frame
                or any(
                    not all(math.isfinite(value) for value in point) for point in points
                )
            ):
                self._finish("failed", "Nav2 未返回有效的地图坐标路径")
                return
            self.task["path"] = points
            self._finish("previewed", "路线已预览，等待确认")

    def cancel(self, task_id):
        self._require_task(task_id)
        if not self.busy:
            if self.task["state"] == "previewed":
                self._finish("canceled", "已清除预览")
            return
        if self.cancel_requested:
            return
        self.cancel_requested = True
        self.task.update(state="cancelling", detail="等待 Nav2 确认取消")
        if self.handle is not None:
            self._send_cancel()

    def _send_cancel(self):
        try:
            self.cancel_future = self.handle.cancel_goal_async()
            self.cancel_future.add_done_callback(self._cancel_response)
        except (RuntimeError, TypeError, ValueError) as error:
            self._cancel_failed(str(error))

    def _cancel_response(self, future):
        if self.cancel_future is not future:
            return
        self.cancel_future = None
        error = future.exception()
        if error is not None:
            self._cancel_failed(str(error))
            return
        accepted = bool(future.result().goals_canceling)
        if accepted:
            self.task["detail"] = "Nav2 已受理取消，等待任务结束"
        else:
            self._cancel_failed("Nav2 未受理取消，可重试")

    def _cancel_failed(self, detail):
        self.cancel_requested = False
        state = "navigating" if self.phase == "navigate" else "previewing"
        self.task.update(state=state, detail=detail)

    def invalidate(self):
        """Clear a preview or request cancellation when the scene changes."""
        if self.task is not None and not self.invalidated:
            self.invalidated = True
            self.cancel(self.task["id"])

    def _finish(self, state, detail):
        self.task.update(state=state, detail=detail, distance_remaining=None)
        self.phase = self.handle = self.cancel_future = None
        self.cancel_requested = False
