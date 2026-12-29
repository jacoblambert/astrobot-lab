"""
Nav2's action names on the core navigation (temporary, simulation tooling).

The 0.1 exploration manager sends nav2_msgs NavigateToPose goals and ComputePathToPose
prechecks. With nav:=core there is no Nav2: this node translates both to the core planner node
(astrobot_planning): NavigateToPose to its NavigateTo action, which plans, follows and plans
again by itself, and ComputePathToPose to its ComputePath service. No navigation logic lives
here; the node goes when the mission layer speaks the core interfaces (roadmap M7).
"""

import math
import time

from astrobot_interfaces.action import NavigateTo
from astrobot_interfaces.msg import KeyframeCorrection
from astrobot_interfaces.srv import ComputePath
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

CODES = {0: 'reached', 1: 'no_path', 2: 'gave_up', 3: 'canceled', 4: 'replaced', 5: 'no_pose',
         6: 'invalid'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Return the planar pose a * b, each (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class CoreNavBridge(Node):

    def __init__(self):
        super().__init__('core_nav_bridge')
        group = ReentrantCallbackGroup()
        self.odom_pose = None
        self.map_from_odom = (0.0, 0.0, 0.0)
        self.create_subscription(Odometry, 'lio/odom', self.on_odom, 10, callback_group=group)
        self.create_subscription(
            KeyframeCorrection, 'lio/keyframe_correction', self.on_correction,
            QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE), callback_group=group)
        self.planner = self.create_client(ComputePath, 'compute_path', callback_group=group)
        self.core = ActionClient(self, NavigateTo, 'navigate_to', callback_group=group)
        self.navigate = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self.execute_navigate,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT, callback_group=group)
        self.compute = ActionServer(
            self, ComputePathToPose, 'compute_path_to_pose', self.execute_compute,
            callback_group=group)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom_pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_correction(self, msg):
        p = msg.map_from_odom
        self.map_from_odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def pose_in_map(self):
        if self.odom_pose is None:
            return None
        x, y, yaw = compose(self.map_from_odom, self.odom_pose)
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
        return pose

    def wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end and rclpy.ok():
            time.sleep(0.01)
        return future.result() if future.done() else None

    def execute_compute(self, handle):
        goal = handle.request
        start = goal.start if goal.use_start else self.pose_in_map()
        result = ComputePathToPose.Result()
        response = None
        if start is not None and self.planner.service_is_ready():
            request = ComputePath.Request()
            request.start = start
            request.goal = goal.goal
            response = self.wait(self.planner.call_async(request), 5.0)
        if response is None or response.code != ComputePath.Response.OK:
            handle.abort()
            return result
        result.path = response.path
        handle.succeed()
        return result

    def execute_navigate(self, handle):
        """Pass the goal to the core navigator and its outcome back."""
        result = NavigateToPose.Result()
        goal = NavigateTo.Goal()
        goal.goal = handle.request.pose
        goal.goal.header.frame_id = 'map'
        sent = self.wait(self.core.send_goal_async(goal), 5.0)
        if sent is None or not sent.accepted:
            self.get_logger().warning('the core navigator did not take the goal')
            handle.abort()
            return result
        outcome = sent.get_result_async()
        cancelled = False
        while rclpy.ok() and not outcome.done():
            if handle.is_cancel_requested and not cancelled:
                sent.cancel_goal_async()
                cancelled = True
            time.sleep(0.05)
        code = outcome.result().result.code if outcome.done() else NavigateTo.Result.CANCELED
        if code == NavigateTo.Result.REACHED:
            handle.succeed()
        elif handle.is_cancel_requested:
            handle.canceled()
        else:
            self.get_logger().warning(f'navigation ended: {CODES.get(code, code)}')
            handle.abort()
        return result


def main():
    rclpy.init()
    node = CoreNavBridge()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
