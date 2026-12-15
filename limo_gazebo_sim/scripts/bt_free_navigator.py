#!/usr/bin/env python3
"""
Lightweight Nav2 NavigateToPose action server that chains Nav2's real
/compute_path_to_pose (NavfnPlanner) and /follow_path (DWBLocalPlanner).

Used in Gazebo simulation on Apple Silicon (Rosetta 2) to avoid BehaviorTree.CPP
coroutine segfaults in ros-foxy-nav2-bt-navigator while keeping the exact same
/navigate_to_pose action interface as the real LIMO PRO.
"""

import threading

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class BtFreeNavigator(Node):
    def __init__(self):
        super().__init__('bt_free_navigator')
        self._cb_group = ReentrantCallbackGroup()

        self._planner_client = ActionClient(
            self, ComputePathToPose, '/compute_path_to_pose',
            callback_group=self._cb_group,
        )
        self._controller_client = ActionClient(
            self, FollowPath, '/follow_path',
            callback_group=self._cb_group,
        )
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            '/navigate_to_pose',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.get_logger().info('BT-free Nav2 /navigate_to_pose server ready.')

    def _goal_callback(self, _goal_request):
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _wait_future(self, future, timeout_sec=60.0):
        event = threading.Event()
        future.add_done_callback(lambda _f: event.set())
        return event.wait(timeout=timeout_sec)

    def _execute_callback(self, goal_handle):
        target_pose = goal_handle.request.pose
        self.get_logger().info(
            f'Navigating to ({target_pose.pose.position.x:.2f}, '
            f'{target_pose.pose.position.y:.2f})...'
        )
        result = NavigateToPose.Result()

        if not self._planner_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/compute_path_to_pose not available')
            goal_handle.abort()
            return result

        if not self._controller_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/follow_path not available')
            goal_handle.abort()
            return result

        # 1. Compute global path via Nav2 planner_server
        plan_goal = ComputePathToPose.Goal()
        plan_goal.pose = target_pose
        plan_goal.planner_id = 'GridBased'

        plan_send_fut = self._planner_client.send_goal_async(plan_goal)
        if not self._wait_future(plan_send_fut, timeout_sec=10.0) or not plan_send_fut.result().accepted:
            self.get_logger().warn('Planner rejected goal')
            goal_handle.abort()
            return result

        plan_res_fut = plan_send_fut.result().get_result_async()
        if not self._wait_future(plan_res_fut, timeout_sec=15.0):
            self.get_logger().warn('Planner timed out')
            goal_handle.abort()
            return result

        plan_res = plan_res_fut.result()
        if plan_res.status != GoalStatus.STATUS_SUCCEEDED or not plan_res.result.path.poses:
            self.get_logger().warn('Planner returned empty path')
            goal_handle.abort()
            return result

        self.get_logger().info(
            f'Computed path with {len(plan_res.result.path.poses)} poses. Following path...'
        )

        # 2. Follow path via Nav2 controller_server
        follow_goal = FollowPath.Goal()
        follow_goal.path = plan_res.result.path
        follow_goal.controller_id = 'FollowPath'

        follow_send_fut = self._controller_client.send_goal_async(follow_goal)
        if not self._wait_future(follow_send_fut, timeout_sec=10.0) or not follow_send_fut.result().accepted:
            self.get_logger().warn('Controller rejected path')
            goal_handle.abort()
            return result

        follow_handle = follow_send_fut.result()
        follow_res_fut = follow_handle.get_result_async()

        done_event = threading.Event()
        follow_res_fut.add_done_callback(lambda _f: done_event.set())

        while not done_event.wait(timeout=0.2):
            if goal_handle.is_cancel_requested:
                follow_handle.cancel_goal_async()
                goal_handle.canceled()
                return result

        follow_res = follow_res_fut.result()
        if follow_res.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal reached!')
            goal_handle.succeed()
        else:
            self.get_logger().warn(f'Controller finished with status {follow_res.status}')
            goal_handle.abort()

        return result


def main(args=None):
    rclpy.init(args=args)
    node = BtFreeNavigator()
    executor = MultiThreadedExecutor(num_threads=4)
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
