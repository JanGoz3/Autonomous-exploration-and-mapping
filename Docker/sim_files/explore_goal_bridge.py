import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose


class ExploreGoalBridge(Node):
    def __init__(self):
        super().__init__('explore_goal_bridge')
        self._latest_handle = None
        self._server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info('navigate_to_pose bridge ready.')

    def goal_callback(self, goal_request):
        p = goal_request.pose.pose.position
        self.get_logger().info(f'Frontier goal received: x={p.x:.2f}, y={p.y:.2f}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        self._latest_handle = goal_handle
        while rclpy.ok() and not goal_handle.is_cancel_requested and self._latest_handle is goal_handle:
            time.sleep(0.2)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return NavigateToPose.Result()
        goal_handle.succeed()
        return NavigateToPose.Result()


def main():
    rclpy.init()
    node = ExploreGoalBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
