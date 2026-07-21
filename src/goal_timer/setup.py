from setuptools import find_packages, setup

package_name = 'goal_timer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='muhammed-roshan',
    maintainer_email='roshanmuhammed535@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'goal_timer = goal_timer.goal_timer:main',
    ],
},
),

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
import time

class GoalTimer(Node):
    def __init__(self):
        super().__init__('goal_timer')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.start_time = None
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',  # RViz 2D Nav Goal publishes here
            self.goal_callback,
            10)
        self.get_logger().info("GoalTimer Node started — waiting for goals from RViz...")

    def goal_callback(self, msg):
        """Triggered when RViz sends a new goal pose."""
        self.get_logger().info("New goal received from RViz!")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Action server not available!')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg

        self.start_time = time.time()
        self.get_logger().info('Goal sent — Timer started!')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Distance remaining: {feedback.distance_remaining:.2f} m")

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return
        self.get_logger().info('Goal accepted!')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        end_time = time.time()
        total_time = end_time - self.start_time
        self.get_logger().info(f"Goal reached! Time taken: {total_time:.2f} seconds")

def main(args=None):
    rclpy.init(args=args)
    node = GoalTimer()
    rclpy.spin(node)
    node.destroy_node()#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
import time

class GoalTimer(Node):
    def __init__(self):
        super().__init__('goal_timer')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.start_time = None
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',  # RViz 2D Nav Goal publishes here
            self.goal_callback,
            10)
        self.get_logger().info("GoalTimer Node started — waiting for goals from RViz...")

    def goal_callback(self, msg):
        """Triggered when RViz sends a new goal pose."""
        self.get_logger().info("New goal received from RViz!")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Action server not available!')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg

        self.start_time = time.time()
        self.get_logger().info('Goal sent — Timer started!')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Distance remaining: {feedback.distance_remaining:.2f} m")

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return
        self.get_logger().info('Goal accepted!')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        end_time = time.time()
        total_time = end_time - self.start_time
        self.get_logger().info(f"Goal reached! Time taken: {total_time:.2f} seconds")

def main(args=None):
    rclpy.init(args=args)
    node = GoalTimer()
    rclpy.spin(node)#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
import time

class GoalTimer(Node):
    def __init__(self):
        super().__init__('goal_timer')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.start_time = None
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',  # RViz 2D Nav Goal publishes here
            self.goal_callback,
            10)
        self.get_logger().info("GoalTimer Node started — waiting for goals from RViz...")

    def goal_callback(self, msg):
        """Triggered when RViz sends a new goal pose."""
        self.get_logger().info("New goal received from RViz!")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Action server not available!')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg

        self.start_time = time.time()
        self.get_logger().info('Goal sent — Timer started!')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Distance remaining: {feedback.distance_remaining:.2f} m")

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return
        self.get_logger().info('Goal accepted!')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        end_time = time.time()
        total_time = end_time - self.start_time
        self.get_logger().info(f"Goal reached! Time taken: {total_time:.2f} seconds")

def main(args=None):
    rclpy.init(args=args)
    node = GoalTimer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

    rclpy.shutdown()

if __name__ == '__main__':
    main()
