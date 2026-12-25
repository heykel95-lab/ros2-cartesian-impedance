"""Starts both nodes, moves the target below the surface and checks the contact force."""
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, WrenchStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy


def generate_test_description():
    demo = get_package_share_directory('cartesian_impedance') + '/launch/demo.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(demo)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestContact(unittest.TestCase):

    def test_contact_force(self):
        rclpy.init()
        node = rclpy.create_node('contact_test')
        self.addCleanup(rclpy.shutdown)
        pose, force = [], []
        node.create_subscription(PoseStamped, 'ee_pose', pose.append, 1)
        node.create_subscription(
            WrenchStamped, 'contact_wrench', lambda m: force.append(m.wrench.force.z), 1)
        publisher = node.create_publisher(PoseStamped, 'target_pose', 1)

        def spin(seconds, done=lambda: False):
            end = time.time() + seconds
            while time.time() < end and not done():
                rclpy.spin_once(node, timeout_sec=0.1)

        spin(20, lambda: pose and force and publisher.get_subscription_count())
        self.assertTrue(pose and force, 'the nodes did not publish')
        self.assertLess(max(force), 0.01, 'contact before the motion started')

        target = pose[0]
        target.pose.position.z = 0.54  # 30 mm below the surface at 0.57 m
        publisher.publish(target)
        spin(6)

        expected = 0.03 * 400 * 5000 / (400 + 5000)  # controller and surface springs in series
        self.assertAlmostEqual(force[-1], expected, delta=0.5)
        self.assertAlmostEqual(pose[-1].pose.position.z, 0.57 - expected / 5000, delta=0.001)
