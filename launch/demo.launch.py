from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def number(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('surface_z', default_value='0.57'),
        DeclareLaunchArgument('translational_stiffness', default_value='400.0'),
        DeclareLaunchArgument('nullspace_damping', default_value='2.0'),
        Node(package='cartesian_impedance', executable='simulation_node',
             parameters=[{'surface_z': number('surface_z')}]),
        Node(package='cartesian_impedance', executable='controller_node',
             parameters=[{'translational_stiffness': number('translational_stiffness'),
                          'nullspace_damping': number('nullspace_damping')}]),
    ])
