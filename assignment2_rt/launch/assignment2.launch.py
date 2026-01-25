from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Include the robot spawning launch file from bme_gazebo_sensors
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bme_gazebo_sensors'),
                'launch',
                'spawn_robot.launch.py'
            ])
        ]),
    )

    return LaunchDescription([
        spawn_robot,

        # Start Safety Node in a new window
        Node(
            package='assignment2_rt',
            executable='safety_node',
            name='safety_node',
            output='screen',
            prefix='gnome-terminal --title="Safety Node Inspection" --'
        ),

        # Start UI Node in a new tab of the existing window
        Node(
            package='assignment2_rt',
            executable='ui_node',
            name='ui_node',
            output='screen',
            prefix='gnome-terminal --tab --title="User Interface" --'
        ),
    ])
