import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('the_8th_leg_gazebo')
    world = 'catch_world'

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ball_bridge',
        arguments=[
            '/model/ball/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/world/{world}/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
            f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
            f'/world/{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
            f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose', 
            '/ball/attach@std_msgs/msg/Empty]gz.msgs.Empty', # keeping for error
            '/ball/detach@std_msgs/msg/Empty]gz.msgs.Empty', # same
        ],
        remappings=[('/model/ball/odometry', '/ball/state')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    thrower = Node(
        package='the_8th_leg_gazebo',
        executable='ball_thrower.py',
        name='ball_thrower',
        parameters=[os.path.join(pkg, 'config', 'thrower.yaml')],
        output='screen',
    )

    return LaunchDescription([bridge, thrower])