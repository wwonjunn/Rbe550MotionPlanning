# optional: rviz ball launcher (aim + throw by hand)
# note to run after moveit_sim.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    world = 'catch_world'

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='ball_interactive_bridge',
                  arguments=[
                      f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                      f'/world/{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
                      f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                      f'/world/{world}/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
                      '/model/target_ball/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                  ],
                  parameters=[{'use_sim_time': True}],
                  output='screen')

    launcher = Node(package='the_8th_leg_planner', executable='ball_interactive',
                    parameters=[{'use_sim_time': True}],
                    output='screen')

    return LaunchDescription([bridge, launcher])