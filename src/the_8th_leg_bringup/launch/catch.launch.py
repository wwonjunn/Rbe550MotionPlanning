# everything for catching except the sim itself
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('the_8th_leg_description'), 'urdf', 'the_8th_leg.urdf.xacro')
    moveit_config = (MoveItConfigsBuilder('the_8th_leg', package_name='the_8th_leg_moveit_config')
                     .robot_description(file_path=xacro_file)
                     .to_moveit_configs())
    planner_share = get_package_share_directory('the_8th_leg_planner')

    ball = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('the_8th_leg_gazebo'), 'launch', 'ball.launch.py')))

    intercept = Node(package='the_8th_leg_planner', executable='intercept_node.py',
                     parameters=[os.path.join(planner_share, 'config', 'intercept.yaml')],
                     output='screen')

    # joint angles
    catch_goal = Node(package='the_8th_leg_planner', executable='catch_goal_node.py',
                      parameters=[{'use_sim_time': True}],
                      output='screen')

    # rrt* 
    executor = Node(package='the_8th_leg_planner', executable='catch_executor',
        arguments=['--ros-args', '--log-level', 'warn', '--log-level', 'catch_executor:=info'],
                    parameters=[moveit_config.to_dict(),
                                os.path.join(planner_share, 'config', 'catch_executor.yaml')],
                    output='screen')
    
    # did it catch
    monitor = Node(package='the_8th_leg_planner', executable='catch_monitor.py',
                   parameters=[{'use_sim_time': True}],
                   output='screen')
    return LaunchDescription([ball, intercept, catch_goal, executor, monitor])