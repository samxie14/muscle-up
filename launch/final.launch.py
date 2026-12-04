"""Launch the final G1 muscle-up project: any test case, live in RViz.

   ros2 launch muscleup_final final.launch.py                       the muscle-up (+ height sliders)
   ros2 launch muscleup_final final.launch.py case:=extend_low      straight arms, bottom
   ros2 launch muscleup_final final.launch.py case:=asym view:=muscleup.rviz

   (every case and option: commands.md)

This starts
  1) RVIZ (side view by default; view:=muscleup.rviz for the front view)
  2) The robot_state_publisher to broadcast the G1 model
  3) The final node (test case + inverse kinematics)
"""

import os

from ament_index_python.packages import get_package_share_directory as pkgdir

from launch                            import LaunchDescription
from launch.actions                    import DeclareLaunchArgument, Shutdown
from launch.substitutions              import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions                import Node
from launch_ros.parameter_descriptions import ParameterValue


# The case options, passed to the node as strings ('' = the case's default).
OPTIONS = ('target', 'dz', 'low', 'pose', 'sync', 'out', 'bottom', 'top',
           'mode', 'priority', 'damping', 'sliders')


def generate_launch_description():
    share = pkgdir('muscleup_final')
    with open(os.path.join(share, 'urdf', 'g1_29dof_hands.urdf'), 'r') as file:
        robot_description = file.read()

    args  = [DeclareLaunchArgument('case', default_value='muscleup'),
             DeclareLaunchArgument('view', default_value='muscleup_side.rviz')]
    args += [DeclareLaunchArgument(k, default_value='') for k in OPTIONS]

    node_robot_state_publisher = Node(
        name       = 'robot_state_publisher',
        package    = 'robot_state_publisher',
        executable = 'robot_state_publisher',
        output     = 'screen',
        parameters = [{'robot_description': robot_description}])

    node_rviz = Node(
        name       = 'rviz',
        package    = 'rviz2',
        executable = 'rviz2',
        output     = 'screen',
        arguments  = ['-d', PathJoinSubstitution([share, 'rviz', LaunchConfiguration('view')])],
        on_exit    = Shutdown())

    params = {'case': LaunchConfiguration('case')}
    params.update({k: ParameterValue(LaunchConfiguration(k), value_type=str) for k in OPTIONS})
    node_final = Node(
        name       = 'muscleup_final',
        package    = 'muscleup_final',
        executable = 'final',
        output     = 'screen',
        parameters = [params])

    return LaunchDescription(args + [node_robot_state_publisher, node_rviz, node_final])
