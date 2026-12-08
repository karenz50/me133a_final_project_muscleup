"""Launch the final G1 muscle-up

   ros2 launch muscleup final.launch.py
   ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz

This should start
  1) RVIZ, ready to view the robot
  2) The robot_state_publisher to broadcast the robot model
  3) The final node to run the test case

"""

import os

from ament_index_python.packages import get_package_share_directory as pkgdir

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# slider start values passed as strings, '' (not given) is the case default
OPTIONS = ('bottom', 'top', 'offset', 'sideways')

#
# Generate the Launch Description
#
def generate_launch_description():

    ######################################################################
    # LOCATE FILES

    # package share folder
    share = pkgdir('muscleup')

    # Load the robot's URDF file (XML).
    with open(os.path.join(share, 'urdf', 'g1_29dof_hands.urdf'), 'r') as file:
        robot_description = file.read()

    ######################################################################
    # PREPARE THE LAUNCH ELEMENTS

    # launch arguments
    args = [DeclareLaunchArgument('case', default_value='muscleup'),
            DeclareLaunchArgument('view', default_value='muscleup_side.rviz')]
    args += [DeclareLaunchArgument(k, default_value='') for k in OPTIONS]

    # Configure a node for the robot_state_publisher.
    node_robot_state_publisher = Node(
        name       = 'robot_state_publisher',
        package    = 'robot_state_publisher',
        executable = 'robot_state_publisher',
        output     = 'screen',
        parameters = [{'robot_description': robot_description}])

    # Configure a node for RVIZ
    node_rviz = Node(
        name       = 'rviz',
        package    = 'rviz2',
        executable = 'rviz2',
        output     = 'screen',
        arguments  = ['-d', PathJoinSubstitution([share, 'rviz', LaunchConfiguration('view')])],
        on_exit    = Shutdown())

    # final node
    params = {'case': LaunchConfiguration('case')}
    params.update({k: ParameterValue(LaunchConfiguration(k), value_type=str) for k in OPTIONS})
    node_final = Node(
        name       = 'muscleup',
        package    = 'muscleup',
        executable = 'final',
        output     = 'screen',
        parameters = [params])

    ######################################################################
    # RETURN THE ELEMENTS IN ONE LIST
    return LaunchDescription(args + [
        # start robot_state_publisher, rviz, final
        node_robot_state_publisher,
        node_rviz,
        node_final,
    ])
