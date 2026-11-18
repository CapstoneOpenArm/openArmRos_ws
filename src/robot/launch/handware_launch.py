"""Lab 5 - Part 3: the pursuit, from one command (YOUR TURN).

2103581 Robot Operating System and Applications / 2147427 Advanced Mobile Robots

Starts: the simulator, and your tunable_writer REMAPPED onto the spawned
runner turtle (looping forever). Note what the remapping buys you: the
SAME writer node drives a completely different turtle - zero code edits.

Before launching, spawn the runner once (services, Lab 4!):

  ros2 service call /spawn turtlesim/srv/Spawn "{x: 2.0, y: 2.0, name: 'runner'}"

Then:

  ros2 launch my_first_pkg pursuit_launch.py

Goes in:  ~/ros2_ws/src/my_first_pkg/launch/pursuit_launch.py
(data_files for launch/ is already set up from Lab 4.)
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import FindExecutable


def generate_launch_description():
    ld = LaunchDescription([
        Node(
            package='robot',
            executable='hardware',
            name='hardware',
            parameters=[{
                'arms': 'both', 
                'right_port': 'can0', 
                'left_port': 'can1', 
                'max_joint_speed_deg': 30.0, 
                'vel_ff': True
            }],
        ),
        Node(
            package='robot',
            executable='endeffector',
            name='endeffector',
        ),
        # Node(
        #     package='robot',
        #     executable='control',
        #     name='control',
        # ),

        Node(
            package='camera',
            executable='realsense_viewer',
            name='realsense_viewer',
        ),   

        Node(
            package='robot',
            executable='qtod',
            name='qtod',
        ),

        ExecuteProcess(
            cmd=[[
                FindExecutable(name='ros2'),
                ' service call /hardware/enable std_srvs/srv/SetBool "{data: true}"',
            ]],
            shell=True,
            output='screen',
        ),
        # ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"

    ])
    return ld

# ld = LaunchDescription([
#       Node(
#           package='robot',
#           executable='hardware',
#           name='ToRobot',
#           parameters=[{
#               'arms': 'both', 
#               'right_port': 'can0', 
#               'left_port': 'can1', 
#               'max_joint_speed_deg': 30.0, 
#               'vel_ff': True
#           }],
#       )
#           ])
# return ld


    
