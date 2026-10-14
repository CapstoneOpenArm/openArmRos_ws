Main ROS ws for running capstone project
start magic command in terminal
    source .venv/bin/activate #for Ubuntu
    source install/setup.bash

ros node list and status
-> camera node: Camera Process and display
    right now: try spin and display 
    then: wait for CV from Prim
    requirement: 
        # dependencies
        sudo apt install ros-$ROS_DISTRO-cv-bridge
        pip install pyrealsense2 opencv-python

        # run directly
        python3 realsense_viewer_node.py

        # headless (no OpenCV window), e.g. on a robot
        python3 realsense_viewer_node.py --ros-args -p show_window:=false -p fps:=15

-> robot node: 
-> Hardware node:

-> Simulation node (Mujoco):

-> speed monitoring node (later): map distance and maxRobotSpeed
    right now: not start
-> Control node: overall controlling
    state seperated: init, hold, target, grap
    state switch flag: /joint_at_home (init->hold), /target_detected (hold->target), /arrive  



ROS command
- Simulation
ros2 launch openarm_bringup openarm.bimanual.launch.py arm_type:=v10 use_fake_hardware:=true
- Test action
ros2 action send_goal /right_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{trajectory: {joint_names: ["openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3", "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6", "openarm_right_joint7"], points: [{positions: [0.15, 0.15, 0.15, 0.15, 0.15, 0.15, 0.15], time_from_start: {sec: 3, nanosec: 0}}]}}'

TO DO:
check forward kinematic
check how to Mujoco
check how to order directly to joint motor position