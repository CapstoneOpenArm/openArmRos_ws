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
-> RL node: Thinking
    right now: