# Capstone Project – Main ROS Workspace

Main ROS workspace for running the capstone project.

## Installation

Install requirements (outside venv):

```bash
pip install --upgrade pip
pip install lerobot python-can
```

## Startup ("magic command")

Run in terminal:

```bash
source .venv/bin/activate   # for Ubuntu
source install/setup.bash
```

## ROS Nodes and Status

### Summary

| Node | Purpose | Current status | Next step |
|------|---------|----------------|-----------|
| Camera | Camera recieve and process | In progress: spin and display | Add to launch file, Wait for CV from Prim |
| Robot | Find endeffector from FK | _TBD_ | _TBD_ |
| Hardware | Read/write each joint and gripper value | Claude generated, not tested | Test with real hardware, add to launch file |
| Simulation (MuJoCo) | Collision checking and code confirmation | Not started | Check how to use MuJoCo |
| Control | Overall controlling (`init`, `hold`, `target`, `grab`) | State flow defined | - |
| Speed monitoring (later) | Map distance and `maxRobotSpeed` | Not started | - |

## Node planning, command and requirement

### Camera node

**Requirements:**

```bash
# dependencies
sudo apt install ros-$ROS_DISTRO-cv-bridge
pip install pyrealsense2 opencv-python
```

**Run:**

```bash
# run directly
python3 realsense_viewer_node.py

# headless (no OpenCV window), e.g. on a robot
python3 realsense_viewer_node.py --ros-args -p show_window:=false -p fps:=15
```

### Robot node
_TBD_

### Hardware node

**Run without launch file**
```bash
ros2 run robot hardware --ros-args \
    -p arms:=both -p right_port:=can0 -p left_port:=can1 \
    -p max_joint_speed_deg:=30.0 -p vel_ff:=true
```

```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
```

**Test topic**

Right arm in the bent "ready" pose (joint2 at 30°, joint4 at 80°), gripper open:

```bash
ros2 topic pub -r 20 /openarm_hw/joint_command sensor_msgs/msg/JointState \
"{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, \
openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper], \
position: [0.0, 0.524, 0.0, 1.396, 0.0, 0.0, 0.0, 1.0]}"
```


### Simulation node (MuJoCo)
_TBD_

### Speed monitoring node (later)
_TBD_

### Control node

- **States:** `init`, `hold`, `target`, `grab`
- **State switch flags:**
  - `/joint_at_home` (init → hold)
  - `/target_detected` (hold → target)
  - `/arrive`


## TODO
- [ ] 7/10 Check forward kinematics (pinnocchio)
- [ ] 7/10 Check how to use MuJoCo
- [ ] 7/10 Check how to command joint motor positions directly
- [ ] 14/10 Test hardware node

## Last update
14/10/2026