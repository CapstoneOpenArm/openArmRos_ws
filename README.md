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
| End Effector | Find endeffector from FK | DONE | test to find origin of frame and format of PoseStamped |
| Hardware | Read/write each joint and gripper value | Claude generated, not tested | Test with real hardware, add to launch file |
| Simulation (MuJoCo) | Collision checking and code confirmation | Not started | Check how to use MuJoCo |
| Control | Overall controlling (`init`, `hold`, `target`, `grab`) | State flow defined | - |
| Speed monitoring (later) | Map distance and `maxRobotSpeed` | Not started | - |

## Node planning, command and requirement

### Camera node
- [X] display camera stream
- [ ] extract feature from RGB (segment)
- [ ] create point cloud with depth info
- [ ] _TobeContinue_

Prim Colab: 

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

### EndEffector node
- [x] calculate endeffector position -> RETURN  in topic "/end_effector_node/(side)/ee_pose" in PoseStamped form 

*PoseStamped -> pose x, y, z & quaternion rotation x, y, z, w

**Requirements:**
```bash
# dependencies for ROS
sudo apt install ros-humble-pinocchio 
```
**Node Tests:**
```bash 
ros2 topic pub --once /hardware/joint_states sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, \
openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper], \
position: [0.0, 0.524, 0.0, 1.396, 0.0, 0.0, 0.0, 1.0]}"
```

### Hardware node
- [ ] Read and boardcast current Joint position
- [ ] Recieve command and write joint position

**Run without launch file**
```bash
ros2 run robot hardware --ros-args \
    -p arms:=both -p right_port:=can0 -p left_port:=can1 \
    -p max_joint_speed_deg:=30.0 -p vel_ff:=true
```

```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
```

**Node topic**

Right arm in the bent "ready" pose (joint2 at 30°, joint4 at 80°), gripper open:


```bash
ros2 topic pub --once /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, \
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
### ROS node
- [X] 7/10 Check forward kinematics (pinnocchio) (TESTED NOT CHECK IN DETAIL)
- [X] 7/10 Check how to command joint motor positions directly
- [ ] 14/10 Test hardware node with interrupt during movement
- [ ] 14/10 add launch file
- [ ] 14/10 study how to use mujoco with ROS2
- [ ] 14/10 better design of robot node and control node (now definition kinda overlap) + where to deploy RL

## To Talk 
- [x] Moving RL: Go to offset position first then grap or straight to the grap postition -> OFFSET POSITION FIRST
- [ ] Grasp Point RL: output target position&orientation or target robot pose for every joint (NEED TO TRY)

## Last update
20/10/2026