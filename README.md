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
| Camera | Camera recieve and process | In progress: spin and display | Wait for CV from Prim |
| End Effector | Find endeffector from FK relative to origin at robot base in meter | DONE | check correctness |
| Hardware | Read/write each joint and gripper value | DONE | Check torque of motor |
| Simulation (rViz) | Collision checking and code confirmation | Not started | Check how to use MuJoCo |
| Grasp point node | 
| emergence key node | recieving input from keyboard | DONE | - |
| Control | Overall controlling + move to IK | `home` `zero` `emerge` `demo` `reach` TESTED  | `Totarget`  |
| Speed monitoring (later) | Map distance and `maxRobotSpeed` | Not started | - |


## COMMAND FOR RUNNING ALL NODES - each in terminal
```
# launch hardware related node
ros2 launch robot hardware_launch.py
# run emergency button (keyboard space bar)
ros2 run robot key 
# control node run
ros2 run robot control
ros2 run robot control --ros-args -p mode:='d' # for run demo after home 
```

## Node planning, command and requirement

### Camera node
- [X] display camera stream
- [ ] extract feature from RGB (segment)
- [ ] create point cloud with depth info
- [ ] _TobeContinue_

*Camera needed to be directly plug in to computer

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
sudo apt install -U pin
```
**Node Tests:**
```bash 
ros2 topic pub --once /hardware/joint_states sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper], position: [0.0, 0.524, 0.0, 1.396, 0.0, 0.0, 0.0, 1.0]}"
```

### Hardware node
- [x] Read and boardcast current Joint position
- [X] Recieve command and write joint position

**Run without launch file**

```bash
sudo ./script/can_up.sh
ros2 run robot hardware --ros-args -p arms:=both -p right_port:=can0 -p left_port:=can1 -p max_joint_speed_deg:=30.0 -p vel_ff:=true
```
Torque on service
```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
```

**Free Driving**

*for both hand only*

start free-drive (Same with pressing UR arm free button)
```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: false}"
```
stop free-drive (releasing UR arm free button)
```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
```

**topic to all joints**

Right arm command + position
```bash
ros2 topic pub --r 2 /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper], position: 
```

Left arm command + position
```bash
ros2 topic pub --r 2 /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_left_joint1, openarm_left_joint2, openarm_left_joint3, openarm_left_joint4, openarm_left_joint5, openarm_left_joint6, openarm_left_joint7, openarm_left_gripper], position: 
```

set all 0
```bash
ros2 topic pub --r 2 /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper, openarm_left_joint1, openarm_left_joint2, openarm_left_joint3, openarm_left_joint4, openarm_left_joint5, openarm_left_joint6, openarm_left_joint7, openarm_left_gripper], position: [0,0,-0.08,0,0, 0,0,0,0,-0.02, 0,0,0,0,0, 0]}"
```

**position**

* zero
```bash
[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```
* right hand for tray
```bash
[0.142, 0.798, -0.345, 1.293, -0.754, -0.183, 1.392, 0.0]}"
```
* left hand for tray
```bash
[-0.142, -0.798, 0.345, 1.293, 0.754, 0.183, -1.392, 0.0]}"
```
* Home
```bash
[0.0, 0.524, 0.0, 1.396, -1.0, 0.0, 0.0, 1.0]}"
```
right over table
```bash
[-1.29, 0, 0, 1.9, 0, 0, 0, 0]}"
```

left over table
```bash
[1.29, 0, 0, 1.9, 0, 0, 0, 0]}"
```


**Gripper Open&Close**

Close postion = 0.0, Open position = 1.0
```bash
ros2 topic pub --once /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_gripper], position: [0.0]}"
```

### Simulation node (rViz)
_TBD_

### Speed monitoring node (later)
_TBD_

### Control node

- **States:** `home` : initailize and go to home, `hold`: wait for target, `target-found`: move to offset of gripping point, `reach`: move to the grap point, `grab`: _TBD_ , `emerge`: emerge that not off torque, `zero`: 





<details>
<summary> pseudo code at first(click to expand)</summary>

```bash
get key
if key = r/l/b: 
  state = 'freedrive'
if key = space: 
  if state not= 'emerge'
    prev state = state
  state = 'emerge'
get target-found
switch state
  case 'home'
    up = not done
    if not reach over-table pos
      publish move upward
    else:
      up = done
    if not home & up = done
      publish move to home
    else
      state = 'hold'
      publish none

  case 'zero'
    if up = done
      publish move up pos
    if reach up pos
      up = not done
      publish move zero
    if key = h
      state = 'home'


  case 'hold'
    publish none
    if target-found && not grabbed
      state = 'target found'
    
  case 'freedrive'
    if freestate = none
      freestate = key
    elif freestate = r
      if key != r
        publish /right/freedrive 
        break
    elif freestate = l
      if key != l
        publish /left/freedrive
        break
    elif freestate = b
      if key != b
        publish /torque off service
        break
    
    publish /torque on service
     
  case 'target found'
    get target
    get obstacle
    get joint state
    get target
    if target-gone:
      state = 'home' 
    joint = policy(target, obstancle, jointState)
    publish joint
    if policy-said-done
      state = 'reach'

  case 'reach'
    if at-target
      publish gripper close
    else
      publish move offset

  case 'grab'
    _TBD_
  
  case 'emerge'
    if space
      state = prev
      emerge = False
    if ESC
      state = 'zero'
      emerge = False
    else
      emerge = True
    publish none
```

</details>


## TODO
### ROS node
- [X] 7/10 Check forward kinematics (pinnocchio) (TESTED NOT CHECK IN DETAIL)
- [X] 7/10 Check how to command joint motor positions directly
- [X] 14/10 Test hardware node with interrupt during movement -> if joint command change 
- [X] 14/10 add launch file
- [X] 14/10 study how to use mujoco with ROS2 -> use RVIS for checking
- [X] 14/10 better design of robot node and control node (now definition kinda overlap) + where to deploy RL -> done
- [X] 15/10 Ee pose value format -> in meter from base of robot
- [ ] 2/11 do the rViz visualization and command through it 2
- [X] 2/11 State machine control node code + free drive state 1 -> cannot check control state
- [ ] 2/11 find camera pose & orientation
- [-] 2/11 CV to ROS node -> told wait
- [X] 4/11 Joint 2 and 3 reZero position now is not equal -> joint3 right -0.08  & joint2 left -0.02 in hardware node
- [X] 4/11 change up pos -> joint 1 
- [ ] 4/11 gravity compensation -> pinocchio look into (maybe later)
- [ ] 17/11 review motor torque and gripper specification
- [ ] 17/11 read motor torque from hardward 3
- [X] 17/11 grap demo pose finding
- [X] 17/11 grap demo running
- [X] 24/11 migrate code from grip 1 -> grasp point generated cannot test wait for trained policy, IK sorry I don't think I can
- [ ] 24/11 prepare code for open arm mini teleop 4
<!-- - [ ] 24/11 made hardward node run on Jetson  -->
- [ ] 24/11 seperate emergence button (laterX2)

### Teleop openarm mini 
- [X] 24/11 finish ordering DC power supply -> EIC robbing
- [X] 24/11 check how to power -> power supply / 7.5 V DC
- [X] 24/11 Invoice ask -> asked but not yet recieved

  
## To Talk 
- [x] Moving RL: Go to offset position first then grap or straight to the grap postition -> OFFSET POSITION FIRST
<!-- - [ ] Moving RL: IK or RL evaluation -> sim-based only or ?? -->
- [X] Moving RL: where home position?? -> up pos or 
- [X] Grasp Point RL: output target position&orientation or target robot pose for every joint (NEED TO TRY) -> only target pos and orientation

## Last update
24/11/2026