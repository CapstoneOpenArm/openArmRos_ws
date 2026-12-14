# Capstone Project – Main ROS Workspace

Main ROS 2 workspace for running the capstone project (bimanual OpenArm: LeRobot drives the motors over CAN, Pinocchio does the kinematics).

## Installation

Install requirements (outside venv):

```bash
pip install --upgrade pip
pip install lerobot python-can pin
pip install pynput          # optional: key node with real key press/release (needs an Xorg session)
```

Package name is `pin` (not `pinocchio`). If importing it fails with `_ARRAY_API not found` or `undefined symbol ... EIGENPY ...`
the ROS (apt) Pinocchio is being picked up instead of the pip one, see [Troubleshooting](#troubleshooting).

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
| Camera | Camera receive and process | In progress: spin and display | Wait for CV from Prim |
| End Effector | Find end effector from FK relative to origin at robot base in meter | DONE | check correctness |
| Hardware | Read/write each joint and gripper value | DONE | Check torque of motor |
| Simulation (rViz) | Collision checking and code confirmation | Not started | Check how to use MuJoCo |
| Grasp point node | Publish the target grasp pose per arm + target found flag (`/grasppoint/...GraspPoseStamped`, `/camera/target_found`) | Code migrated, cannot test until the trained policy is ready | Test with trained policy |
| Emergency key node | Receive input from keyboard (pause, free drive, home, abort) | DONE | - |
| Control | State machine + IK, run modes `d` / `IK` / `RL` | `home` `zero` `emerge` `Totarget` `reach` TESTED on robot. + speed adjust | `grab` |

## COMMAND FOR RUNNING ALL NODES - each in terminal

```bash
# launch hardware related node
ros2 launch robot hardware_launch.py
# run emergency button / keyboard (space bar = pause)
ros2 run robot key
# control node, mode IK (default): go to the reported target by IK
ros2 run robot control
# demo: wait in hold, no target reported -> go to the demo pose, else go to the reported target
ros2 run robot control --ros-args -p mode:=d -p demo_wait_s:=5.0
# RL: go to the reported target with the RL policy
ros2 run robot control --ros-args -p mode:=RL -p policy:=my_pkg.my_module:my_function
# change the mode while running
ros2 param set /control mode IK
```

If the launch file is edited: keep the hardware node name `hardware`. The service `/hardware/enable` and all `/hardware/...` topics depend on that name.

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
- [x] calculate end effector position -> RETURN in topic `/end_effector_node/<side>/ee_pose` in PoseStamped form

*PoseStamped -> pose x, y, z & quaternion rotation x, y, z, w (meter, from robot base)

The control node reads this topic from `<ee_topic_ns>/<side>/ee_pose`. Its default `ee_topic_ns` is `/endeffector`; if your node publishes under another name,
start control with e.g. `-p ee_topic_ns:=/end_effector_node` (check with `ros2 topic list | grep ee_pose`).
If no fresh pose arrives (older than 1 s), control falls back to its own FK from the joint states.

**Requirements:**
```bash
# dependencies for ROS
pip install -U pin
```
**Node Tests:**
```bash
ros2 topic pub --once /hardware/joint_states sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper], position: [0.0, 0.524, 0.0, 1.396, 0.0, 0.0, 0.0, 1.0]}"
```

### Hardware node
- [x] Read and broadcast current Joint position
- [X] Receive command and write joint position
- [X] Free drive per arm with a dead-man signal (see below)

**Run without launch file**

```bash
sudo ./script/can_up.sh
ros2 run robot hardware --ros-args -p arms:=both -p right_port:=can0 -p left_port:=can1 -p max_joint_speed_deg:=30.0 -p vel_ff:=true
```
Torque on service
```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
```

| Interface | Type | Meaning |
|---|---|---|
| `/hardware/joint_command` (in) | JointState | joint targets in rad, gripper as openness 0..1. Names `openarm_<side>_joint1..7`, `openarm_<side>_gripper`. Keep publishing (>= 2 Hz) or the arm just holds |
| `/hardware/joint_states` (out) | JointState | measured joints, same names |
| `/hardware/right/free_drive`, `/hardware/left/free_drive` (in) | Bool | `True` at >= 10 Hz = that arm can be moved by hand (kp = 0, damping only). Stops or `False` = holds the pose it is in. **No gravity compensation, support the arm** |
| `/hardware/enable` (service) | SetBool | `true` torque on, `false` torque off (arm goes limp) |

**Free Driving**

Normally done from the keyboard (hold `r`, `l` or `b`, see [Keyboard](#keyboard)). By hand through the service (both arms only):

start free-drive (same as pressing the UR arm free button)
```bash
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: false}"
```
stop free-drive (releasing the UR arm free button)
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
ros2 topic pub --r 2 /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_joint1, openarm_right_joint2, openarm_right_joint3, openarm_right_joint4, openarm_right_joint5, openarm_right_joint6, openarm_right_joint7, openarm_right_gripper, openarm_left_joint1, openarm_left_joint2, openarm_left_joint3, openarm_left_joint4, openarm_left_joint5, openarm_left_joint6, openarm_left_joint7, openarm_left_gripper], position: [0,0,-0.0,0,0, 0,0,0,0,-0.0, 0,0,0,0,0, 0]}"
```

**position** (right arm, joint1..7 + gripper; the control node uses its own copies in `package/control_config.py`)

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
* Home (current value in the control node, left arm = joint6 `-0.6`)
```bash
[0.0, 0.0, 0.0, 1.2, 0.0, 0.6, 0.0, 1.0]}"
```
* right over table
```bash
[-1.29, 0, 0, 2.1, 0, 0, 0, 0]}"
```

* left over table
```bash
[1.29, 0, 0, 2.1, 0, 0, 0, 0]}"
```


**Gripper Open&Close**

Close position = 0.0, Open position = 1.0
```bash
ros2 topic pub --once /hardware/joint_command sensor_msgs/msg/JointState "{name: [openarm_right_gripper, openarm_left_gripper], position: [0.0, 0.0]}"
```

### Keyboard node

The key node publishes the held key on `/keys` (about 20 Hz). The control node reads it.

| Key | Action |
|---|---|
| `r` (hold) | free drive, right arm. Release = the arm holds where it is |
| `l` (hold) | free drive, left arm |
| `b` (hold) | both arms, **torque off** (arms go limp, support them). `-p both_mode:=free_drive_both` gives the gentler damped free drive instead |
| `space` | emergency **pause**: control sends nothing, the hardware holds the pose. `space` again resumes the previous state |
| `esc` (while paused) | abort: go to `zero` (grippers open and arms back off first if paused after a grasp) |
| `h` (in `zero`) | go to `home` |

Notes: the `d` key is no longer used, the demo is now `-p mode:=d`. If the key node loses the keyboard for 0.3 s the key counts as released (free drive stops, arm holds).
`pynput` needs an Xorg session. Over SSH or on Wayland the key node falls back to the terminal (slower release detection, the terminal window must have focus).

### Simulation node (rViz)
_TBD_

### Control node

Code layout (put `control.py` in the `robot/` package folder, helpers in its `package/` sub-folder):

```
robot/
├── control.py                  node, tick() (main callback), set_state()
├── package/
|   ├── __init__.py
|   ├── control_config.py       poses, limits, MODES table, ALL parameter
|   ├── control_io.py           callbacks + small helpers
|   ├── control_ik.py           Pinocchio IK
|   ├── control_modes.py        run modes d / IK / RL
|   ├── control_states.py       zero / home / hold / freedrive / grab / emerge
|   ├── control_task.py         target found / reach
|   └── control_torque.py       release free drive + torque service
└── rl_package/                 
    ├──.....                    cloned from simulation repo
```

`setup.py` must install the sub-folder: `packages=find_packages(exclude=['test'])` (or `[package_name, package_name + '.package']`). Entry point stays `control = robot.control:main`.

#### States

| State | What it does |
|---|---|
| `zero` | initial state. If a gripper is above z = 0.15 m go to the over-table pose first, then to the zero pose. `h` -> `home` |
| `home` | over-table pose first, then the home pose, then -> `hold` |
| `hold` | idle, nothing is sent. Waits for a target (see modes) |
| `freedrive` | hold `r` / `l` / `b`, release -> `hold` |
| `target found` | both arms move together to a **stand-off point**: `reach_offset` (0.10 m) back along the target's approach (z) axis. By IK, or by the RL policy in mode `RL`. All arrived -> `reach`. Target lost -> `home` |
| `reach` | per arm: open gripper -> approach the target (IK) -> close gripper -> check grasp -> retry (max 3) -> `grab` |
| `grab` | _TBD_ (holds) |
| `emerge` | pause, sends nothing. `space` resume, `0` -> `zero` |

The old `demo` state is merged into `target found`: a demo only fills the targets from parameters and then uses the same state as a camera target.

#### Run modes (`-p mode:=...`, can be changed live)

| Mode | In `hold` | Goes to the target by |
|---|---|---|
| `d` | waits `demo_wait_s` (5 s). Target reported -> that target. Nothing reported -> the demo pose | IK |
| `IK` (default) | waits for a reported target, never runs the demo | IK |
| `RL` | waits for a reported target | RL policy |

To add a mode: add a row to `MODES` in `control_config.py` and write one method that moves one arm and returns `(joint_cmd or None, done)` (like `_stand_off_step`).
An unknown mode, or `RL` without a policy, only logs a warning and stays idle.

RL policy contract: `-p policy:=pkg.module:function`

```python
def function(side, target, obstacles, joints):
    # side: "right" | "left"   target: PoseStamped   obstacles: PoseArray | None
    # joints: {"openarm_right_joint1": rad, ...}
    return {"openarm_right_joint1": rad, ...}, done      # joint targets (or None), done flag
```
The policy drives the stand-off stage. After it reports `done`, `reach` still does its own IK approach and grip.

#### Topics

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/camera/target_found` | Bool | in | ONE flag: a target is visible (applies to both arms) |
| `/RL/rightGraspPoseStamped` | PoseStamped | in | right arm grasp pose, in the robot base (`world`) frame |
| `/RL/leftGraspPoseStamped` | PoseStamped | in | left arm grasp pose, same frame |
| `/keys` | String | in | held key from the key node |
| `/obstacles` | PoseArray | in | optional, passed to the RL policy |
| `/hardware/joint_states` | JointState | in | measured joints |
| `<ee_topic_ns>/<side>/ee_pose` | PoseStamped | in | gripper pose (falls back to FK) |
| `/hardware/joint_command` | JointState | out | joint targets, one message for both arms |
| `/hardware/<side>/free_drive` | Bool | out | dead-man signal while `r` / `l` is held |
| `/control/state`, `/control/emergency` | String, Bool | out | debugging |

An arm only counts as "found" when the flag is up **and** its own pose has arrived. The pose orientation matters: the grasp frame z axis is the approach direction.

#### Main parameters

| Parameter | Default | Meaning |
|---|---|---|
| `mode` | `IK` | `d` / `IK` / `RL` |
| `demo_wait_s` | 5.0 | mode `d`: seconds in `hold` without a target before the demo |
| `demo_target_right`, `demo_target_left` | see config | demo grasp pose `[x, y, z, qx, qy, qz, qw]` or `[x, y, z, roll, pitch, yaw]`, base frame. Right `[0.35, -0.14, 0.36, 0.5, 0.5, 0.5, 0.5]`, left `[0.35, 0.14, 0.36, 0.5, -0.5, 0.5, -0.5]` |
| `reach_offset` | 0.10 | stand-off distance in m |
| `target_offset_<side>` | `[0,0,0]` | shifts the grasp point (base frame) |
| `reach_arms` | `both` | which arms grasp (`right` / `left` / `both`) |
| `require_all` | `true` | wait until every working arm has a pose before moving |
| `arms` | `both` | arms the node controls |
| `policy` | `""` | RL policy `pkg.module:function` |
| `urdf_path` | repo default | URDF used for IK |
| `initial_state` | `zero` | state at start |
| `track_orientation` | `true` | use the target orientation (keep true for demo) |
| `reach_tol`, `rot_tol`, `joint_tol` | 0.03 m, 0.15 rad, 0.05 rad | "arrived" tolerances |
| `reach_max_retries` | 3 | failed grasps before giving up -> `hold` |
| `ee_topic_ns` | `/endeffector` | namespace of the end effector node |

Poses (joint1..7, rad) in `control_config.py`: home right `[0, 0, 0, 1.2, 0, 0.6, 0]`, left `[0, 0, 0, 1.2, 0, -0.6, 0]`; over table right `[-1.29, 0, 0, 2.1, 0, 0, 0]`, left `[1.29, 0, 0, 2.1, 0, 0, 0]`; zero = all 0 with the gripper closed.

#### Known issues
- `reach` has no timeout: if the target is at the edge of what IK can reach, it keeps trying (warns every second).
- `check_grasp` always returns success, `grab` does nothing yet.
- No check for the two arms hitting each other.
- A stale grasp pose is not detected (only the found flag is used).
- In mode `d` the demo repeats every `demo_wait_s` after the arms come back to `hold`.
- Modes, the stand-off approach and the new topics are tested in simulation only. First run on the robot: low speed, E-stop in hand, arms supported.

### Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `No module named lerobot` with `ros2 run` | ROS uses the system Python | install with `pip install --user`, or put the venv `site-packages` on `PYTHONPATH` |
| `_ARRAY_API not found`, segfault | apt Pinocchio (NumPy 1.x) loaded with NumPy 2 | use pip `pin` and put its folder first (below) |
| `undefined symbol ... EIGENPY ...` | apt `libeigenpy` loaded instead of the pip one | put the pip library folder first in `LD_LIBRARY_PATH` (below) |
| `Network is down [Error Code 100]` | CAN interface is down | `sudo ./script/can_up.sh`, then call `/hardware/enable` again |
| `TypeError: can only extend array with array` | old `publish_state` code | build names/positions as lists, assign once |
| No keyboard input | Wayland blocks pynput, or terminal not focused | use Xorg, or `-p backend:=terminal` and focus that terminal |

```bash
CM=$HOME/.local/lib/python3.10/site-packages/cmeel.prefix
export PYTHONPATH=$CM/lib/python3.10/site-packages:$PYTHONPATH
export LD_LIBRARY_PATH=$CM/lib:$LD_LIBRARY_PATH
```


<details>
<summary> pseudo code (click to expand)</summary>

```bash
get key
if key = r/l/b and state not in (freedrive, emerge):
  state = 'freedrive'
if key = space and state != 'emerge':
  prev state = state              # freedrive -> hold
  state = 'emerge'
found[arm] = /camera/target_found AND pose of that arm received
switch state
  case 'zero'
    first tick: up = (any gripper z > 0.15)
    if up and not at over-table pose
      publish move over-table
    else
      up = false
    if not at zero pose
      publish move zero
    if key = h
      state = 'home'

  case 'home'
    if not at over-table pose (first time)
      publish move over-table
    elif not at home pose
      publish move home
    else
      state = 'hold'

  case 'hold'
    publish none
    if found for all pending arms (require_all)
      state = 'target found'
    elif mode = d and no target seen for demo_wait_s
      targets = demo_target params
      state = 'target found'

  case 'freedrive'
    latch the key (r / l / b)
    r or l: publish /hardware/<side>/free_drive = True
    b: call /hardware/enable false (torque off)
    key released -> publish False / call enable true, state = 'hold'

  case 'target found'
    if a camera target is gone:
      state = 'home'
    for each engaged arm (same tick):
      mode d / IK: stand-off = target moved reach_offset back along its z axis
                   IK once, publish those joints until reached
      mode RL:     joint = policy(side, target, obstacles, joints), publish
    publish ONE joint message for both arms
    if all arms arrived
      state = 'reach'

  case 'reach'
    for each engaged arm (own phase):
      open:     publish gripper open until open
      approach: IK to the grasp point, publish joints until at the target
      close:    publish gripper close until closed
      check:    check grasp (TBD)
                success -> done
                fail    -> open gripper, retry (max 3, then hold)
    if all arms done
      state = 'grab'

  case 'grab'
    _TBD_

  case 'emerge'
    publish none
    if space
      state = prev
    if key 0
      state = 'zero'
    if paused from 'grab': open grippers, go back to the stand-off pose, then 'zero'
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
- [ ] 2/11 do the rViz visualization and command through it
- [X] 2/11 State machine control node code + free drive state -> cannot check control state
- [X] 2/11 find camera pose & orientation
- [-] 2/11 CV to ROS node -> told wait
- [X] 4/11 Joint 2 and 3 reZero position now is not equal -> joint3 right -0.08  & joint2 left -0.02 in hardware node
- [X] 4/11 change up pos -> joint 1
- [-] 4/11 gravity compensation -> pinocchio look into (maybe later)
- [X] 17/11 review motor torque and gripper specification
- [X] 17/11 read motor torque from hardware
- [X] 17/11 grasp demo pose finding
- [X] 17/11 grasp demo running
- [X] 24/11 migrate code from grip -> grasp point generated cannot test wait for trained policy, IK sorry I don't think I can
- [ ] 24/11 prepare code for open arm mini teleop 4
<!-- - [ ] 24/11 made hardware node run on Jetson  -->
- [ ] 24/11 separate emergency button (laterX2)
- [ ] 25/11 find external force at end effector
- [X] 25/11 split control node into `control.py` + `package/` modules
- [X] 25/11 merge `demo` into `target found`, add run modes `d` / `IK` / `RL` (simulation tested)
- [X] 25/11 target input from `/RL/leftGraspPoseStamped`, `/RL/rightGraspPoseStamped`, `/target_found`
- [ ] 25/11 test modes and new topics on the real robot (low speed, E-stop in hardware)
- [ ] 25/11 `grab` state + `check_grasp` (idea: gripper torque after closing)
- [ ] 25/11 approach timeout in `reach` when IK cannot converge
- [ ] 25/11 arm-to-arm collision check MUJOCO node

### Teleop openarm mini
- [X] 24/11 finish ordering DC power supply -> EIC robbing
- [X] 24/11 check how to power -> power supply / 7.5 V DC
- [X] 24/11 Invoice ask -> asked but not yet received
- [X] 14/12 label motor ID 1-8 for each
- [ ] 14/12 CAD openmini spot where to change (tolerance): minor adjustment -> alter the real one & major adjustment -> reprint
- [ ] 14/12 assemble


## To Talk
- [x] Moving RL: Go to offset position first then grasp or straight to the grasp position -> OFFSET POSITION FIRST
<!-- - [ ] Moving RL: IK or RL evaluation -> sim-based only or ?? -->
- [X] Moving RL: where home position?? -> up pos or
- [X] Grasp Point RL: output target position&orientation or target robot pose for every joint (NEED TO TRY) -> only target pos and orientation
<!-- - [ ] Moving RL: after the policy says done, should `reach` still do the IK approach and grip, or should the policy do the whole reach? -->

## Last update
14/12/2026

