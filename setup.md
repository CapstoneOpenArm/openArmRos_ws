# OpenArm ROS 2 setup on a new computer

How to reproduce the working setup on another machine: ROS 2 Humble, the LeRobot hardware node, the Pinocchio end-effector node, and NumPy 2.x without downgrading.

## 0. Assumptions

- Ubuntu 22.04, Python 3.10, ROS 2 Humble
- Two SocketCAN adapters (can0 = right arm, can1 = left arm) and the 24 V supply
- Python packages installed with `pip3 install --user`
- Your workspace is `~/4sem1/openArmRos_ws` with a package named `robot` (adjust the paths if yours differs)

## 1. System packages

```bash
sudo apt update
sudo apt install ros-humble-desktop python3-colcon-common-extensions python3-pip can-utils git
```

Do not install `ros-humble-pinocchio`. It is built for NumPy 1.x and crashes with NumPy 2 (`_ARRAY_API not found`, then a segfault). If it is already installed, step 4 makes the pip copy win.

## 2. Python libraries

Install in this order, using the same LeRobot source (pip or git checkout) as on the working machine:

```bash
pip3 install --user -U lerobot
pip3 install --user -U pin
python3 -c 'import numpy, pandas; print(numpy.__version__, pandas.__version__)'
```

The PyPI package is called `pin`, not `pinocchio`. It bundles its own EigenPy built for NumPy 2.

Better: copy the exact versions from the working computer, so the new one matches.

```bash
# on the working computer
pip3 freeze | grep -i -E 'lerobot|^pin|eigenpy|numpy|pandas' > openarm-lock.txt

# on the new computer
pip3 install --user -r openarm-lock.txt
```

Pinning matters because the hardware node uses private LeRobot internals (`bus._mit_control_batch`, `config.position_kp/kd`, `joint_limits`, `is_calibrated`) that can change between releases.

## 3. Build the workspace

```bash
mkdir -p ~/4sem1/openArmRos_ws/src && cd ~/4sem1/openArmRos_ws/src
git clone <your-repo-url> robot
cd ..
source /opt/ros/humble/setup.bash
colcon build --packages-select robot
```

The package needs `rclpy`, `sensor_msgs`, `geometry_msgs`, `std_srvs` and `tf2_ros` in `package.xml`. Do not list `lerobot` or `pin` there: rosdep cannot resolve them, and colcon does not install pip packages.

## 4. Environment file (the important step)

Two settings are needed so the pip Pinocchio is used instead of the apt one. Save this as `~/openarm_env.sh`:

```bash
#!/usr/bin/env bash
# usage: source ~/openarm_env.sh   (do not execute it)
source /opt/ros/humble/setup.bash
source $HOME/4sem1/openArmRos_ws/install/setup.bash
CM=$HOME/.local/lib/python3.10/site-packages/cmeel.prefix
export PYTHONPATH=$CM/lib/python3.10/site-packages:$PYTHONPATH
export LD_LIBRARY_PATH=$CM/lib:$LD_LIBRARY_PATH
```

| Setting | What it fixes |
| --- | --- |
| `PYTHONPATH` | Python loads the pip `pinocchio` module before the apt one in `/opt/ros/humble` |
| `LD_LIBRARY_PATH` | The module links the pip `libeigenpy` (NumPy 2) instead of the apt one (NumPy 1.x) |

Rules:

- Source ROS first, then the exports, so your paths end up at the front.
- Source this file in every terminal that runs the nodes.
- Do not use that shell for other ROS packages that rely on the apt Pinocchio.

## 5. Verify before touching the hardware

```bash
source ~/openarm_env.sh
python3 -c 'import numpy, pinocchio as pin; print(numpy.__version__, pin.__version__, pin.__file__)'
python3 -c 'from lerobot.robots.openarm_follower import OpenArmFollower; print("lerobot ok")'
python3 -c 'import pandas, rclpy, tf2_ros; print("ros ok")'
python3 -c 'import pinocchio as pin; m = pin.buildModelFromUrdf("/abs/path/to/v1.urdf"); print(m.nq)'
```

Expected: NumPy 2.x, and a `pin.__file__` path under `~/.local/.../cmeel.prefix`, not `/opt/ros/...`. If it prints an `/opt/ros` path, the exports are missing or in the wrong order.

## 6. CAN bus

```bash
sudo ./scripts/can_up.sh
ip -details link show can0
ip -details link show can1
```

Both must show state UP and the bitrate your motors use. Repeat after every reboot or adapter replug, and make sure the 24 V supply is on.

## 7. Zero safety

The node connects with `calibrate=False` so the motors are never re-zeroed. Check that `~/.cache/huggingface/lerobot/calibration/` has no file for the follower ids the node uses. If one exists, enabling refuses on purpose. Delete the file or change the id.

## 8. Run

```bash
# terminal 1: hardware node
source ~/openarm_env.sh
ros2 run robot hardware --ros-args -p arms:=both -p right_port:=can0 -p left_port:=can1 -p max_joint_speed_deg:=30.0 -p vel_ff:=true

# terminal 2: end-effector node
source ~/openarm_env.sh
ros2 run robot endeffector --ros-args -p urdf_path:=/abs/path/to/v1.urdf -r joint_states:=/hardware/joint_states

# terminal 3: enable torque (E-stop in hand, arms supported)
source ~/openarm_env.sh
ros2 service call /hardware/enable std_srvs/srv/SetBool '{data: true}'
```

The node starts with torque OFF and ignores commands until it is enabled. Commands must keep arriving at 2 Hz or faster, otherwise the arm holds its last pose.

## 9. Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `_ARRAY_API not found`, segfault, path shows `/opt/ros/humble/.../pinocchio` | apt Pinocchio (NumPy 1.x) loaded first | Source `openarm_env.sh`; install `pin` with pip |
| `undefined symbol: EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION` | apt `libeigenpy` loaded instead of the pip one | Put `$CM/lib` first in `LD_LIBRARY_PATH` |
| `No module named lerobot` | ROS runs the system Python, not your environment | Install with `pip3 install --user`, or add the site-packages to `PYTHONPATH` |
| `C extension: None not built` (pandas) | Mixed pandas / NumPy builds | `pip3 install --user --force-reinstall --no-cache-dir pandas`; run from a folder without a `pandas/` directory |
| `Network is down [Error Code 100]` | CAN interface is down | `sudo ./scripts/can_up.sh`, then call `/hardware/enable` again |
| `TypeError: can only extend array with array` | Old `publish_state` code | Build `names` and `positions` as lists and assign them once |
| Enable refuses: calibration file exists | Zero-safety check | Delete the calibration file or use a fresh follower id |

If anything else fails, first print which file each module loads from (`module.__file__`). Most problems on this setup come from the wrong copy being found first.
