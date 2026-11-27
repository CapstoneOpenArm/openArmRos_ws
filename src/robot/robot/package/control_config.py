"""Constants and ROS parameters of the control node.

Edit poses, limits and default parameter values HERE; the state machine itself never hard-codes them.
"""

from pathlib import Path


SIDES = ("right", "left")
FREE_KEYS = ("r", "l", "b")
TIP = {"right": "openarm_right_hand_tcp", "left": "openarm_left_hand_tcp"}

# LeRobot openarm_follower operational joint limits (deg), same as ik_meshcat.py
OP_LIMITS = {
    "right": {1: (-75, 75), 2: (-9, 90), 3: (-85, 85), 4: (0, 135),
              5: (-85, 85), 6: (-40, 40), 7: (-80, 80)},
    "left":  {1: (-75, 75), 2: (-90, 9), 3: (-85, 85), 4: (0, 135),
              5: (-85, 85), 6: (-40, 40), 7: (-80, 80)},
}

# [x, y, z, qx, qy, qz, qw] or [x, y, z, roll, pitch, yaw] (rad) of the grasp frame relative to the URDF root frame
DEMO_Target = {
    "right": [0.35, -0.14, 0.36, 0.5, 0.5, 0.5, 0.5],
    "left":  [0.35, 0.14, 0.36, 0.5, -0.5, 0.5, -0.5],
}
#     "right": [0.15, -0.08, 0.50, 0.0, 0.707, 0.707, 0.0],
#     "left":  [0.15, 0.08, 0.50, 0.0, -0.707, 0.707, 0.0],
# }
#     "right": [0.35, 0.0, 0.35, 0.5, 0.5, 0.5, 0.5],
#     "left":  [0.35, 0.10, 0.35, 0.5, -0.5, 0.5, -0.5],
# }

# joint 1-7
HOME = {
#     "right": [0.0, 0.5236, 0.0, 1.3963, 0.0, 0.0, 0.0],
#     "left": [0.0, -0.5236, 0.0, 1.3963, 0.0, 0.0, 0.0],
# }
    "right": [-1.29, 0.0, 0.0, 2.1, -1.5, 0.0, 0.0],
    "left": [1.29, 0.0, 0.0, 2.1, 1.5, 0.0, 0.0],
}
#     "right": [0.0, 0.0, 0.0, 1.2, 0.0, 0.6, 0.0],
#     "left": [0.0, 0.0, 0.0, 1.2, 0.0, -0.6, 0.0],
# }

#  [0, 0, 0, 1.2, 0, 0.6, 0.0]

OVER_TABLE = {
    "right": [-1.29, 0.0, 0.0, 2.1, 0.0, 0.0, 0.0],
    "left": [1.29, 0.0, 0.0, 2.1, 0.0, 0.0, 0.0],
}

#  [0, 0, 0, 1.2, 0, 0.6, 0.0]
OFFSET = 0.1 # stop at this distance from the target (m) before closing the gripper

# Run modes (parameter `mode`). To add a mode: add a row here and write its `approach` method in
# control_modes.py (signature (side) -> (joint_cmd | None, done), like _stand_off_step).
MODES = {
    # name   fall back to the demo pose when no target is reported?   method that moves an arm to its target   needs `policy`?
    "d":  {"demo_fallback": True,  "approach": "_stand_off_step", "needs_policy": False},   # demo pose if no target, else IK
    "IK": {"demo_fallback": False, "approach": "_stand_off_step", "needs_policy": False},   # reported target, by IK
    "RL": {"demo_fallback": False, "approach": "_approach_rl",    "needs_policy": True},    # reported target, by RL policy
}

REPO = Path(__file__).resolve().parents[4]
print(f"REPO: {REPO}")
DEFAULT_URDF = REPO / "src/openarm_description/assets/robot/openarm_v1.0/urdf/example/v1.urdf"
print(f"DEFAULT_URDF: {DEFAULT_URDF}")


def declare_parameters(node):
    """Declare every ROS parameter of the control node (defaults live in this file)."""
    # --- parameters --------------------------------------------------------
    node.declare_parameter("arms", "both")                    # right | left | both
    node.declare_parameter("hw_ns", "/hardware")              # hardware node namespace
    node.declare_parameter("key_topic", "/keys")
    node.declare_parameter("control_hz", 30.0)
    node.declare_parameter("key_timeout_s", 0.3)              # no key msg this recent -> 'none'
    node.declare_parameter("initial_state", "zero")
    node.declare_parameter("both_mode", "torque_off")         # torque_off | free_drive_both
    node.declare_parameter("mode", "IK")                      # run mode: d | IK | RL  (see MODES)
    node.declare_parameter("demo_wait_s", 1.0)                # mode d: wait this long in 'hold' for a target, then demo
    # joint-space waypoints (rad), joints 1..7 per arm. Defaults = ik_meshcat 'ready' pose.
    node.declare_parameter("home_right", HOME["right"])
    node.declare_parameter("home_left", HOME["left"])
    node.declare_parameter("over_table_right", OVER_TABLE["right"])
    node.declare_parameter("over_table_left", OVER_TABLE["left"])
    node.declare_parameter("zero_right", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    node.declare_parameter("zero_left", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    node.declare_parameter("offset_right", HOME["right"])
    node.declare_parameter("offset_left", HOME["left"])
    node.declare_parameter('target_right', HOME["right"])
    node.declare_parameter('target_left', HOME["left"])
    # demo state: the TARGET (grasp frame) per arm, in the URDF root frame. The arm first goes to a
    # stand-off point `reach_offset` m from it. [x, y, z, qx, qy, qz, qw] or [x, y, z, roll, pitch, yaw]
    # (rad); all zeros = not set. Read on every entry into demo, so `ros2 param set` works between runs.
    node.declare_parameter("demo_target_right", DEMO_Target["right"])
    node.declare_parameter("demo_target_left", DEMO_Target["left"])
    node.declare_parameter("demo_ik_iters", 500)              # IK budget for the reachability check
    node.declare_parameter("joint_tol", 0.05)                 # rad: "reached" tolerance
    # end-effector feed + reaching offset
    node.declare_parameter("ee_topic_ns", "/endeffector")     # subscribes <ns>/right/ee_pose, <ns>/left/ee_pose
    node.declare_parameter("ee_pose_timeout_s", 1.0)          # older than this -> fall back to FK
    node.declare_parameter("reach_offset", OFFSET)              # m: stand-off distance from the target
    node.declare_parameter("zero_clear_z", 0.15)              # m: gripper above this z -> over_table first
    node.declare_parameter("gripper_open_timeout_s", 2.0)
    node.declare_parameter("reach_max_retries", 3)            # failed grasps before giving up -> hold
    # target / perception
    node.declare_parameter("target_mode", "per_arm")          # per_arm | shared
    node.declare_parameter("reach_arms", "both")              # right | left | both: arms that grasp
    node.declare_parameter("require_all", True)               # wait until EVERY working arm has a target
    node.declare_parameter("target_found_topic", "/grasppoint/target_found")            # ONE flag for both arms (Bool)
    node.declare_parameter("target_pose_topic_right", "/grasppoint/rightGraspPoseStamped")  # right arm grasp pose
    node.declare_parameter("target_pose_topic_left", "/grasppoint/leftGraspPoseStamped")    # left arm grasp pose
    node.declare_parameter("obstacles_topic", "/camera/obstacles")
    node.declare_parameter("target_timeout_s", 0.0)           # 0 = found-flag never goes stale
    # IK / reaching
    node.declare_parameter("urdf_path", "")                   # REQUIRED for target found / reach
    node.declare_parameter("tool_z", 0.15)                    # grasp centre past hand_tcp (m)
    node.declare_parameter("j3_range_deg", [-45.0, 45.0])
    node.declare_parameter("j1_back_max_deg", 90.0)
    node.declare_parameter("ik_eps", 1e-3)                    # IK convergence (6D error norm)
    node.declare_parameter("track_orientation", True)         # use the target's orientation
    node.declare_parameter("pregrasp_tol", 0.02)              # m
    for side in SIDES:                                        # m, base frame, added to that arm's target
        node.declare_parameter(f"pregrasp_offset_{side}", [0.0, 0.0, 0.10])
        node.declare_parameter(f"target_offset_{side}", [0.0, 0.0, 0.0])
    node.declare_parameter("reach_step", 0.01)                # m of EE motion per tick
    node.declare_parameter("reach_tol", 0.02)                 # m: "at target"
    node.declare_parameter("rot_tol", 0.15)                   # rad: orientation "at target"
    node.declare_parameter("gripper_close_timeout_s", 2.0)
    node.declare_parameter("policy", "")                      # optional "pkg.module:function"
                                                              # fn(side, target, obstacles, joints) -> (dict|None, done)
