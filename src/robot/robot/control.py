
#!/usr/bin/env python3
"""OpenArm task state machine (home / hold / freedrive / target found / reach / grab / emerge / zero / demo).
 
`tick()` is the single main callback; it is your pseudocode, one `switch` per tick.
Targets arrive as geometry_msgs/PoseStamped; the node solves IK itself (Pinocchio) and
publishes JOINT commands straight to the hardware node.
 
Both arms work AT THE SAME TIME: 'target found' and 'reach' step every engaged arm on each
tick and publish ONE joint command carrying both arms. The state machine is global (one
state); it advances when ALL engaged arms are done, and any engaged arm losing its target
sends both arms home.
 
DEMO: press 'd' in 'home' (or 'hold', i.e. at home) -> 'demo' reads the goal end-effector pose of each
working arm from the parameters demo_target_right / demo_target_left, goes to a stand-off point
`reach_offset` m back along the target's approach axis, then hands it to 'reach'.
 
Inputs
    /keys                 std_msgs/String        from free_drive_key: r | l | b | d | space | esc | h | none
    per arm (target_mode = per_arm, default):
      /right/target/found, /left/target/found   std_msgs/Bool
      /right/target/pose,  /left/target/pose    geometry_msgs/PoseStamped  (URDF root frame)
    or one shared target for both arms (target_mode = shared):
      /target/found, /target/pose  (give each arm its own *_offset_<side> so they don't collide)
    /obstacles            geometry_msgs/PoseArray     obstacle positions (optional, for your policy)
    /hardware/joint_states      sensor_msgs/JointState   measured joints (hardware node)
 
Outputs
    /hardware/joint_command         JointState   joint targets / gripper (hardware node slews them)
    /hardware/right|left/free_drive Bool         dead-man heartbeat while a free-drive key is held
    ~/state (String), ~/emergency (Bool)         for debugging / other nodes
    service /hardware/enable        SetBool      torque on/off (only used for 'b' = both, torque off)
 
"publish none" = send NO joint command. The hardware node's watchdog (command_timeout_s)
then holds the last commanded pose, which is exactly what 'hold' and 'emerge' want.
 
IK: same model as ik_meshcat.py (LeRobot operational limits, j3 +-45, j1 back-swing cap,
grasp frame = hand_tcp + tool_z along its +z). Targets/EE poses are in the URDF root frame
('world' for v1.urdf). Requires param `urdf_path`.
 
Placeholders you must fill: the 'grab' state, the over_table_* poses, and (optionally) your
own `policy`; without one, 'target found' uses a built-in pre-grasp approach (target +
pregrasp_offset, obstacles ignored).
"""
 
import importlib
import time
from functools import partial
from pathlib import Path
 
 
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
 
 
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
 
# joint 1-7
HOME = {
#     "right": [0.0, 0.5236, 0.0, 1.3963, 0.0, 0.0, 0.0],
#     "left": [0.0, -0.5236, 0.0, 1.3963, 0.0, 0.0, 0.0],
# }
#     "right": [-1.29, 0.0, 0.0, 2.1, -1.5, 0.0, 0.0],
#     "left": [1.29, 0.0, 0.0, 2.1, 1.5, 0.0, 0.0],
# }
    "right": [0.0, 0.0, 0.0, 1.2, 0.0, 0.6, 0.0],
    "left": [0.0, 0.0, 0.0, 1.2, 0.0, -0.6, 0.0],
}
 
#  [0, 0, 0, 1.2, 0, 0.6, 0.0]

OVER_TABLE = {
    "right": [-1.29, 0.0, 0.0, 2.1, 0.0, 0.0, 0.0],
    "left": [1.29, 0.0, 0.0, 2.1, 0.0, 0.0, 0.0],
}
 
#  [0, 0, 0, 1.2, 0, 0.6, 0.0]
OFFSET = 0.1 # stop at this distance from the target (m) before closing the gripper
 
REPO = Path(__file__).resolve().parents[3]
print(f"REPO: {REPO}")
DEFAULT_URDF = REPO / "src/openarm_description/assets/robot/openarm_v1.0/urdf/example/v1.urdf"
print(f"DEFAULT_URDF: {DEFAULT_URDF}")
 
 
class Control(Node):
    def __init__(self):
        super().__init__("control")
 
        # --- parameters --------------------------------------------------------
        self.declare_parameter("arms", "both")                    # right | left | both
        self.declare_parameter("hw_ns", "/hardware")              # hardware node namespace
        self.declare_parameter("key_topic", "/keys")
        self.declare_parameter("control_hz", 30.0)
        self.declare_parameter("key_timeout_s", 0.3)              # no key msg this recent -> 'none'
        self.declare_parameter("initial_state", "zero")
        self.declare_parameter("both_mode", "torque_off")         # torque_off | free_drive_both
        self.declare_parameter("mode", 'r')
        # joint-space waypoints (rad), joints 1..7 per arm. Defaults = ik_meshcat 'ready' pose.
        self.declare_parameter("home_right", HOME["right"])
        self.declare_parameter("home_left", HOME["left"])
        self.declare_parameter("over_table_right", OVER_TABLE["right"])
        self.declare_parameter("over_table_left", OVER_TABLE["left"])
        self.declare_parameter("zero_right", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("zero_left", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("offset_right", HOME["right"])
        self.declare_parameter("offset_left", HOME["left"])
        self.declare_parameter('target_right', HOME["right"])
        self.declare_parameter('target_left', HOME["left"])
        # demo state: the TARGET (grasp frame) per arm, in the URDF root frame. The arm first goes to a
        # stand-off point `reach_offset` m from it. [x, y, z, qx, qy, qz, qw] or [x, y, z, roll, pitch, yaw]
        # (rad); all zeros = not set. Read on every entry into demo, so `ros2 param set` works between runs.
        self.declare_parameter("demo_target_right", DEMO_Target["right"])
        self.declare_parameter("demo_target_left", DEMO_Target["left"])
        self.declare_parameter("demo_ik_iters", 500)              # IK budget for the reachability check
        self.declare_parameter("joint_tol", 0.05)                 # rad: "reached" tolerance
        # end-effector feed + reaching offset
        self.declare_parameter("ee_topic_ns", "/endeffector")     # subscribes <ns>/right/ee_pose, <ns>/left/ee_pose
        self.declare_parameter("ee_pose_timeout_s", 1.0)          # older than this -> fall back to FK
        self.declare_parameter("reach_offset", OFFSET)              # m: stand-off distance from the target
        self.declare_parameter("zero_clear_z", 0.15)              # m: gripper above this z -> over_table first
        self.declare_parameter("gripper_open_timeout_s", 2.0)
        self.declare_parameter("reach_max_retries", 3)            # failed grasps before giving up -> hold
        # target / perception
        self.declare_parameter("target_mode", "per_arm")          # per_arm | shared
        self.declare_parameter("reach_arms", "both")              # right | left | both: arms that grasp
        self.declare_parameter("require_all", True)               # wait until EVERY working arm has a target
        self.declare_parameter("target_found_topic", "/target/found")        # shared mode
        self.declare_parameter("target_pose_topic", "/target/pose")          # shared mode
        for side in SIDES:                                                    # per_arm mode
            self.declare_parameter(f"{side}_target_found_topic", f"/{side}/target/found")
            self.declare_parameter(f"{side}_target_pose_topic", f"/{side}/target/pose")
        self.declare_parameter("obstacles_topic", "/obstacles")
        self.declare_parameter("target_timeout_s", 0.0)           # 0 = found-flag never goes stale
        # IK / reaching
        self.declare_parameter("urdf_path", "")                   # REQUIRED for target found / reach
        self.declare_parameter("tool_z", 0.15)                    # grasp centre past hand_tcp (m)
        self.declare_parameter("j3_range_deg", [-45.0, 45.0])
        self.declare_parameter("j1_back_max_deg", 90.0)
        self.declare_parameter("ik_eps", 1e-3)                    # IK convergence (6D error norm)
        self.declare_parameter("track_orientation", True)         # use the target's orientation
        self.declare_parameter("pregrasp_tol", 0.02)              # m
        for side in SIDES:                                        # m, base frame, added to that arm's target
            self.declare_parameter(f"pregrasp_offset_{side}", [0.0, 0.0, 0.10])
            self.declare_parameter(f"target_offset_{side}", [0.0, 0.0, 0.0])
        self.declare_parameter("reach_step", 0.01)                # m of EE motion per tick
        self.declare_parameter("reach_tol", 0.03)                 # m: "at target"
        self.declare_parameter("rot_tol", 0.15)                   # rad: orientation "at target"
        self.declare_parameter("gripper_close_timeout_s", 2.0)
        self.declare_parameter("policy", "")                      # optional "pkg.module:function"
                                                                  # fn(side, target, obstacles, joints) -> (dict|None, done)
 
        arms = self.get_parameter("arms").value
        self.sides = list(SIDES) if arms == "both" else [arms]
        self.hw = self.get_parameter("hw_ns").value.rstrip("/")
        ra = self.get_parameter("reach_arms").value
        self.work = [s for s in self.sides if ra in ("both", s)]      # arms that go for targets
        if not self.work:
            raise RuntimeError(f"reach_arms '{ra}' selects none of arms {self.sides}")
        self.shared = self.get_parameter("target_mode").value == "shared"
 
        # --- state --------------------------------------------------------------
        self.state = self.get_parameter("initial_state").value
        self.prev_state = "hold"
        self.emerge = False
        self.up_done = False                                      # 'home': over-table stage done
        self.grabbed = {s: False for s in self.sides}
        self.engaged = []                                         # arms taking part in the current approach
        self.demo_goal = None                                     # 'demo': {side: {p, R, joints}} once IK is computed
        self.freestate = None                                     # latched r | l | b while in freedrive
        self.key, self.key_t, self.last_key = "none", float("-inf"), "none"
        self.joint_pos = {}
        self.target = {s: None for s in self.sides}
        self.obstacles = None
        self.found_flag = {s: False for s in self.sides}
        self.found_t = {s: float("-inf") for s in self.sides}
        self.ee_pose = {s: None for s in self.sides}              # latest <ns>/<side>/ee_pose
        self.ee_t = {s: float("-inf") for s in self.sides}
        self.zero_phase = None                                    # 'zero': "up" (via over_table) | "down"
        self.reach_phase = {s: "open" for s in self.sides}        # open | approach | close | check | done
        self.phase_since = {s: None for s in self.sides}
        self.reach_tries = {s: 0 for s in self.sides}
        self.reach_goal = {s: None for s in self.sides}           # 'reach'/approach: {joints, p} solved once per approach
        self.warned = set()
        self.prev_offset_pos = None
        # torque bookkeeping (only touched by the 'b' free-drive path)
        self.torque_state = None                                  # False once WE turned it off
        self.torque_target = None                                 # value we still want to apply
        self.torque_pending = False
        self.torque_last_try = float("-inf")
 
        self.pin = None
        self._load_ik()
        self.policy_fn = self._load_policy(self.get_parameter("policy").value)
        if self._pose("over_table") == self._pose("home"):
            self.get_logger().warn("over_table_* equals home_*: the 'move upward' stage is a no-op. "
                                   "Set over_table_right/left to a pose clear of the table.")
 
        # --- ROS interfaces -------------------------------------------------------
        self.create_subscription(String, self.get_parameter("key_topic").value, self.on_key, 10)
        if self.shared:                                                    # one target feeds every working arm
            self.create_subscription(Bool, self.get_parameter("target_found_topic").value,
                                     lambda m: [self.on_found(s, m) for s in self.work], 10)
            self.create_subscription(PoseStamped, self.get_parameter("target_pose_topic").value,
                                     lambda m: [self.on_target(s, m) for s in self.work], 10)
        else:                                                              # one target per arm
            for s in self.work:
                self.create_subscription(Bool, f"grasppoint/{s}/target_found",
                                         lambda m, s=s: self.on_found(s, m), 10)
                self.create_subscription(PoseStamped, f"grasppoint/{s}/target_pose",
                                         lambda m, s=s: self.on_target(s, m), 10)
        self.create_subscription(PoseArray, self.get_parameter("obstacles_topic").value,
                                 self.on_obstacles, 10)
        self.create_subscription(JointState, f"{self.hw}/joint_states", self.on_joints, 10)
        ns = self.get_parameter("ee_topic_ns").value.rstrip("/")
        for s in self.sides:                                               # gripper pose of each arm
            self.create_subscription(PoseStamped, f"{ns}/{s}/ee_pose",
                                     lambda m, s=s: self.on_ee(s, m), 10)
 
        self.pub_cmd = self.create_publisher(JointState, f"{self.hw}/joint_command", 10)
        self.pub_free = {s: self.create_publisher(Bool, f"{self.hw}/{s}/free_drive", 10)
                         for s in self.sides}
        self.pub_state = self.create_publisher(String, "~/state", 10)
        self.pub_emerge = self.create_publisher(Bool, "~/emergency", 10)
        self.enable_cli = self.create_client(SetBool, f"{self.hw}/enable")
 
        self.create_timer(1.0 / self.get_parameter("control_hz").value, self.tick)
        self.get_logger().info(f"control ready, arms={self.sides}, working arms={self.work}, "
                               f"targets={'shared' if self.shared else 'per arm'}, "
                               f"state='{self.state}', IK={'on' if self.pin else 'OFF'}")
 
    # ======================================================================
    # input callbacks (just cache)
    # ======================================================================
    def on_key(self, msg: String):
        self.key, self.key_t = msg.data, time.perf_counter()
 
    def on_found(self, side, msg: Bool):
        self.found_flag[side], self.found_t[side] = bool(msg.data), time.perf_counter()
 
    def on_target(self, side, msg: PoseStamped):
        self.target[side] = msg                              # keep the PoseStamped (default_policy/_target_pos need it)
 
    def on_obstacles(self, msg: PoseArray):
        self.obstacles = msg
 
    def on_joints(self, msg: JointState):
        self.joint_pos.update(zip(msg.name, msg.position))
 
    def on_ee(self, side, msg: PoseStamped):
        self.ee_pose[side], self.ee_t[side] = msg, time.perf_counter()
 
    def ee_pos(self, side):
        """Gripper position (base frame): the subscribed ee_pose if fresh, else FK of the measured joints."""
        msg = self.ee_pose[side]
        if msg is not None and time.perf_counter() - self.ee_t[side] < self.get_parameter("ee_pose_timeout_s").value:
            p = msg.pose.position
            return np.array([p.x, p.y, p.z])
        if self.pin is not None:
            q = self.q_measured(side)
            if q is not None:
                self.pin.framesForwardKinematics(self.model, self.pdata, q)
                return np.array(self.pdata.oMf[self.ee_id[side]].translation)
        return None
 
    # ======================================================================
    # MAIN CALLBACK  (= your pseudocode)
    # ======================================================================
    def tick(self):
        now = time.perf_counter()
 
        # get key
        key = self.current_key(now)
        space_edge = key == "space" and self.last_key != "space"
        esc_edge = key == "esc" and self.last_key != "esc"
        # d_edge = key == "d" and self.last_key != "d"
        self.last_key = key
 
        # if key = r/l/b: state = 'freedrive'   (never while in emergency)
        if key in FREE_KEYS and self.state not in ("freedrive", "emerge"):
            self.set_state("freedrive")

        mode = self.get_parameter("mode").value
        # if key = d: home -> demo   ('hold' counts: that is where 'home' ends once the pose is reached)
        if mode == 'd' and self.state == "hold":
            self.set_state("demo")
 
        # if key = space: remember where we were, go to 'emerge'
        if space_edge and self.state != "emerge":
            self.prev_state = "hold" if self.state == "freedrive" else self.state
            self.set_state("emerge")
            space_edge = False                  # this press was consumed entering emerge
 
        # get target-found (per arm)
        found = {s: self.target_is_found(now, s) for s in self.sides}
 
        # switch state
        s = self.state
        if s == "home":
            self.st_home()
        elif s == "hold":
            self.st_hold(found)
        elif s == "freedrive":
            self.st_freedrive(key)
        elif s == "target found":
            self.st_target_found(found)
        elif s == "reach":
            self.st_reach()
        elif s == "grab":
            self.st_grab()
        elif s == "emerge":
            self.st_emerge(space_edge, esc_edge)
        elif s == "zero":
            self.st_zero(key)
        elif s == "demo":
            self.st_demo()
        else:
            self.get_logger().error(f"unknown state {s!r}, going to 'hold'", throttle_duration_sec=2.0)
            self.set_state("hold")
 
        self._service_tick(now)
        self.pub_emerge.publish(Bool(data=self.emerge))
 
    # ======================================================================
    # states
    # ======================================================================
    def st_home(self):
        # up = not done; first raise to the over-table pose, then go home.
        over, home = self._pose("over_table"), self._pose("home")
        # print("Up done. {}", self.up_done)                              # up = done
        if not self.up_done:
            if not self.reached(over):
                self.send_joints(over)                       # publish move upward
                return
            self.up_done = True
            # print("Up done. {}", self.up_done)                              # up = done
        if not self.reached(home):
            self.send_joints(home)                           # publish move to home
            return
        self.set_state("hold")                               # at home -> hold, publish none
 
    def st_zero(self, key):
        self.up_done = False
        over, zero = self._pose("over_table"), self._pose("zero")
        if self.zero_phase is None:                          # first tick in 'zero': check the gripper height
            zs = []
            for a in self.sides:
                p = self.ee_pos(a)
                if p is None:
                    self._warn_once("zero_ee", "zero: waiting for the end-effector pose / joint states.")
                    return
                zs.append(p[2])
            clear = self.get_parameter("zero_clear_z").value
            # over z = 0.15 -> go to over_table first, otherwise straight to zero. Decided ONCE here: the
            # zero pose itself is below 0.15, so re-checking every tick would bounce back to over_table.
            self.zero_phase = "up" if max(zs) > clear else "down"
            self.get_logger().info(f"zero: gripper z max {max(zs):.3f} m -> "
                                   f"{'over_table first' if self.zero_phase == 'up' else 'straight to zero'}")
        if self.zero_phase == "up":
            if not self.reached(over):
                self.send_joints(over)                       # publish move upward
                return
            self.zero_phase = "down"
        if not self.reached(zero):
            self.send_joints(zero)                           # publish move to zero
            return
        if key == "h":
            self.set_state("home")
 
 
    def _cal_offset(self, p_t, R_t):
        """Point `reach_offset` m back from the target along its approach (z) axis."""
        offset = float(self.get_parameter("reach_offset").value)
        return p_t - offset * R_t[:, 2]
 
    def compute_ik(self, side, target, max_iters=500):
        """IK for one arm from the measured joints.
 
        target = (position [x, y, z], rotation 3x3) in the base frame.
        Returns None when IK cannot run yet (no model / invalid arm / measured joints missing: just wait),
        otherwise (q_full, converged, error_norm, seven_joint_angles_rad). A target that cannot be
        reached comes back with converged=False (the caller decides what to do), never as None."""
        if self.pin is None:
            self._warn_once("noik", "IK unavailable (set urdf_path and fix the pinocchio import).")
            return None
        if side not in SIDES or target is None:
            self.get_logger().error(f"compute_ik: bad arm {side!r} or no target.")
            return None
        q = self.q_measured(side)
        if q is None:
            return None                                      # waiting for measured joints
        p, R = target
        goal = self.pin.SE3(np.asarray(R, dtype=float), np.asarray(p, dtype=float))
        q_sol, ok, err = self.solve_ik(side, q, goal, max_iters=max_iters)
        return q_sol, ok, err, [float(q_sol[iq]) for iq in self.q_idx[side]]
 
    def _set_offset_param(self, side, rad):
        """Mirror the solved target joints into parameter offset_<side> (readable with `ros2 param get`)."""
        try:
            self.set_parameters([Parameter(f"offset_{side}", Parameter.Type.DOUBLE_ARRAY,
                                           [float(v) for v in rad])])
        except Exception as e:                               # noqa: BLE001
            self.get_logger().warn(f"could not set offset_{side}: {e!r}")
 
    def st_demo(self):
        # check library
        if self.pin is None:
            self.get_logger().error("demo: IK unavailable (urdf_path / pinocchio), back to 'hold'.")
            self.set_state("hold")
            return
        if not self.get_parameter("track_orientation").value:
            self._warn_once("demo_orient", "demo: track_orientation is False, so 'reach' will ignore "
                                           "the demo orientation. Set -p track_orientation:=true.")
 
        # if stand-off joints not computed: compute IK for the point `reach_offset` m back from the target
        # along the target's approach (z) axis
        if self.demo_goal is None:
            iters = int(self.get_parameter("demo_ik_iters").value)
            goals = {}
            for a in self.work:
                try:
                    tgt = self._demo_target(a)               # (position, rotation), None if not set
                except ValueError as e:
                    self.get_logger().error(f"demo: {e}")
                    self.set_state("hold")                   # break
                    return
                if tgt is None:
                    continue
                p_t, R_t = tgt
                p_stand = self._cal_offset(p_t, R_t)
                res = self.compute_ik(a, (p_stand, R_t), max_iters=iters)
                if res is None:
                    return                                   # waiting for the measured joints
                q_sol, ok, err, rad = res
                if not ok:                                   # if stand-off point cannot be reached
                    self._log_unreachable(a, p_stand, q_sol, err)
                    self.set_state("hold")                   # break
                    return
                goals[a] = {"target": (p_t, R_t), "stand": p_stand, "rad": rad,
                            "joints": {f"openarm_{a}_joint{i + 1}": float(q_sol[iq])
                                       for i, iq in enumerate(self.q_idx[a])}}
                self.get_logger().info(f"demo: {a} target {np.round(p_t, 3).tolist()}, stand-off "
                                       f"{np.round(p_stand, 3).tolist()} -> joints (rad) "
                                       f"{[round(v, 3) for v in rad]}")
            if not goals:
                self.get_logger().warn("demo: demo_target_right / demo_target_left are not set "
                                       "(all zeros), back to 'hold'.")
                self.set_state("hold")
                return
            for a, g in goals.items():
                self._set_offset_param(a, g["rad"])
            self.demo_goal = goals
 
        cmd = {}                                             # stand-off joints of the arms in this demo only
        for g in self.demo_goal.values():
            cmd.update(g["joints"])
        self.prev_offset_pos = cmd
        # if not reach stand-off joints: pub(joint command)
        if not self.reached(cmd):
            self.send_joints(cmd)
            return
 
        # else: state = 'reach'  (the demo target becomes that arm's target)
        for a, g in self.demo_goal.items():
            off = np.array(self.get_parameter(f"target_offset_{a}").value)
            self.target[a] = self._make_target(g["target"][0] - off, g["target"][1])
            self.grabbed[a] = False
        self.engaged = list(self.demo_goal)
        # self.get_logger().info(f"Previous state: {self.prev_state}")                        
        self.set_state("reach")
 
    def _log_unreachable(self, side, p, q, err):
        """Say which joints of `side` stopped at a limit in the closest IK solution."""
        lo, hi = self.model.lowerPositionLimit, self.model.upperPositionLimit
        tol = 1e-3
        stuck = []
        for i, iq in enumerate(self.q_idx[side], start=1):
            if q[iq] <= lo[iq] + tol:
                stuck.append(f"joint{i} at lower limit ({np.rad2deg(lo[iq]):.0f} deg)")
            elif q[iq] >= hi[iq] - tol:
                stuck.append(f"joint{i} at upper limit ({np.rad2deg(hi[iq]):.0f} deg)")
        closest = [round(float(np.rad2deg(q[iq])), 1) for iq in self.q_idx[side]]
        why = ("joints that cannot go further: " + ", ".join(stuck)) if stuck else \
              "no joint is at a limit, so the pose is out of reach or near a singularity"
        self.get_logger().error(f"IK: {side} arm cannot reach {np.round(p, 3).tolist()} "
                                f"(IK error {err:.3f}); {why}. Closest joints (deg) {closest}. "
                                f"Back to 'hold'.")
 
    def st_hold(self, found):
        # publish none
        pending = [a for a in self.work if not self.grabbed[a]]
        ready = [a for a in pending if found[a]]
        if ready and (not self.get_parameter("require_all").value or len(ready) == len(pending)):
            self.engaged = ready                             # these arms approach TOGETHER
            self.set_state("target found")
 
    def st_freedrive(self, key):
        if not self.up_done:
            self.up_done = True # in case zero -> freedrive state
        if self.freestate is None:                           # first tick: latch which key started it
            if key not in FREE_KEYS:
                self.set_state("hold")                       # nothing held -> nothing to do
                return
            self.freestate = key
            if key == "b" and self.get_parameter("both_mode").value == "torque_off":
                self.torque_target = False                   # publish /torque off service
                self.get_logger().warn("BOTH arms: torque OFF requested, they will go LIMP. "
                                       "Support them.")
        if key != self.freestate:                            # key released (or changed)
            self.set_state("hold")                           # _end_freedrive: stop, torque back on
            return
        if self.freestate == "b" and self.get_parameter("both_mode").value == "torque_off":
            return                                           # torque is off, nothing to publish
        for side in self._free_sides(self.freestate):        # publish /right|/left/freedrive (dead-man)
            self.pub_free[side].publish(Bool(data=True))
 
    def st_target_found(self, found):
        if not self.engaged or any(not found[a] or self.target[a] is None for a in self.engaged):
            self.set_state("home")                           # an engaged target is gone -> both arms home
            return
        cmd, all_done = {}, True
        for a in self.engaged:                               # every engaged arm steps on every tick
            if self.policy_fn is not None:                   # joint = policy(target, obstacle, jointState)
                c, done = self.policy_fn(a, self.target[a], self.obstacles, dict(self.joint_pos))
            else:                                            # built-in: IK to a pre-grasp pose
                c, done = self.default_policy(a)
            if c:
                cmd.update(c)
            all_done = all_done and bool(done)
        if cmd:
            self.send_joints(cmd)                            # ONE message, both arms
        if all_done:                                         # policy-said-done (all engaged arms)
            self.set_state("reach")
 
    def st_reach(self):
        if not self.engaged:
            self.set_state("hold")
            return
        now = time.perf_counter()
        cmd = {}
        for a in self.engaged:                               # every engaged arm runs its own phase
            phase = self.reach_phase[a]
            if self.phase_since[a] is None:
                self.phase_since[a] = now
            waited = now - self.phase_since[a]
            g = self.joint_pos.get(f"openarm_{a}_gripper")   # measured openness: 1 = open, 0 = closed
 
            if phase == "open":                              # open gripper
                cmd[f"openarm_{a}_gripper"] = 1.0
                timeout = self.get_parameter("gripper_open_timeout_s").value
                if (g is not None and g > 0.9) or waited > timeout:      # if gripper open
                    self._reach_to(a, "approach")
 
            elif phase == "approach":                        # move toward target (offset -> 0)
                goal = self.reach_goal[a]
                if goal is None:                             # solve IK for the target ONCE per approach
                    tgt = self.target[a]
                    if tgt is None:
                        self._warn_once(f"reach_target_{a}", f"reach: no target pose for the {a} arm.")
                        continue
                    p_goal = self._target_pos(tgt) + np.array(self.get_parameter(f"target_offset_{a}").value)
                    iters = int(self.get_parameter("demo_ik_iters").value)
                    res = self.compute_ik(a, (p_goal, self._target_rot(tgt)), max_iters=iters)
                    if res is None:
                        continue                             # waiting for the measured joints
                    q_sol, ok, err, rad = res
                    if not ok:                               # target itself cannot be reached
                        self._log_unreachable(a, p_goal, q_sol, err)
                        self.set_state("hold")               # break
                        return
                    goal = {"p": p_goal,
                            "joints": {f"openarm_{a}_joint{i + 1}": float(q_sol[iq])
                                       for i, iq in enumerate(self.q_idx[a])}}
                    self.reach_goal[a] = goal
                    self._set_offset_param(a, rad)
                ee = self.ee_pos(a)
                at_goal = (self.reached(goal["joints"]) and ee is not None
                           and float(np.linalg.norm(ee - goal["p"])) <= self.get_parameter("reach_tol").value)
                if at_goal:                                  # joints AND gripper position are there
                    self._reach_to(a, "close")
                else:
                    cmd.update(goal["joints"])               # keep commanding the target joints
 
            elif phase == "close":                           # close gripper
                # print('close')
                cmd[f"openarm_{a}_gripper"] = 0.0
                timeout = self.get_parameter("gripper_close_timeout_s").value
                if (g is not None and g < 0.1) or waited > timeout:
                    self._reach_to(a, "check")
 
            elif phase == "check":                           # check grasp
                if self.check_grasp(a):                      # if grasp success -> counts as done
                    self._reach_to(a, "done")
                else:                                        # else: open gripper, retry
                    self.reach_tries[a] += 1
                    if self.reach_tries[a] > self.get_parameter("reach_max_retries").value:
                        self.get_logger().error(f"reach: {a} grasp failed {self.reach_tries[a]} times, "
                                                f"giving up -> 'hold'.")
                        self.set_state("hold")
                        return
                    self.get_logger().warn(f"reach: {a} grasp failed, retry {self.reach_tries[a]}.")
                    self._reach_to(a, "open")
        if cmd:
            self.send_joints(cmd)                            # ONE message, both arms
        if all(self.reach_phase[a] == "done" for a in self.engaged):
            self.set_state("grab")                           # grasp success on every arm
 
    def _reach_to(self, side, phase):
        self.reach_phase[side], self.phase_since[side] = phase, None
        if phase in ("open", "approach"):
            self.reach_goal[side] = None                     # re-solve IK from the current pose
        self.get_logger().info(f"reach offset target at {self.ee_pose[side].pose.position if self.ee_pose[side] else 'unknown'}: ")
        self.get_logger().info(f"reach: {side} -> {phase}")
 
    def check_grasp(self, side):
        # TODO (to be done): decide whether an object is really in the gripper, e.g. the measured opening
        # (fully closed = missed), motor current, or vision. Always succeeds for now.
        return True
 
    def st_grab(self):
        # _TBD_ : lift / verify grasp / place ... For now just hold and remember it.
        for a in self.engaged:
            self.grabbed[a] = True
        self._warn_once("grab", "state 'grab' is TBD: holding. Space then ESC sends it home.")
 
    def st_emerge(self, space_edge, esc_edge):
        if space_edge:                                       # space again: resume
            self.emerge = False
            self.set_state(self.prev_state)
        elif esc_edge:                                       # ESC: abort to home
            self.emerge = False
            self.set_state("zero")
        else:
            self.emerge = True
            if self.prev_state == "grab":
                cmd = self.prev_offset_pos
                cmd["openarm_right_gripper"] = 1.0
                cmd["openarm_left_gripper"] = 1.0
                self.send_joints(cmd)  # release grippers before going home
                # print(self.joint_pos)
                # read_gripper = self.joint_pos.get("openarm_right_gripper")
                if self.reached(cmd):
                    self.set_state("zero")                           # hold: just keep the current pose
        # publish none (hardware node holds when commands stop)
 
    # ======================================================================
    # IK (Pinocchio)
    # ======================================================================
    def _load_ik(self):
        urdf = self.get_parameter("urdf_path").value
        if not urdf:
            urdf = DEFAULT_URDF
        urdf = str(urdf)
        if not Path(urdf).exists():
            self.get_logger().warn(f"URDF file not found: {urdf}")
            return
        try:
            import pinocchio as pin
        except Exception as e:                               # noqa: BLE001
            self.get_logger().error(f"cannot import pinocchio ({e!r}): IK disabled.")
            return
        model = pin.buildModelFromUrdf(urdf)
 
        def clamp(name, lo_deg, hi_deg):
            if model.existJointName(name):
                iq = model.joints[model.getJointId(name)].idx_q
                model.lowerPositionLimit[iq] = np.deg2rad(lo_deg)
                model.upperPositionLimit[iq] = np.deg2rad(hi_deg)
 
        j3 = self.get_parameter("j3_range_deg").value
        j1_back = self.get_parameter("j1_back_max_deg").value
        for side in SIDES:
            for j, (lo, hi) in OP_LIMITS[side].items():
                clamp(f"openarm_{side}_joint{j}", lo, hi)
            clamp(f"openarm_{side}_joint3", j3[0], j3[1])
            name = f"openarm_{side}_joint1"                  # cap the wide (back-swing) side
            iq = model.joints[model.getJointId(name)].idx_q
            lo, hi, bm = model.lowerPositionLimit[iq], model.upperPositionLimit[iq], np.deg2rad(j1_back)
            if abs(hi) >= abs(lo):
                model.upperPositionLimit[iq] = min(hi, bm)
            else:
                model.lowerPositionLimit[iq] = max(lo, -bm)
 
        tool_z = self.get_parameter("tool_z").value
        self.ee_id = {}
        for side, hand in TIP.items():
            hid = model.getFrameId(hand)
            hf = model.frames[hid]
            placement = hf.placement * pin.SE3(np.eye(3), np.array([0.0, 0.0, tool_z]))
            model.addFrame(pin.Frame(f"openarm_{side}_grasp", hf.parentJoint, hid, placement,
                                     pin.FrameType.OP_FRAME))
            self.ee_id[side] = model.getFrameId(f"openarm_{side}_grasp")
 
        self.model, self.pdata, self.pin = model, model.createData(), pin
        self.base_frame = model.frames[1].name
        self.q_idx = {side: [model.joints[model.getJointId(f"openarm_{side}_joint{i}")].idx_q
                             for i in range(1, 8)] for side in SIDES}
        self.get_logger().info(f"IK model loaded (nq={model.nq}), base frame '{self.base_frame}'.")
 
    def q_measured(self, side):
        """Full-model q from measured joints (other arm neutral); None until `side` is complete."""
        names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
        if not all(n in self.joint_pos for n in names):
            self._warn_once(f"nojoints_{side}", f"waiting for measured joints of the {side} arm.")
            return None
        q = self.pin.neutral(self.model)
        for n, iq in zip(names, self.q_idx[side]):
            q[iq] = self.joint_pos[n]
        return q
 
    def solve_ik(self, side, q_seed, goal, max_iters=200, dt=0.3, damp=1e-6):
        """Damped least squares to SE3 `goal` (same algorithm as ik_meshcat.solve_ik)."""
        pin, model, data = self.pin, self.model, self.pdata
        eps = self.get_parameter("ik_eps").value
        fid = self.ee_id[side]
        lo, hi = model.lowerPositionLimit, model.upperPositionLimit
        q = q_seed.copy()
        err = np.full(6, np.inf)
        for _ in range(max_iters):
            pin.framesForwardKinematics(model, data, q)
            err = pin.log6(data.oMf[fid].actInv(goal)).vector
            if np.linalg.norm(err) < eps:
                break
            J = pin.computeFrameJacobian(model, data, q, fid, pin.LOCAL)
            v = J.T @ np.linalg.solve(J @ J.T + damp * np.eye(6), err)
            q = np.clip(pin.integrate(model, q, v * dt), lo, hi)
        return q, bool(np.linalg.norm(err) < eps), float(np.linalg.norm(err))
 
    def step_toward(self, side, goal_p, goal_R):
        """One bounded Cartesian step of `side`'s grasp frame toward (goal_p, goal_R).
 
        Returns (joint_cmd | None, dist_m, rot_err_rad); dist is None when IK is unusable."""
        if self.pin is None:
            self._warn_once("noik", "IK unavailable (set urdf_path and fix the pinocchio import).")
            return None, None, None
        q = self.q_measured(side)
        if q is None:
            return None, None, None
        pin = self.pin
        pin.framesForwardKinematics(self.model, self.pdata, q)
        cur = self.pdata.oMf[self.ee_id[side]]
        err = goal_p - cur.translation
        dist = float(np.linalg.norm(err))
        R_goal = goal_R if self.get_parameter("track_orientation").value else cur.rotation
        rot_err = float(np.linalg.norm(pin.log3(cur.rotation.T @ R_goal)))
 
        frac = min(1.0, self.get_parameter("reach_step").value / max(dist, 1e-9))
        R_next = pin.Quaternion(cur.rotation).slerp(frac, pin.Quaternion(R_goal)).toRotationMatrix()
        waypoint = pin.SE3(R_next, cur.translation + err * frac)
        q_sol, ok, e = self.solve_ik(side, q, waypoint)
        if not ok:
            self.get_logger().warn(f"{side}: IK did not converge (err {e:.4f}); holding.",
                                   throttle_duration_sec=1.0)
            return None, dist, rot_err
        cmd = {f"openarm_{side}_joint{i + 1}": float(q_sol[iq])
               for i, iq in enumerate(self.q_idx[side])}
        return cmd, dist, rot_err
 
    def default_policy(self, side):
        """Built-in 'target found' policy for one arm: IK-step to target + pregrasp_offset.
        Ignores obstacles and the other arm."""
        tgt = self.target[side]
        goal_p = self._target_pos(tgt) + np.array(self.get_parameter(f"pregrasp_offset_{side}").value)
        cmd, dist, rot_err = self.step_toward(side, goal_p, self._target_rot(tgt))
        done = (dist is not None and dist <= self.get_parameter("pregrasp_tol").value
                and rot_err <= self.get_parameter("rot_tol").value)
        return cmd, done
 
    def _target_pos(self, msg):
        self._check_frame(msg)
        p = msg.pose.position
        return np.array([p.x, p.y, p.z])
 
    def _target_rot(self, msg):
        o = msg.pose.orientation
        return self.pin.Quaternion(o.w, o.x, o.y, o.z).normalized().toRotationMatrix() \
            if self.pin else np.eye(3)
 
    def _demo_target(self, side):
        """demo_target_<side> -> (position, rotation) in the base frame, or None when unset."""
        v = [float(x) for x in self.get_parameter(f"demo_target_{side}").value]
        if not any(v):
            return None
        if len(v) == 6:                                      # x y z roll pitch yaw (rad)
            R = self.pin.rpy.rpyToMatrix(v[3], v[4], v[5])
        elif len(v) == 7:                                    # x y z qx qy qz qw
            R = self.pin.Quaternion(v[6], v[3], v[4], v[5]).normalized().toRotationMatrix()
            # print(f"demo_target_{side} quaternion: ", v[3:7])
            # print(f"rotation matrix: ", R)
        else:
            raise ValueError(f"demo_target_{side} needs 6 (xyz+rpy) or 7 (xyz+quaternion) values, "
                             f"got {len(v)}")
        return np.array(v[:3]), R
 
    def _make_target(self, p, R):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(x) for x in p)
        q = self.pin.Quaternion(R).normalized()
        msg.pose.orientation.x, msg.pose.orientation.y = float(q.x), float(q.y)
        msg.pose.orientation.z, msg.pose.orientation.w = float(q.z), float(q.w)
        return msg
 
    def _check_frame(self, msg):
        fid = msg.header.frame_id
        if self.pin and fid and fid != self.base_frame:
            self._warn_once("frame", f"target frame_id '{fid}' != IK base frame '{self.base_frame}': "
                                     f"poses are used as-is, transform them first (tf) if they differ.")
 
    # ======================================================================
    # state bookkeeping
    # ======================================================================
    def set_state(self, new):
        old = self.state
        if new == old:
            return
        if old == "freedrive":
            self._end_freedrive()
        # if new == "home":
        #     self.up_done = 
        if new == "demo":
            self.demo_goal = None                            # recompute IK every time demo is entered
        if new == "zero":
            self.zero_phase = None                           # decide again (over z = 0.15?) on entry
        if new == "reach":
            self.reach_phase = {a: "open" for a in self.sides}
            self.phase_since = {a: None for a in self.sides}
            self.reach_tries = {a: 0 for a in self.sides}
            self.reach_goal = {a: None for a in self.sides}
 
        self.state = new
        self.get_logger().info(f"state: {old} -> {new}")
        self.pub_state.publish(String(data=new))
 
    def _end_freedrive(self):
        for side in self._free_sides(self.freestate):
            self.pub_free[side].publish(Bool(data=False))    # release: hardware holds current pose
        if self.torque_state is False or self.torque_target is False:
            self.torque_target = True                        # publish /torque on service
        self.freestate = None
 
    def _free_sides(self, key):
        want = {"r": ["right"], "l": ["left"], "b": list(SIDES)}.get(key, [])
        return [s for s in want if s in self.sides]
 
    # ======================================================================
    # torque service (async, retried; only used by the 'b' torque-off path)
    # ======================================================================
    def _service_tick(self, now):
        if self.torque_target is None or self.torque_pending:
            return
        if self.torque_state == self.torque_target:
            self.torque_target = None
            return
        if now - self.torque_last_try < 2.0:
            return
        if not self.enable_cli.service_is_ready():
            self.get_logger().warn(f"{self.hw}/enable not available", throttle_duration_sec=2.0)
            return
        self.torque_last_try = now
        self.torque_pending = True
        value = bool(self.torque_target)
        fut = self.enable_cli.call_async(SetBool.Request(data=value))
        fut.add_done_callback(partial(self._on_enable_done, value))
 
    def _on_enable_done(self, value, fut):
        self.torque_pending = False
        try:
            res = fut.result()
        except Exception as e:                               # noqa: BLE001
            self.get_logger().error(f"enable({value}) call failed: {e!r}")
            return
        if not res.success:
            self.get_logger().error(f"enable({value}) refused: {res.message} (will retry)")
            return
        if not value and "already" in res.message:           # it was off before we asked
            self.get_logger().warn("torque was already off; will not turn it on afterwards.")
            self.torque_state, self.torque_target = None, None
            return
        self.torque_state = value
        if not value and self.freestate != "b":              # key already released while it was pending
            self.torque_target = True
        self.get_logger().info(f"torque {'ON' if value else 'OFF'}")
 
    # ======================================================================
    # helpers
    # ======================================================================
    def current_key(self, now):
        if now - self.key_t > self.get_parameter("key_timeout_s").value:
            return "none"                                    # dead keyboard node == released
        return self.key
 
    def target_is_found(self, now, side):
        timeout = self.get_parameter("target_timeout_s").value
        return self.found_flag[side] and (timeout <= 0.0 or now - self.found_t[side] < timeout)
 
    def _pose(self, kind):
        """{joint name: rad} for every selected arm; kind = 'home' | 'over_table'."""
        out = {}
        for side in self.sides:
            vals = self.get_parameter(f"{kind}_{side}").value
            for i, v in enumerate(vals, start=1):
                if i > 7:
                    out[f"openarm_{side}_gripper"] = float(v)
                else:
                    out[f"openarm_{side}_joint{i}"] = float(v)
        return out

    def _rpose(self, joint_dict):
        """Return joint values as a list, preserving joint order."""
        return [
            float(v)
            for k, v in joint_dict.items()
            if k.startswith("openarm_")
        ]
 
    def reached(self, target):
        tol = self.get_parameter("joint_tol").value
        for name, want in target.items():
            have = self.joint_pos.get(name)
            if have is None or abs(have - want) > tol:
                return False
        return True
 
    def send_joints(self, target):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(target.keys())
        msg.position = [float(v) for v in target.values()]
        self.pub_cmd.publish(msg)
 
    def send_gripper(self, arm, openness):
        self.send_joints({f"openarm_{arm}_gripper": float(openness)})
 
    def _load_policy(self, spec):
        """spec 'pkg.module:function' -> callable(target, obstacles, joints) -> (dict|None, done)."""
        if not spec:
            return None
        mod, _, fn = spec.partition(":")
        return getattr(importlib.import_module(mod), fn)
 
    def _warn_once(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.get_logger().warn(text)
 
 
def main(args=None):
    rclpy.init(args=args)
    node = Control()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for s in node.sides:                                 # leave the arms holding, not free
            try:
                node.pub_free[s].publish(Bool(data=False))
            except Exception:                                # noqa: BLE001
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == "__main__":
    main()
 