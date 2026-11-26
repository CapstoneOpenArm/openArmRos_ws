#!/usr/bin/env python3
"""OpenArm task state machine (home / hold / freedrive / target found / reach / grab / emerge / zero / demo).

`tick()` is the single main callback; it is your pseudocode, one `switch` per tick.
Targets arrive as geometry_msgs/PoseStamped; the node solves IK itself (Pinocchio) and
publishes JOINT commands straight to the hardware node.

Both arms work AT THE SAME TIME: 'target found' and 'reach' step every engaged arm on each
tick and publish ONE joint command carrying both arms. The state machine is global (one
state); it advances when ALL engaged arms are done, and any engaged arm losing its target
sends both arms home.

RUN MODES (parameter `mode`, change live with `ros2 param set /control mode IK`):
  d   in 'hold' wait `demo_wait_s` for a reported target. None came -> go to the demo pose
      (demo_target_right / demo_target_left) by IK, otherwise go to the reported target by IK.
  IK  go to the reported target by IK, only when a target is found.
  RL  go to the reported target with the RL policy (`policy` = "pkg.module:function"), only when found.
All modes first go to a stand-off point `reach_offset` m back along the target's approach axis
('target found'), then 'reach' closes in and grasps. New modes: see MODES in package/control_config.py.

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

import time

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .package.control_config import FREE_KEYS, SIDES, declare_parameters
from .package.control_io import IOMixin
from .package.control_ik import IKMixin
from .package.control_modes import ModeMixin
from .package.control_states import BasicStatesMixin
from .package.control_task import TaskStatesMixin
from .package.control_torque import TorqueMixin


class Control(IOMixin, TorqueMixin, IKMixin, ModeMixin, BasicStatesMixin, TaskStatesMixin, Node):
    """The node: ROS wiring, the `tick()` state machine and `set_state()`.

    Everything else lives in mixins, one file each, in the package/ folder:
      control_config.py   constants + parameters      control_io.py      callbacks + small helpers
      control_ik.py       Pinocchio IK + targets      control_torque.py  free-drive release + torque service
      control_states.py   home / zero / hold / freedrive / grab / emerge
      control_task.py     demo / target found / reach (the grasping task)
    """

    def __init__(self):
        super().__init__("control")

        declare_parameters(self)                                  # see control_config.py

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
        self.stand_goal = {s: None for s in self.sides}           # 'target found': stand-off joints, solved once per entry
        self.target_src = {s: None for s in self.sides}           # "perception" | "demo" (who set self.target[side])
        self.hold_since = time.perf_counter()                     # mode 'd': when the wait for a target began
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
        for s in self.work:
            self.set_max_joint_speed(30.0, s)
            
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
        else:
            self.get_logger().error(f"unknown state {s!r}, going to 'hold'", throttle_duration_sec=2.0)
            self.set_state("hold")

        self._service_tick(now)
        self.pub_emerge.publish(Bool(data=self.emerge))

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
        if new == "hold":
            self.hold_since = time.perf_counter()            # mode 'd': the wait for a target starts now
        if new == "target found":
            self.stand_goal = {a: None for a in self.sides}  # re-solve the stand-off IK on every entry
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
