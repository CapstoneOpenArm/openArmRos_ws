#!/usr/bin/env python3
"""ROS 2 hardware bridge: JointState (rad) -> OpenArm follower (LeRobot, deg).

Extracted from ik_meshcat.py. All IK / Quest / MeshCat code is gone; this node only
owns the CAN bus and the "send action" path:

    sub  ~/joint_command   sensor_msgs/JointState   (URDF radians, see naming below)
    pub  ~/joint_states    sensor_msgs/JointState   (MEASURED, URDF radians)
    srv  ~/enable          std_srvs/SetBool         (True = torque ON, False = OFF)

Joint naming (same as the URDF):
    openarm_{right,left}_joint1 .. joint7   position in radians
    openarm_{right,left}_gripper            position = OPENNESS in [0, 1]  (1 = open)

Safety behaviour carried over from the original script:
  * Nothing is sent and torque stays OFF until you call ~/enable.
  * Zero-safe: connect(calibrate=False) and refuses if a calibration file exists
    (connect() would otherwise re-mark the Damiao zero with 0xFE).
  * Seeds from the real pose, retrying the cold-bus all-zero cache read, so the
    arm never snaps to the singular straight-down config.
  * Per-joint slew limit (deg/s) and gripper slew limit.
  * Command watchdog: if commands stop, the arm holds its last commanded pose.
  * Torque is disabled on shutdown.

Run:
    ros2 run <your_pkg> openarm_hw_node --ros-args \
        -p right_port:=can0 -p left_port:=can1 -p arms:=both
    ros2 service call /openarm_hw/enable std_srvs/srv/SetBool "{data: true}"
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
import traceback                       # add after `import time`
from std_msgs.msg import Bool          # add before `from std_srvs.srv import SetBool`

SIDES = ("right", "left")

# URDF (rad) <-> hardware (deg):  hw = sign * deg(q) + offset.  VERIFY ON THE BENCH.
HW_JOINT_SIGN = {"right": [1, 1, 1, 1, 1, 1, 1], "left": [1, 1, 1, 1, 1, 1, 1]}
HW_JOINT_OFFSET_DEG = {
    "right": [0.0, 0.0, -4.58, 0.0, 0.0, 0.0, 0.0],    # joint_3 -> index 2
    "left":  [0.0, -1.15, 0.0, 0.0, 0.0, 0.0, 0.0],   # joint_2 -> index 1
}

# motor order used by lerobot's OpenArmFollower for its per-joint kp/kd lists
HW_MOTOR_ORDER = ["joint_1", "joint_2", "joint_3", "joint_4",
                  "joint_5", "joint_6", "joint_7", "gripper"]


# ----------------------------------------------------------------------------
# Pure helpers (no ROS) — straight from ik_meshcat.py
# ----------------------------------------------------------------------------
def hw_action_from_q(side, q7, gripper_deg):
    """7 arm joints (rad) -> follower action dict (deg)."""
    sign, off = HW_JOINT_SIGN[side], HW_JOINT_OFFSET_DEG[side]
    act = {f"joint_{k + 1}.pos": float(sign[k] * np.rad2deg(q7[k]) + off[k])
           for k in range(7)}
    act["gripper.pos"] = float(gripper_deg)
    return act


def q_from_hw(side, obs):
    """Inverse of hw_action_from_q: follower observation (deg) -> 7 joints (rad)."""
    sign, off = HW_JOINT_SIGN[side], HW_JOINT_OFFSET_DEG[side]
    return np.array([np.deg2rad((float(obs.get(f"joint_{k + 1}.pos", 0.0)) - off[k]) / sign[k])
                     for k in range(7)])


def hw_vel_from_qdot(side, qdot_rad, scale=1.0):
    """Joint velocity (rad/s) -> hardware-signed deg/s (offset drops out)."""
    sign = HW_JOINT_SIGN[side]
    return {f"joint_{k + 1}": float(sign[k] * np.rad2deg(qdot_rad[k]) * scale)
            for k in range(7)}


def hw_pos_is_real(obs):
    """False when obs is the Damiao all-exactly-0.0 cache default (a dropped read)."""
    return any(float(obs.get(f"joint_{k + 1}.pos", 0.0)) != 0.0 for k in range(7))


def read_hw_seed(follower, tries=8, settle=0.05):
    """Retry get_observation() until it is a real read. Returns (obs, ok)."""
    obs = {}
    for _ in range(tries):
        obs = follower.get_observation()
        if hw_pos_is_real(obs):
            return obs, True
        time.sleep(settle)
    return obs, False


def send_hw_action(follower, act, vel_deg_s=None):
    """Send one action (deg) in Damiao MIT mode, optionally with velocity feed-forward."""
    if vel_deg_s is None:
        follower.send_action(act)
        return
    cfg = follower.config
    goal = {k.removesuffix(".pos"): v for k, v in act.items() if k.endswith(".pos")}
    for name, pos in goal.items():                       # same clip as send_action
        if name in cfg.joint_limits:
            lo, hi = cfg.joint_limits[name]
            goal[name] = max(lo, min(hi, pos))
    commands = {}
    for name, pos in goal.items():
        idx = HW_MOTOR_ORDER.index(name) if name in HW_MOTOR_ORDER else 0
        kp = cfg.position_kp[idx] if isinstance(cfg.position_kp, list) else cfg.position_kp
        kd = cfg.position_kd[idx] if isinstance(cfg.position_kd, list) else cfg.position_kd
        commands[name] = (kp, kd, pos, float(vel_deg_s.get(name, 0.0)), 0.0)
    follower.bus._mit_control_batch(commands)


# ----------------------------------------------------------------------------
# Node
# ----------------------------------------------------------------------------
class hardware(Node):
    def __init__(self):
        super().__init__("hardware")

        # --- parameters ------------------------------------------------------
        self.declare_parameter("arms", "both")                 # right | left | both
        self.declare_parameter("right_port", "")               # e.g. can0
        self.declare_parameter("left_port", "")                # e.g. can1
        self.declare_parameter("control_hz", 120.0)
        self.declare_parameter("state_hz", 30.0)               # measured-pose publish rate
        self.declare_parameter("max_joint_speed_deg_right", 45.0)    # slew cap per joint
        self.declare_parameter("max_joint_speed_deg_left", 45.0)    # slew cap per joint
        self.declare_parameter("hw_max_rel_deg", 0.0)          # lerobot jump cap, <=0 disables
        self.declare_parameter("vel_ff", False)
        self.declare_parameter("vel_ff_scale", 1.0)
        self.declare_parameter("gripper_open_deg", -60.0)
        self.declare_parameter("gripper_closed_deg", 0.0)
        self.declare_parameter("gripper_max_speed_deg", 90.0)
        self.declare_parameter("command_timeout_s", 0.5)       # watchdog: hold if stale
        self.declare_parameter("free_timeout_s", 0.3)
        self.declare_parameter("free_kd_scale", 0.3)

        arms = self.get_parameter("arms").value
        self.sides = list(SIDES) if arms == "both" else [arms]
        self.ports = {"right": self.get_parameter("right_port").value,
                      "left": self.get_parameter("left_port").value}
        self.sides = [s for s in self.sides if self.ports[s]]
        if not self.sides:
            raise RuntimeError("Set right_port and/or left_port for the selected arms.")

        # --- state (everything runs on one executor thread: no locks needed) --
        self.followers = {}
        self.enabled = False
        self.q_cmd = {s: None for s in self.sides}      # slew-limited commanded q (rad)
        self.q_tgt = {s: None for s in self.sides}      # latest requested q (rad)
        self.grip_deg = {s: self.get_parameter("gripper_closed_deg").value for s in self.sides}
        self.grip_open_tgt = {s: 0.0 for s in self.sides}
        self.last_cmd_t = {s: 0.0 for s in self.sides}
        self.t_prev = time.perf_counter()
        self.t_state = 0.0
        self.free_last_t = {s: float("-inf") for s in self.sides}
        self.free_active = {s: False for s in self.sides}

        # --- ROS interfaces --------------------------------------------------
        self.create_subscription(JointState, "~/joint_command", self.on_command, 10)
        for s in self.sides:
            self.create_subscription(Bool, f"~/{s}/free_drive",
                                lambda msg, s=s: self.on_free_drive(s, msg), 10)
        self.pub_state = self.create_publisher(JointState, "~/joint_states", 10)
        self.create_service(SetBool, "~/enable", self.on_enable)
        self.create_timer(1.0 / self.get_parameter("control_hz").value, self.control_step)

        self.get_logger().info(
            f"ready for {self.sides}. Torque is OFF — call ~/enable (data: true) to start.")

    # ---- command input ------------------------------------------------------
    def on_command(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        now = time.perf_counter()
        for s in self.sides:
            names = [f"openarm_{s}_joint{i}" for i in range(1, 8)]
            if all(n in pos for n in names):
                self.q_tgt[s] = np.array([pos[n] for n in names])
                self.last_cmd_t[s] = now
            g = pos.get(f"openarm_{s}_gripper")
            if g is not None:
                self.grip_open_tgt[s] = float(np.clip(g, 0.0, 1.0))
                self.last_cmd_t[s] = now

    def on_free_drive(self, side, msg: Bool):
       if msg.data:
           self.free_last_t[side] = time.perf_counter()
       else:
           self.free_last_t[side] = float("-inf")

    # ---- enable / disable (torque) -----------------------------------------
    def on_enable(self, req: SetBool.Request, res: SetBool.Response):
        if req.data == self.enabled:
            res.success, res.message = True, f"already {'enabled' if self.enabled else 'disabled'}"
            return res
        try:
            self._enable() if req.data else self._disable()
            res.success, res.message = True, "enabled" if req.data else "disabled"
        except Exception as e:                              # noqa: BLE001
            self.get_logger().error(str(e))
            self._disable()
            res.success, res.message = False, str(e)
        return res

    def _enable(self):
        from lerobot.robots.openarm_follower import OpenArmFollower, OpenArmFollowerConfig

        max_rel = self.get_parameter("hw_max_rel_deg").value
        for s in self.sides:
            f = OpenArmFollower(OpenArmFollowerConfig(
                port=self.ports[s], side=s, id=f"ros2_{s}_noncal",
                max_relative_target=(max_rel if max_rel > 0 else None)))
            # Zero-safety: a cal file would make connect() re-mark the factory zero (0xFE).
            if f.is_calibrated:
                raise RuntimeError(
                    f"Calibration file exists for id 'ros2_{s}_noncal'; connect() would "
                    f"re-zero the motors. Delete it under "
                    f"~/.cache/huggingface/lerobot/calibration/ or change the id.")
            f.connect(calibrate=False)                      # torque ON, holds pose, no re-zero
            self.followers[s] = f

            obs, ok = read_hw_seed(f)
            if not ok:
                raise RuntimeError(
                    f"{s}: get_observation() returned all-zero angles (cold bus / packet "
                    f"drop). Refusing to seed from it. Check CAN power/wiring.")
            self.q_cmd[s] = q_from_hw(s, obs)
            self.q_tgt[s] = self.q_cmd[s].copy()            # hold until a command arrives
            self.grip_deg[s] = float(obs.get("gripper.pos",
                                             self.get_parameter("gripper_closed_deg").value))
            self.last_cmd_t[s] = 0.0
            self.get_logger().info(f"{s}: seeded from hardware, torque ON on {self.ports[s]}")

        self.t_prev = time.perf_counter()
        self.enabled = True

    def _disable(self):
        self.enabled = False
        for s, f in list(self.followers.items()):
            try:
                f.disconnect()                              # torque OFF, zero untouched
                self.get_logger().info(f"{s}: disconnected (torque OFF)")
            except Exception:                               # noqa: BLE001
                pass
        self.followers.clear()
        for s in self.sides:
            self.q_cmd[s] = None
            self.q_tgt[s] = None
            self.free_active[s] = False

    # ---- control loop -------------------------------------------------------
    def control_step(self):
        if not self.enabled:
            return

        now = time.perf_counter()
        dt = min(max(now - self.t_prev, 1e-3), 0.1)         # clamp first/long frames
        self.t_prev = now

        max_step = {}
        max_step['right'] = np.deg2rad(self.get_parameter("max_joint_speed_deg_right").value) * dt
        max_step['left'] = np.deg2rad(self.get_parameter("max_joint_speed_deg_left").value) * dt
        timeout = self.get_parameter("command_timeout_s").value
        use_vel = self.get_parameter("vel_ff").value
        vel_scale = self.get_parameter("vel_ff_scale").value

        g_open = self.get_parameter("gripper_open_deg").value
        g_closed = self.get_parameter("gripper_closed_deg").value
        g_span = (g_open - g_closed) or 1.0
        g_step = self.get_parameter("gripper_max_speed_deg").value * dt

        free_timeout = self.get_parameter("free_timeout_s").value

        for s in self.sides:
            if (now - self.free_last_t[s]) < free_timeout:
                self._free_step(s)
                continue
            if self.free_active[s]:                      # key released: hold where it is NOW
                self.free_active[s] = False
                self.q_tgt[s] = self.q_cmd[s].copy()     # q_cmd = last measured pose
                self.last_cmd_t[s] = 0.0                 # ignore stale targets until a new one arrives
                self.get_logger().info(f"{s}: free drive OFF, holding current pose")

            stale = (now - self.last_cmd_t[s]) > timeout
            tgt = self.q_cmd[s] if stale else self.q_tgt[s]   # watchdog: hold when stale

            # approach-speed limiter: slew q_cmd toward the target
            dq = tgt - self.q_cmd[s]
            peak = float(np.max(np.abs(dq)))
            if peak > max_step[s]:
                dq = dq * (max_step[s] / peak)
            self.q_cmd[s] = self.q_cmd[s] + dq
            qdot = dq / dt

            # gripper velocity limiter
            g_tgt = g_closed + g_span * self.grip_open_tgt[s]
            self.grip_deg[s] += float(np.clip(g_tgt - self.grip_deg[s], -g_step, g_step))

            act = hw_action_from_q(s, self.q_cmd[s], self.grip_deg[s])
            vel = hw_vel_from_qdot(s, qdot, vel_scale) if use_vel else None
            try:
                send_hw_action(self.followers[s], act, vel_deg_s=vel)
            except Exception as e:                           # noqa: BLE001
                self.get_logger().error(f"{s}: send failed: {e!r}", throttle_duration_sec=1.0)

        # measured-pose publisher (CAN read lives in this same thread as the sends)
        if now - self.t_state >= 1.0 / self.get_parameter("state_hz").value:
            self.t_state = now
            self.publish_state(g_closed, g_span)

    def _free_step(self, s):
        """Hand-guiding: kp = 0, damping only, and track the MEASURED pose.
 
        Because q_cmd follows the encoders here, releasing the key holds the arm exactly
        where it was left (no jump). There is NO gravity compensation: with kp = 0 a
        raised arm will sag/fall, only slowed by the damping. Support it by hand."""
        f = self.followers[s]
        try:
            obs = f.get_observation()
        except Exception as e:                               # noqa: BLE001
            self.get_logger().warn(f"{s}: read failed: {e!r}", throttle_duration_sec=1.0)
            return
        if hw_pos_is_real(obs):                              # dropped read -> keep last good pose
            self.q_cmd[s] = q_from_hw(s, obs)
        cfg = f.config
        scale = self.get_parameter("free_kd_scale").value
        cmds = {}
        for k in range(7):
            name = f"joint_{k + 1}"
            kd = cfg.position_kd[k] if isinstance(cfg.position_kd, list) else cfg.position_kd
            cmds[name] = (0.0, float(kd) * scale, float(obs.get(f"{name}.pos", 0.0)), 0.0, 0.0)
        try:
            f.bus._mit_control_batch(cmds)
        except Exception as e:                               # noqa: BLE001
            self.get_logger().error(f"{s}: free-drive send failed: {e!r}", throttle_duration_sec=1.0)
            return
        if not self.free_active[s]:
            self.free_active[s] = True
            self.get_logger().info(f"{s}: free drive ON (kp=0, no gravity compensation!)")
 


    def publish_state(self, g_closed, g_span):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names, positions, efforts = [], [], []
        for s in self.sides:
            try:
                obs = self.followers[s].get_observation()
            except Exception as e:                           # noqa: BLE001
                self.get_logger().warn(f"{s}: read failed: {e!r}", throttle_duration_sec=1.0)
                continue
            if not hw_pos_is_real(obs):                      # dropped read -> skip, don't lie
                continue
            q = q_from_hw(s, obs)
            names += [f"openarm_{s}_joint{i}" for i in range(1, 8)]
            positions += [float(v) for v in q]
            efforts += [HW_JOINT_SIGN[s][k] * float(obs.get(f"joint_{k + 1}.torque", 0.0)) for k in range(7)]
            g = float(obs.get("gripper.pos", self.grip_deg[s]))
            names.append(f"openarm_{s}_gripper")
            positions.append(float(np.clip((g - g_closed) / g_span, 0.0, 1.0)))
            efforts.append(float(obs.get("gripper.torque", 0.0)))   # same order as names (gripper last)
        if names:
            msg.name = names
            msg.position = positions
            msg.effort = efforts 
            self.pub_state.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = hardware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._disable()                                      # torque OFF, zero untouched
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()