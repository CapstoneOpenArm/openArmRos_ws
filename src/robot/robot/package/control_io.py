"""Input callbacks and small helpers: cache what arrives, build and send joint commands.

Everything here is passive (no state changes)."""

import importlib
import time

import numpy as np
from geometry_msgs.msg import PoseArray, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


class IOMixin:
    """Input callbacks and small helpers: cache what arrives, build and send joint commands."""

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
