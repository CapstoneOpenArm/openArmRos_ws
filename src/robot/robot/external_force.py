#!/usr/bin/env python3
"""External force at the end effector, estimated from the joint torques of the motors.

    sub  /hardware/joint_states            sensor_msgs/JointState  position + EFFORT (N·m, URDF sign)
    pub  /external_force/<side>/wrench        geometry_msgs/WrenchStamped  force (N) + moment (N·m) the
                                              WORLD exerts on the gripper, in the base frame, at the grasp frame
    pub  /external_force/<side>/wrench_local  same wrench in the grasp frame axes (optional)
    pub  /external_force/<side>/valid         std_msgs/Bool   False while the estimate must not be trusted
    pub  /external_force/<side>/diag          std_msgs/Float64MultiArray  [|F| N, sigma_min, |residual| N·m, max joint speed rad/s]
    srv  ~/calibrate_bias                     std_srvs/Trigger  measure the zero-load torque offset (arm still, no contact)
    srv  ~/reset_bias                         std_srvs/Trigger

Idea (statics).  With the arm standing still the motors have to produce

        tau_motor = g(q) - J(q)^T * w_ext          (+ friction / calibration offsets)

so the torque the outside world puts on the joints is   tau_ext = g(q) - tau_motor - bias.
The wrench at the gripper follows from  tau_ext = J^T w  by damped least squares:

        w = (J J^T + lambda^2 I)^-1 J tau_ext

g(q) is the gravity torque from the URDF inertias (Pinocchio). J is the 6x7 Jacobian of the grasp frame
(hand_tcp + tool_z), world-aligned, so force is read in base-frame axes (x forward, y left, z up).

Not valid (valid=False, no wrench published) while the arm moves faster than `moving_thresh`
(inertia and friction are not modelled), near a singularity (smallest singular value of J below
`min_sigma`), or when joint positions / efforts are missing or older than `max_age_s`.
"""

import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

SIDES = ("right", "left")
TIP = {"right": "openarm_right_hand_tcp", "left": "openarm_left_hand_tcp"}
FINGER_STROKE = 0.044            # m per finger at gripper openness 1.0 (same value as the URDF limit)

REPO = Path(__file__).resolve().parents[3]
DEFAULT_URDF = REPO / "src/openarm_description/assets/robot/openarm_v1.0/urdf/example/v1.urdf"


class ExternalForce(Node):
    def __init__(self):
        super().__init__("external_force")

        # --- parameters --------------------------------------------------------
        self.declare_parameter("arms", "both")                       # right | left | both
        self.declare_parameter("urdf_path", "")                      # "" -> DEFAULT_URDF
        self.declare_parameter("tool_z", 0.15)                       # grasp frame past hand_tcp (m), as in IK
        self.declare_parameter("joint_states_topic", "/hardware/joint_states")
        self.declare_parameter("output_ns", "/external_force")
        self.declare_parameter("torque_sign", 1.0)                   # +1: effort = torque the MOTOR produces
        self.declare_parameter("max_age_s", 0.2)                     # older joint data -> not valid
        self.declare_parameter("moving_thresh", 0.05)                # rad/s: faster than this -> not valid
        self.declare_parameter("min_sigma", 0.05)                    # near-singular limit on J
        self.declare_parameter("damping", 0.01)                      # lambda of the damped least squares
        self.declare_parameter("lpf_alpha", 0.3)                     # 1 = no filter, small = smoother
        self.declare_parameter("force_deadband_n", 0.0)              # |F| below this -> 0
        self.declare_parameter("moment_deadband_nm", 0.0)            # |M| below this -> 0
        self.declare_parameter("friction_coulomb", [0.0] * 7)        # N·m per joint, only matters if
        self.declare_parameter("friction_viscous", [0.0] * 7)        # N·m·s/rad    moving_thresh is raised
        self.declare_parameter("friction_eps", 0.02)                 # rad/s smoothing of sign(qdot)
        self.declare_parameter("bias_right", [0.0] * 7)              # zero-load offsets (see calibrate_bias)
        self.declare_parameter("bias_left", [0.0] * 7)
        self.declare_parameter("bias_samples", 100)
        self.declare_parameter("publish_local", True)

        arms = self.get_parameter("arms").value
        self.sides = list(SIDES) if arms == "both" else [arms]

        # --- model -------------------------------------------------------------
        import pinocchio as pin
        self.pin = pin
        urdf = str(self.get_parameter("urdf_path").value or DEFAULT_URDF)
        if not Path(urdf).exists():
            raise RuntimeError(f"URDF not found: {urdf} (set -p urdf_path:=...)")
        model = pin.buildModelFromUrdf(urdf)
        tool_z = self.get_parameter("tool_z").value
        self.fid = {}
        for side, hand in TIP.items():
            hid = model.getFrameId(hand)
            hf = model.frames[hid]
            placement = hf.placement * pin.SE3(np.eye(3), np.array([0.0, 0.0, tool_z]))
            model.addFrame(pin.Frame(f"openarm_{side}_grasp", hf.parentJoint, hid, placement,
                                     pin.FrameType.OP_FRAME))
            self.fid[side] = model.getFrameId(f"openarm_{side}_grasp")
        self.model, self.data = model, model.createData()
        self.base_frame = model.frames[1].name
        jid = lambda n: model.getJointId(n)                          # noqa: E731
        self.q_idx = {s: [model.joints[jid(f"openarm_{s}_joint{i}")].idx_q for i in range(1, 8)] for s in SIDES}
        self.v_idx = {s: [model.joints[jid(f"openarm_{s}_joint{i}")].idx_v for i in range(1, 8)] for s in SIDES}
        self.finger_q = {s: [model.joints[jid(n)].idx_q for n in model.names
                             if "finger" in n and f"_{s}_" in n] for s in SIDES}
        mass = sum(model.inertias[jid(f"openarm_right_joint{i}")].mass for i in range(1, 8))
        if mass < 1e-3:
            self.get_logger().warn("URDF has no inertial data for the arm: gravity compensation is zero, "
                                   "the estimate will be wrong.")

        # --- state -------------------------------------------------------------
        self.pos, self.eff, self.t = {}, {}, {}                      # latest value + arrival time per joint name
        self.prev = {s: None for s in self.sides}                    # (time, q7) of the previous sample
        self.dq_f = {s: np.zeros(7) for s in self.sides}             # filtered joint speed
        self.tau_f = {s: None for s in self.sides}                   # filtered tau_ext
        self.bias = {s: self._param_vec(f"bias_{s}") for s in self.sides}
        self.calib = {s: None for s in self.sides}                   # list of samples while calibrating
        self.last_msg_t = {s: float("-inf") for s in self.sides}     # last joint_states that touched the arm
        self.is_valid = {s: False for s in self.sides}               # last validity we published
        self.warned = set()

        # --- ROS interfaces ----------------------------------------------------
        ns = self.get_parameter("output_ns").value.rstrip("/")
        self.pub_w = {s: self.create_publisher(WrenchStamped, f"{ns}/{s}/wrench", 10) for s in self.sides}
        self.pub_wl = ({s: self.create_publisher(WrenchStamped, f"{ns}/{s}/wrench_local", 10) for s in self.sides}
                       if self.get_parameter("publish_local").value else {})
        self.pub_valid = {s: self.create_publisher(Bool, f"{ns}/{s}/valid", 10) for s in self.sides}
        self.pub_diag = {s: self.create_publisher(Float64MultiArray, f"{ns}/{s}/diag", 10) for s in self.sides}
        self.create_subscription(JointState, self.get_parameter("joint_states_topic").value,
                                 self.on_joint_states, 10)
        self.create_timer(0.1, self._watchdog)                       # joint_states stopped -> valid = False
        self.create_service(Trigger, "~/calibrate_bias", self.on_calibrate)
        self.create_service(Trigger, "~/reset_bias", self.on_reset)
        self.get_logger().info(f"external force ready for {self.sides}, frame '{self.base_frame}', "
                               f"outputs under {ns}/<side>/")

    # ------------------------------------------------------------------ helpers
    def _param_vec(self, name):
        v = np.array(self.get_parameter(name).value, dtype=float)
        if v.shape != (7,):
            raise RuntimeError(f"parameter {name} needs 7 values, got {v.size}")
        return v

    def _warn_once(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.get_logger().warn(text)

    # ----------------------------------------------------------------- services
    def on_calibrate(self, request, response):
        n = int(self.get_parameter("bias_samples").value)
        for s in self.sides:
            self.calib[s] = []
        response.success = True
        response.message = (f"collecting {n} samples per arm: keep the arms STILL and free of contact "
                            f"(nothing pressing on the grippers). The values are logged when done.")
        return response

    def on_reset(self, request, response):
        for s in self.sides:
            self.bias[s] = np.zeros(7)
            self.calib[s] = None
            self._store_bias_param(s)
        response.success, response.message = True, "bias reset to zero"
        return response

    def _store_bias_param(self, side):
        try:                                                        # so `ros2 param dump` can save it
            self.set_parameters([Parameter(f"bias_{side}", Parameter.Type.DOUBLE_ARRAY,
                                           [float(v) for v in self.bias[side]])])
        except Exception as e:                                      # noqa: BLE001
            self.get_logger().warn(f"could not store bias_{side}: {e!r}")

    # ---------------------------------------------------------------- main path
    def on_joint_states(self, msg: JointState):
        now = time.perf_counter()
        if not msg.effort or len(msg.effort) != len(msg.name):
            self._warn_once("noeffort", "joint_states has no effort (or a wrong length): the hardware "
                                        "node must publish torque in JointState.effort.")
            return
        touched = set()
        for n, p, e in zip(msg.name, msg.position, msg.effort):
            self.pos[n], self.eff[n], self.t[n] = float(p), float(e), now
            for s in self.sides:
                if f"_{s}_" in n:
                    touched.add(s)
        for s in touched:                                           # arms that got fresh data in THIS message
            self.last_msg_t[s] = now
            self._update(s, now)

    def _watchdog(self):
        """If the stream for an arm stops (hardware node down, CAN dropout) the last wrench would otherwise
        stay on the topic looking current: say clearly that it is not valid any more."""
        now = time.perf_counter()
        max_age = self.get_parameter("max_age_s").value
        for s in self.sides:
            if self.is_valid[s] and now - self.last_msg_t[s] > max_age:
                self.prev[s] = None
                self._invalid(s, now, "no joint_states for this arm")

    def _invalid(self, side, now, why, speed=None, sigma=None):
        self.tau_f[side] = None                                     # restart the filter after a gap
        self.is_valid[side] = False
        self.pub_valid[side].publish(Bool(data=False))
        self.get_logger().warn(f"{side}: estimate not valid ({why})", throttle_duration_sec=2.0)

    def _update(self, side, now):
        pin, model, data = self.pin, self.model, self.data
        names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]
        max_age = self.get_parameter("max_age_s").value
        if any(n not in self.pos or now - self.t[n] > max_age for n in names):
            self.prev[side] = None
            self._invalid(side, now, "joint data incomplete or too old")
            return
        q7 = np.array([self.pos[n] for n in names])
        eff7 = np.array([self.eff[n] for n in names])

        # joint speed from consecutive samples (the gate for "arm is standing still")
        prev = self.prev[side]
        if prev is not None and now - prev[0] < 1e-3:
            return                                                  # same burst of messages
        self.prev[side] = (now, q7)
        if prev is None:
            return                                                  # first sample: no speed yet
        self.dq_f[side] = 0.5 * (q7 - prev[1]) / (now - prev[0]) + 0.5 * self.dq_f[side]
        dq = self.dq_f[side]
        speed = float(np.max(np.abs(dq)))

        # gravity torque of this arm at the measured pose (fingers follow the gripper opening)
        q = pin.neutral(model)
        for iq, v in zip(self.q_idx[side], q7):
            q[iq] = v
        opening = float(np.clip(self.pos.get(f"openarm_{side}_gripper", 0.0), 0.0, 1.0))
        for iq in self.finger_q[side]:
            q[iq] = FINGER_STROKE * opening
        g = np.asarray(pin.computeGeneralizedGravity(model, data, q))[self.v_idx[side]]
        tau_m = self.get_parameter("torque_sign").value * eff7      # torque the motors produce
        raw = g - tau_m                                              # = J^T w + friction + offsets

        # zero-load calibration: average the raw residual while the arm is still
        if self.calib[side] is not None and speed <= self.get_parameter("moving_thresh").value:
            self.calib[side].append(raw.copy())
            if len(self.calib[side]) >= int(self.get_parameter("bias_samples").value):
                self.bias[side] = np.mean(self.calib[side], axis=0)
                self.calib[side] = None
                self._store_bias_param(side)
                self.get_logger().info(f"{side}: bias calibrated (N·m) "
                                       f"{[round(float(v), 3) for v in self.bias[side]]}")

        # torque the world puts on the joints (friction only matters when moving is allowed)
        kc = np.array(self.get_parameter("friction_coulomb").value, dtype=float)
        kv = np.array(self.get_parameter("friction_viscous").value, dtype=float)
        eps = self.get_parameter("friction_eps").value
        tau_ext = raw + (kc * np.tanh(dq / eps) + kv * dq) - self.bias[side]

        # low-pass
        a = self.get_parameter("lpf_alpha").value
        self.tau_f[side] = tau_ext if self.tau_f[side] is None else a * tau_ext + (1 - a) * self.tau_f[side]
        tau = self.tau_f[side]

        # wrench from tau = J^T w  (damped least squares), world-aligned at the grasp frame
        pin.framesForwardKinematics(model, data, q)
        J = pin.computeFrameJacobian(model, data, q, self.fid[side], pin.LOCAL_WORLD_ALIGNED)[:, self.v_idx[side]]
        sigma_min = float(np.linalg.svd(J, compute_uv=False)[-1])
        lam = self.get_parameter("damping").value
        w = np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), J @ tau)
        residual = float(np.linalg.norm(tau - J.T @ w))              # torque the wrench cannot explain

        if speed > self.get_parameter("moving_thresh").value:
            self._invalid(side, now, f"arm is moving ({speed:.3f} rad/s)")
            return
        if sigma_min < self.get_parameter("min_sigma").value:
            self._invalid(side, now, f"near a singularity (sigma_min {sigma_min:.3f})")
            return

        f, m = w[:3].copy(), w[3:].copy()
        if np.linalg.norm(f) < self.get_parameter("force_deadband_n").value:
            f[:] = 0.0
        if np.linalg.norm(m) < self.get_parameter("moment_deadband_nm").value:
            m[:] = 0.0
        stamp = self.get_clock().now().to_msg()
        self._publish_wrench(self.pub_w[side], stamp, self.base_frame, f, m)
        if side in self.pub_wl:
            R = data.oMf[self.fid[side]].rotation
            self._publish_wrench(self.pub_wl[side], stamp, f"openarm_{side}_grasp", R.T @ f, R.T @ m)
        self.is_valid[side] = True
        self.pub_valid[side].publish(Bool(data=True))
        self.pub_diag[side].publish(Float64MultiArray(data=[float(np.linalg.norm(f)), sigma_min, residual, speed]))

    @staticmethod
    def _publish_wrench(pub, stamp, frame, f, m):
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = (float(v) for v in f)
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = (float(v) for v in m)
        pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ExternalForce()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
