"""Pinocchio IK: model loading, solving, bounded Cartesian steps and target-pose helpers."""

from pathlib import Path

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter

from .control_config import DEFAULT_URDF, OP_LIMITS, SIDES, TIP


class IKMixin:
    """Pinocchio IK: model loading, solving, bounded Cartesian steps and target-pose helpers."""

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
        self.get_logger().info(f"URDF loaded from {urdf}")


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

    def _cal_offset(self, p_t, R_t):
        """Point `reach_offset` m back from the target along its approach (z) axis."""
        offset = float(self.get_parameter("reach_offset").value)
        return p_t - offset * R_t[:, 2]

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
