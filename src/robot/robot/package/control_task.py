"""The grasping task: demo, target found and reach (with its open/approach/close/check phases)."""

import time

import numpy as np

from .control_config import MODES
from geometry_msgs.msg import Point
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters


class TaskStatesMixin:
    """The grasping task: demo, target found and reach (with its open/approach/close/check phases)."""


    def set_max_joint_speed(self, speed_deg: float, side):
        """
        Change max_joint_speed_deg parameter of /hardware node.
    
        Args:
            speed_deg: Maximum joint speed in degrees/second.
        """
        client = self.create_client(
            SetParameters,
            '/hardware/set_parameters'
        )
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                '/hardware/set_parameters service unavailable'
            )
            return False
        request = SetParameters.Request()
        request.parameters = [
            Parameter(
                f'max_joint_speed_deg_{side}',
                Parameter.Type.DOUBLE,
                speed_deg
            ).to_parameter_msg()
        ]
        future = client.call_async(request)
        # Store the future so it can be checked asynchronously
        future.add_done_callback(
            lambda f: self._max_joint_speed_response(f)
        )
        return True
    
    def adjustable_joint_speed(self, side, MIN = 10.0, MAX = 60.0):
        const = self.distance_to_target(side)
        speed = MIN + (MAX-MIN)*const
        self.set_max_joint_speed(speed, side)
        # self.get_logger().info(f"{side} arm speed = {speed}")
        return True
    
    def _max_joint_speed_response(self, future):
        try:
            response = future.result()
            if response.results[0].successful:
                # self.get_logger().info(
                #     f"updated successfully"
                # )
                T = True
            else:
                self.get_logger().error(
                    f"Parameter update rejected: "
                    f"{response.results[0].reason}"
                )
        except Exception as e:
            self.get_logger().error(
                f"Failed to update hardware parameter: {e}"
            )

    def distance_to_target(self, side, dist_limit = 0.3):
        # get ee_pose
        ee_pose = self.ee_pose[side].pose.position
        target = self.target[side].pose.position
        dist = Point()
        dist.x = target.x - ee_pose.x
        dist.y = target.y - ee_pose.y
        dist.z = target.z - ee_pose.z
        dist_value = (dist.x**2 + dist.y**2 + dist.z**2)**(0.5) 
        # self.get_logger().info(f"distance in Vector : {dist_value}")
        ratio = dist_value/dist_limit
        return min(1, ratio)

    def start_demo(self):
        """Demo = the same approach as a perception target: turn demo_target_<side> into ordinary
        targets, then hand over to 'target found' (called from tick() when mode == 'd' in 'hold')."""
        if self.pin is None:
            self.get_logger().error("demo: IK unavailable (urdf_path / pinocchio), staying in 'hold'.")
            return
        engaged = []
        for a in self.work:
            try:
                tgt = self._demo_target(a)                   # (position, rotation), None if not set
            except ValueError as e:
                self.get_logger().error(f"demo: {e}")
                return
            if tgt is None:
                continue
            self.target[a] = self._make_target(*tgt)         # PoseStamped, same type perception sends
            self.target_src[a] = "demo"                      # no perception 'found' flag for this one
            self.grabbed[a] = False
            engaged.append(a)
        if not engaged:
            self._warn_once("demo_unset", "demo: demo_target_right / demo_target_left are not set "
                                          "(all zeros), staying in 'hold'.")
            return
        self.engaged = engaged
        self.set_state("target found")

    def st_target_found(self, found):
        spec = MODES.get(self._mode() or "")
        if spec is None:                                     # mode changed to something unusable meanwhile
            self.set_state("hold")
            return
        # a perception target that disappeared sends both arms home (demo targets have no flag)
        lost = [a for a in self.engaged
                if self.target[a] is None or (self.target_src[a] == "perception" and not found[a])]
        if not self.engaged or lost:
            self.set_state("home")
            return
        approach = getattr(self, spec["approach"])           # the MODE decides how an arm goes to its target
        cmd, all_done = {}, True
        for a in self.engaged:                               # every engaged arm, same tick
            c, done = approach(a)
            if self.state != "target found":                 # approach gave up (unreachable / policy error)
                return
            if c:
                cmd.update(c)
            all_done = all_done and bool(done)
        if cmd:
            for s in self.work:
                # calculate distance from ee_pose to target
                # set max_joint_speed_deg accordingly
                self.adjustable_joint_speed(s)
            # self.get_logger().info(f"left ee_pose: {self.ee_pose['left'].pose.position}")
            self.send_joints(cmd)                            # ONE message, both arms
        if all_done:                                         # every engaged arm has arrived
            self._remember_stand_off()
            self.set_state("reach")

    def _stand_off_step(self, side):
        """Stand-off point = target (+ target_offset) moved `reach_offset` m back along its approach (z) axis.

        IK is solved ONCE per entry, then those joints are commanded until reached.
        Returns (joint_cmd | None, done)."""
        goal = self.stand_goal[side]
        if goal is None:
            tgt = self.target[side]
            p_goal = self._target_pos(tgt) + np.array(self.get_parameter(f"target_offset_{side}").value)
            R_t = self._target_rot(tgt)
            p_stand = self._cal_offset(p_goal, R_t)
            iters = int(self.get_parameter("demo_ik_iters").value)
            res = self.compute_ik(side, (p_stand, R_t), max_iters=iters)
            if res is None:
                return None, False                           # waiting for the measured joints
            q_sol, ok, err, rad = res
            if not ok:                                       # stand-off point cannot be reached
                self._log_unreachable(side, p_stand, q_sol, err)
                self.set_state("hold")
                return None, False
            goal = {f"openarm_{side}_joint{i + 1}": float(q_sol[iq])
                    for i, iq in enumerate(self.q_idx[side])}
            self.stand_goal[side] = goal
            self._set_offset_param(side, rad)
            # self.get_logger().info(f"approach: {side} target {np.round(p_goal, 3).tolist()}, stand-off "
            #                        f"{np.round(p_stand, 3).tolist()} -> joints (rad) "
            #                        f"{[round(v, 3) for v in rad]}")
        if self.reached(goal):
            return None, True
        return goal, False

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
        # self.get_logger().info(f"reach offset target at {self.ee_pose[side].pose.position if self.ee_pose[side] else 'unknown'}: ")
        self.get_logger().info(f"reach: {side} -> {phase}")

    def check_grasp(self, side):
        # TODO (to be done): decide whether an object is really in the gripper, e.g. the measured opening
        # (fully closed = missed), motor current, or vision. Always succeeds for now.
        return True
