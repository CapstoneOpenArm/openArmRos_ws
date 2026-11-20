"""The grasping task: demo, target found and reach (with its open/approach/close/check phases)."""

import time

import numpy as np


class TaskStatesMixin:
    """The grasping task: demo, target found and reach (with its open/approach/close/check phases)."""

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
