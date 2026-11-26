"""Housekeeping states: home, zero, hold, freedrive, grab, emerge."""

import time

from std_msgs.msg import Bool

from .control_config import FREE_KEYS, MODES


class BasicStatesMixin:

    """Housekeeping states: home, zero, hold, freedrive, grab, emerge."""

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
        for s in self.work:
            self.set_max_joint_speed(30.0, s)
        self.send_joints({"openarm_right_gripper": 0.0, "openarm_left_gripper": 0.0})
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

    def st_hold(self, found):
        # publish none
        mode = self._mode()
        if mode is None:
            return                                           # unknown / unusable mode: stay idle
        now = time.perf_counter()
        pending = [a for a in self.work if not self.grabbed[a]]
        ready = [a for a in pending if found[a]]
        if ready:
            self.hold_since = now                            # a target was seen: restart the demo wait
        if ready and (not self.get_parameter("require_all").value or len(ready) == len(pending)):
            self.engaged = ready                             # these arms approach TOGETHER
            for a in ready:
                self.target_src[a] = "perception"
            self.set_state("target found")
            return
        # nothing reported: mode 'd' falls back to the demo pose after demo_wait_s
        if MODES[mode]["demo_fallback"] and not ready \
                and now - self.hold_since >= self.get_parameter("demo_wait_s").value:
            self.start_demo()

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

    def st_grab(self):
        # _TBD_ : lift / verify grasp / place ... For now just hold and remember it.
        for a in self.engaged:
            self.grabbed[a] = True
        self._warn_once("grab", "state 'grab' is TBD: holding. Space sends it home.")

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
                    self.set_state("home")                           # hold: just keep the current pose
