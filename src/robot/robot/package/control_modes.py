"""Run modes: which behaviour the node uses (parameter `mode`, table MODES in control_config.py).

  d   in 'hold' wait `demo_wait_s` for a reported target. None came -> go to the demo pose by IK,
      otherwise go to the reported target by IK.
  IK  go to the reported target by IK (only when a target is found).
  RL  go to the reported target with the RL policy (parameter `policy`), only when a target is found.

To add a mode: add a row to MODES and a method here (or in control_task.py) that moves ONE arm toward its
target and returns (joint_cmd | None, done), exactly like `_stand_off_step`.
"""

from .control_config import MODES

MODE_ALIASES = {name.lower(): name for name in MODES}          # so "ik" and "IK" both work


class ModeMixin:
    """Mode lookup and the non-IK approaches."""

    def _mode(self):
        """Canonical name of the current mode, or None when it is unknown or unusable (logged once).

        Read on every call, so `ros2 param set /control mode RL` takes effect immediately."""
        raw = str(self.get_parameter("mode").value).strip()
        name = MODE_ALIASES.get(raw.lower())
        if name is None:
            self._warn_once(f"mode_unknown_{raw}", f"unknown mode '{raw}', known modes: {list(MODES)}. "
                                                   f"Staying idle.")
            return None
        if MODES[name]["needs_policy"] and self.policy_fn is None:
            self._warn_once(f"mode_policy_{name}", f"mode '{name}' needs a policy: start with "
                                                   f"-p policy:=pkg.module:function. Staying idle.")
            return None
        return name

    def _approach_rl(self, side):
        """RL mode: the policy decides the joint targets.

        policy(side, target PoseStamped, obstacles, joints {name: rad}) -> (joint dict | None, done)."""
        try:
            cmd, done = self.policy_fn(side, self.target[side], self.obstacles, dict(self.joint_pos))
        except Exception as e:                               # noqa: BLE001  a broken policy must not kill the node
            self.get_logger().error(f"RL policy failed for the {side} arm: {e!r}; back to 'hold'.")
            self.set_state("hold")
            return None, False
        return cmd, bool(done)

    def _remember_stand_off(self):
        """Joints the arms back off to (gripper open) when paused after a grasp (used by st_emerge):
        the IK stand-off pose, or - when no IK stand-off exists (RL) - where the arms are now."""
        cmd = {}
        for a in self.engaged:
            goal = self.stand_goal.get(a)
            if goal:
                cmd.update(goal)
            else:
                for i in range(1, 8):
                    name = f"openarm_{a}_joint{i}"
                    if name in self.joint_pos:
                        cmd[name] = self.joint_pos[name]
        self.prev_offset_pos = cmd
