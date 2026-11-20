"""Leaving free drive and the async /hardware/enable torque service (only used by the 'b' key)."""

from functools import partial

from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from .control_config import SIDES


class TorqueMixin:
    """Leaving free drive and the async /hardware/enable torque service (only used by the 'b' key)."""

    def _end_freedrive(self):
        for side in self._free_sides(self.freestate):
            self.pub_free[side].publish(Bool(data=False))    # release: hardware holds current pose
        if self.torque_state is False or self.torque_target is False:
            self.torque_target = True                        # publish /torque on service
        self.freestate = None

    def _free_sides(self, key):
        want = {"r": ["right"], "l": ["left"], "b": list(SIDES)}.get(key, [])
        return [s for s in want if s in self.sides]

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
