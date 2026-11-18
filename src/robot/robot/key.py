#!/usr/bin/env python3
"""Keyboard source for the OpenArm control node.

Publishes std_msgs/String on `topic` (default /keys) at `rate_hz`, ALWAYS (so the
receiver can detect a dead keyboard node). The value is the highest-priority key that is
currently held, as a fixed action name:

    priority:  esc > space > b > r > l          value when nothing is held: none

    esc    emergency STOP -> go home      (key_esc,   default: Escape)
    space  emergency PAUSE / resume       (key_space, default: Space)
    b      free drive, BOTH arms          (key_both,  default: b)
    r      free drive, RIGHT arm          (key_right, default: r)
    l      free drive, LEFT arm           (key_left,  default: l)

This node no longer talks to the hardware node; the control node turns these keys into
free-drive / torque commands. (Change the physical keys with the key_* parameters; the
published action names stay the same.)

Backends
  pynput   : real press/release, several keys at once; a quick tap is latched for one
             publish so it is never missed. Needs an X11/Xorg session (Ubuntu 22.04: log in
             with "Ubuntu on Xorg"; Wayland won't work).
  terminal : works over SSH, but terminals have no key-up event: "held" = auto-repeat
             characters still arriving. Only the LAST key pressed auto-repeats, and release
             is seen only after `hold_timeout_s` (> your key-repeat delay; slower).
             Shorten the delay on X11:  xset r rate 150 40
  auto     : try pynput, fall back to terminal.

Run:
    ros2 run <pkg> free_drive_key --ros-args -p backend:=auto
"""

import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

ACTIONS = ("esc", "space", "b", "r", "l", "h", "d")                 # priority order, highest first
PARAM_FOR = {"esc": "key_esc", "space": "key_space", "b": "key_both",
             "r": "key_right", "l": "key_left", "h": "key_home", "d": "key_demo"}
DEFAULT_KEY = {"esc": "esc", "space": "space", "b": "b", "r": "r", "l": "l", "h": "h", "d": "d"}


class Key(Node):
    def __init__(self):
        super().__init__("key")
        for a in ACTIONS:
            self.declare_parameter(PARAM_FOR[a], DEFAULT_KEY[a])  # "esc", "space" or one char
        self.declare_parameter("topic", "/keys")
        self.declare_parameter("backend", "auto")           # auto | pynput | terminal
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("hold_timeout_s", 0.7)       # terminal backend only

        self.spec = {a: str(self.get_parameter(PARAM_FOR[a]).value).lower() for a in ACTIONS}
        if len(set(self.spec.values())) != len(ACTIONS):
            raise RuntimeError(f"key bindings must all differ: {self.spec}")
        self.pub = self.create_publisher(String, self.get_parameter("topic").value, 10)

        self.lock = threading.Lock()
        self.pressed = set()                                # pynput: actions currently down
        self.latched = set()                                # pynput: pressed since last publish
        self.last_char_t = {a: float("-inf") for a in ACTIONS}   # terminal
        self.listener = None
        self.fd = None
        self.old_tty = None

        backend = self.get_parameter("backend").value
        self.backend = None
        # if backend in ("auto", "pynput"):
        #     self.backend = self._start_pynput()
        #     if self.backend is None and backend == "pynput":
        #         raise RuntimeError("pynput backend unavailable (needs pip install pynput + X11).")
        if self.backend is None:
            self.backend = self._start_terminal()

        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick)
        self.get_logger().info(f"[{self.backend}] keys: {self.spec} -> {self.get_parameter('topic').value}")

    # ---- backends ---------------------------------------------------------
    def _start_pynput(self):
        try:
            from pynput import keyboard

            def to_key(spec):
                if spec == "space":
                    return keyboard.Key.space
                if spec == "esc":
                    return keyboard.Key.esc
                return keyboard.KeyCode.from_char(spec)

            targets = {a: to_key(sp) for a, sp in self.spec.items()}

            def on_press(k):
                for a, t in targets.items():
                    if k == t:
                        with self.lock:
                            self.pressed.add(a)
                            self.latched.add(a)

            def on_release(k):
                for a, t in targets.items():
                    if k == t:
                        with self.lock:
                            self.pressed.discard(a)

            self.listener = keyboard.Listener(on_press=on_press, on_release=on_release)
            self.listener.start()
            return "pynput"
        except Exception as e:                               # noqa: BLE001
            self.get_logger().warn(f"pynput unavailable ({e!r}); using terminal backend.")
            return None

    def _start_terminal(self):
        if not sys.stdin.isatty():
            raise RuntimeError("terminal backend needs an interactive terminal (stdin is not a TTY).")
        self.fd = sys.stdin.fileno()
        self.old_tty = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)                              # unbuffered, no echo
        return "terminal"

    def _poll_terminal(self, now):
        while select.select([sys.stdin], [], [], 0)[0]:
            data = os.read(self.fd, 1024).decode(errors="ignore")
            if not data:
                break
            for a, sp in self.spec.items():
                if sp == "esc":
                    hit = data == "\x1b"                     # bare ESC only; arrows send \x1b[...
                elif sp == "space":
                    hit = " " in data
                else:
                    hit = sp in data.lower()
                if hit:
                    self.last_char_t[a] = now

    # ---- publish loop -----------------------------------------------------
    def tick(self):
        now = time.perf_counter()
        if self.backend == "terminal":
            self._poll_terminal(now)
            timeout = self.get_parameter("hold_timeout_s").value
            held = {a for a in ACTIONS if now - self.last_char_t[a] < timeout}
        else:
            with self.lock:
                held = self.pressed | self.latched
                self.latched.clear()
        value = next((a for a in ACTIONS if a in held), "none")
        self.pub.publish(String(data=value))

    def shutdown(self):
        try:
            self.pub.publish(String(data="none"))
        except Exception:                                    # noqa: BLE001
            pass
        if self.listener is not None:
            self.listener.stop()
        if self.old_tty is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_tty)


def main(args=None):
    rclpy.init(args=args)
    node = Key()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()