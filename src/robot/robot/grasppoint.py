#!/usr/bin/env python3
"""Grasp point node: tray scenario (JSON on a topic) -> RL policy -> left/right grasp poses.

Input   scenario_topic (std_msgs/String, JSON). Required keys: pos, rpy, hands, tray_l, tray_w.
        Also pass `landscape` (bool) and, if perception has it, `visible` ([y_lo, y_hi]).
        `pos`/`rpy` are in the robot base frame; `hands` are in the TRAY frame, shape (2, 3).
Output  /RL/leftGraspPoseStamped, /RL/rightGraspPoseStamped  (geometry_msgs/PoseStamped)
        /RL/grasp_valid                                      (std_msgs/Bool)
"""

import json
import time
import traceback
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool, String
from stable_baselines3 import PPO, SAC

from robot.rl_package import GraspPointEnv

ALGORITHMS = {"ppo": PPO, "sac": SAC}
REQUIRED_KEYS = ("pos", "rpy", "hands", "tray_l", "tray_w")


class ScenarioError(ValueError):
    """The incoming scenario is malformed (as opposed to a bug, or a tray nobody can grasp)."""


class GraspPoint(Node):

    def __init__(self):
        super().__init__("grasppoint")

        # ---------------- parameters: configuration, fixed at startup
        default_model = (
            Path(__file__).resolve().parent / "rl_package" / "models" / "grasp_point_ppo.zip"
        )
        self.declare_parameter("algorithm", "ppo")
        self.declare_parameter("model_path", str(default_model))
        self.declare_parameter("scenario_topic", "/grasp/scenario")
        # Read on every request (not cached), so this one can be toggled while running:
        #   ros2 param set /grasppoint enable_pose_output true
        self.declare_parameter("enable_pose_output", False)

        algorithm = self.get_parameter("algorithm").value.lower()
        if algorithm not in ALGORITHMS:
            raise ValueError(f"algorithm must be one of {sorted(ALGORITHMS)}, got {algorithm!r}")

        model_path = Path(self.get_parameter("model_path").value)
        if not model_path.is_file():
            raise FileNotFoundError(f"Model not found: {model_path}")

        # ---------------- environment + policy
        # residual=True must match training. The other flags only matter for sampled scenarios;
        # a scenario passed to reset() is used as is.
        self.env = GraspPointEnv(residual=True, feasible_only=False, obs_noise=False)

        # device="cpu": a tiny MLP, no reason to initialise CUDA inside a ROS node
        self.model = ALGORITHMS[algorithm].load(str(model_path), device="cpu")
        self._check_model_matches_env()
        self.get_logger().info(f"Loaded {algorithm.upper()} model: {model_path}")

        # ---------------- publishers
        self.left_pub = self.create_publisher(PoseStamped, "/RL/leftGraspPoseStamped", 10)
        self.right_pub = self.create_publisher(PoseStamped, "/RL/rightGraspPoseStamped", 10)
        self.valid_pub = self.create_publisher(Bool, "/RL/grasp_valid", 10)

        # ---------------- subscriber: the scenario is streaming data, so it is a topic
        # depth=1: while IK is running only the newest scenario is kept, not a backlog of stale ones.
        # The default single-threaded executor runs callbacks one at a time, so self.env (stateful
        # MuJoCo data) is never touched concurrently. Add a lock if you switch to MultiThreadedExecutor.
        topic = self.get_parameter("scenario_topic").value
        self.create_subscription(String, topic, self.scenario_callback, QoSProfile(depth=1))
        self.get_logger().info(f"Grasp node ready. Listening on {topic}")

    def _check_model_matches_env(self):
        for name in ("observation_space", "action_space"):
            got = getattr(self.model, name).shape
            want = getattr(self.env, name).shape
            if got != want:
                raise ValueError(f"Model {name} {got} does not match environment {want}")

    # ======================================================
    # Request handling
    # ======================================================

    def scenario_callback(self, msg):
        t0 = time.perf_counter()
        try:
            scenario = self.parse_scenario(msg.data)
            action, poses = self.plan(scenario)
        except ScenarioError as e:
            self.reject(f"Bad scenario: {e}")
            return
        except Exception as e:
            self.reject(f"Grasp processing failed: {e}\n{traceback.format_exc()}")
            return

        dt_ms = (time.perf_counter() - t0) * 1000.0

        # MuJoCo-side checks (simulated IK + camera view), not physical robot IK validation.
        if not poses["reachable"] or not poses["in_view"]:
            self.publish_valid(False)
            self.get_logger().warn(
                f"No valid grasp: reachable={poses['reachable']}, in_view={poses['in_view']}, "
                f"IK error={poses['ik_error_mm']} mm ({dt_ms:.0f} ms)",
                throttle_duration_sec=1.0,
            )
            return

        self.publish_result(poses)
        self.get_logger().info(
            f"Grasp OK in {dt_ms:.0f} ms, action={np.round(action, 3).tolist()}, "
            f"IK error={poses['ik_error_mm']} mm",
            throttle_duration_sec=1.0,
        )

    def reject(self, text):
        self.publish_valid(False)
        self.get_logger().error(text, throttle_duration_sec=1.0)

    # ======================================================
    # Scenario parsing / validation
    # ======================================================

    @staticmethod
    def _array(value, shape, name):
        try:
            arr = np.asarray(value, dtype=float)
        except (TypeError, ValueError) as e:
            raise ScenarioError(f"{name} is not numeric") from e
        if arr.shape != shape:
            raise ScenarioError(f"{name} must have shape {shape}, got {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ScenarioError(f"{name} contains NaN or inf")
        return arr

    @staticmethod
    def _positive(value, name):
        try:
            x = float(value)
        except (TypeError, ValueError) as e:
            raise ScenarioError(f"{name} is not numeric") from e
        if not np.isfinite(x) or x <= 0:
            raise ScenarioError(f"{name} must be positive")
        return x

    def parse_scenario(self, text):
        try:
            raw = json.loads(text)
        except json.JSONDecodeError as e:
            raise ScenarioError(f"invalid JSON ({e})") from e
        if not isinstance(raw, dict):
            raise ScenarioError("scenario must be a JSON object")

        missing = [k for k in REQUIRED_KEYS if k not in raw]
        if missing:
            raise ScenarioError(f"missing fields {missing}")

        s = dict(raw)  # keep any extra keys (hand_radius, obj_xy, ...) for the env
        s["pos"] = self._array(raw["pos"], (3,), "pos")
        s["rpy"] = self._array(raw["rpy"], (3,), "rpy")
        s["hands"] = self._array(raw["hands"], (2, 3), "hands")
        s["tray_l"] = self._positive(raw["tray_l"], "tray_l")
        s["tray_w"] = self._positive(raw["tray_w"], "tray_w")

        if raw.get("visible") is not None:
            s["visible"] = tuple(self._array(raw["visible"], (2,), "visible"))

        # The env defaults to a portrait tray when this is missing, which swaps depth and width
        # for a landscape tray. Better for perception to always send it.
        if "landscape" in raw:
            s["landscape"] = bool(raw["landscape"])
        else:
            self.get_logger().warn(
                "Scenario has no 'landscape' field; assuming portrait", throttle_duration_sec=5.0
            )
        return s

    # ======================================================
    # Inference
    # ======================================================

    def plan(self, scenario):
        obs, _ = self.env.reset(options={"scenario": scenario})
        action, _ = self.model.predict(obs, deterministic=True)
        action = np.asarray(action, dtype=float).reshape(-1)
        if not np.all(np.isfinite(action)):
            raise RuntimeError("policy produced a non-finite action")
        action = np.clip(action, -1.0, 1.0)
        return action, self.env.grasp_poses(action)

    # ======================================================
    # Output
    # ======================================================

    def publish_result(self, poses):
        stamp = self.get_clock().now().to_msg()  # one stamp, so left and right match
        left = self.to_pose_stamped(poses["left"]["grasp"], poses["frame"], stamp)
        right = self.to_pose_stamped(poses["right"]["grasp"], poses["frame"], stamp)

        if self.get_parameter("enable_pose_output").value:
            # poses first, valid flag last: a consumer that reacts to `valid` finds them already sent
            self.left_pub.publish(left)
            self.right_pub.publish(right)
        else:
            self.get_logger().warn(
                "Pose output disabled (enable_pose_output=false); publishing valid only",
                throttle_duration_sec=10.0,
            )
        self.publish_valid(True)

    @staticmethod
    def to_pose_stamped(pose_data, frame_id, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id

        x, y, z = pose_data["pos"]
        qx, qy, qz, qw = pose_data["quat_xyzw"]
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
        msg.pose.orientation.x = float(qx)
        msg.pose.orientation.y = float(qy)
        msg.pose.orientation.z = float(qz)
        msg.pose.orientation.w = float(qw)
        return msg

    def publish_valid(self, valid):
        msg = Bool()
        msg.data = bool(valid)
        self.valid_pub.publish(msg)

    def destroy_node(self):
        env = getattr(self, "env", None)
        if env is not None:
            env.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GraspPoint()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
