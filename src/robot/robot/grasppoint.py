
#!/usr/bin/env python3

import json
import sys
from pathlib import Path

import numpy as np
import rclpy

from rclpy.node import Node

from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped

from stable_baselines3 import PPO, SAC


class GraspNode(Node):

    def __init__(self):
        super().__init__("grasp_node")

        # --------------------------------------------------
        # Parameters
        # --------------------------------------------------

        self.declare_parameter("algorithm", "ppo")

        default_model = (
            Path(__file__).resolve().parent
            / "rl_package"
            / "models"
            / "grasp_point_ppo.zip"
        )

        self.declare_parameter("model_path", str(default_model))
        self.declare_parameter("scenario_topic", "/grasp/scenario")
        self.declare_parameter("enable_pose_output", False)

        self.algorithm = (
            self.get_parameter("algorithm").value.lower()
        )

        self.model_path = Path(
            self.get_parameter("model_path").value
        )

        self.enable_pose_output = (
            self.get_parameter("enable_pose_output").value
        )

        # --------------------------------------------------
        # Import RL environment
        # --------------------------------------------------

        self.rl_dir = Path(__file__).resolve().parent / "rl_package"

        if not self.rl_dir.is_dir():
            raise FileNotFoundError(
                f"RL package not found: {self.rl_dir}"
            )

        # The original RL files use sibling imports such as
        # import front_grasp and import grasp_test.
        # Add the repository directory to Python's import path.

        sys.path.insert(0, str(self.rl_dir))

        from rl_package.grasp_rl_env import GraspPointEnv

        self.env = GraspPointEnv(
            residual=True,
            feasible_only=False,
            obs_noise=False,
        )

        # --------------------------------------------------
        # Load trained policy
        # --------------------------------------------------

        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"Model not found: {self.model_path}"
            )

        if self.algorithm == "ppo":
            self.model = PPO.load(str(self.model_path))

        elif self.algorithm == "sac":
            self.model = SAC.load(str(self.model_path))

        else:
            raise ValueError(
                "algorithm must be either 'ppo' or 'sac'"
            )

        self.get_logger().info(
            f"Loaded {self.algorithm.upper()} model: "
            f"{self.model_path}"
        )

        # --------------------------------------------------
        # Publishers
        # --------------------------------------------------

        self.left_pub = self.create_publisher(
            PoseStamped,
            "/RL/leftGraspPoseStamped",
            10,
        )

        self.right_pub = self.create_publisher(
            PoseStamped,
            "/RL/rightGraspPoseStamped",
            10,
        )

        self.valid_pub = self.create_publisher(
            Bool,
            "/RL/grasp_valid",
            10,
        )

        # --------------------------------------------------
        # Subscriber
        # --------------------------------------------------

        scenario_topic = (
            self.get_parameter("scenario_topic").value
        )

        self.scenario_sub = self.create_subscription(
            String,
            scenario_topic,
            self.scenario_callback,
            10,
        )

        self.get_logger().info(
            f"Grasp node ready. Listening on {scenario_topic}"
        )

    # ======================================================
    # Scenario processing
    # ======================================================

    def scenario_callback(self, msg):

        try:
            scenario = json.loads(msg.data)

            self.process_scenario(scenario)

        except Exception as e:
            self.publish_valid(False)

            self.get_logger().error(
                f"Grasp processing failed: {e}"
            )

    def validate_scenario(self, scenario):

        required = [
            "pos",
            "rpy",
            "hands",
            "tray_l",
            "tray_w",
        ]

        missing = [
            key for key in required
            if key not in scenario
        ]

        if missing:
            raise ValueError(
                f"Missing scenario fields: {missing}"
            )

        pos = np.asarray(scenario["pos"], dtype=float)
        rpy = np.asarray(scenario["rpy"], dtype=float)
        hands = np.asarray(scenario["hands"], dtype=float)

        if pos.shape != (3,):
            raise ValueError("pos must contain 3 values")

        if rpy.shape != (3,):
            raise ValueError("rpy must contain 3 values")

        if hands.shape != (2, 3):
            raise ValueError(
                "hands must have shape (2, 3)"
            )

        if not np.all(np.isfinite(pos)):
            raise ValueError("Invalid tray position")

        if not np.all(np.isfinite(rpy)):
            raise ValueError("Invalid tray orientation")

        if not np.all(np.isfinite(hands)):
            raise ValueError("Invalid hand positions")

        if not np.isfinite(scenario["tray_l"]) or scenario["tray_l"] <= 0:
            raise ValueError("tray_l must be positive")

        if not np.isfinite(scenario["tray_w"]) or scenario["tray_w"] <= 0:
            raise ValueError("tray_w must be positive")

        scenario["pos"] = pos
        scenario["rpy"] = rpy
        scenario["hands"] = hands

        return scenario

    # ======================================================
    # RL inference and grasp generation
    # ======================================================

    def process_scenario(self, scenario):

        scenario = self.validate_scenario(scenario)

        # Generate the 23-dimensional observation
        obs, _ = self.env.reset(
            options={
                "scenario": scenario
            }
        )

        if obs.shape != (23,):
            raise ValueError(
                f"Unexpected observation shape: {obs.shape}"
            )

        # RL inference
        action, _ = self.model.predict(
            obs,
            deterministic=True,
        )

        action = np.asarray(action, dtype=float).reshape(-1)

        if action.shape != (3,):
            raise ValueError(
                f"Unexpected action shape: {action.shape}"
            )

        if not np.all(np.isfinite(action)):
            raise ValueError("Policy produced invalid action")

        action = np.clip(action, -1.0, 1.0)

        # Convert RL action into two grasp poses
        poses = self.env.grasp_poses(action)

        self.get_logger().info(
            f"RL action: {np.round(action, 4).tolist()}"
        )

        # Check the environment's reachability and camera-view
        # constraints. This is MuJoCo-based validation, not
        # physical robot IK validation.
        if not poses["reachable"] or not poses["in_view"]:
            self.publish_valid(False)

            self.get_logger().warn(
                "No valid grasp: "
                f"reachable={poses['reachable']}, "
                f"in_view={poses['in_view']}, "
                f"IK error={poses['ik_error_mm']} mm"
            )

            return

        # Generate PoseStamped messages
        left_pose = self.to_pose_stamped(
            poses["left"]["grasp"],
            poses["frame"],
        )

        right_pose = self.to_pose_stamped(
            poses["right"]["grasp"],
            poses["frame"],
        )

        # Publish only when explicitly enabled
        if self.enable_pose_output:
            self.left_pub.publish(left_pose)
            self.right_pub.publish(right_pose)

        self.publish_valid(True)

        self.get_logger().info(
            "Grasp generated successfully\n"
            f"Left: {left_pose.pose.position}\n"
            f"Right: {right_pose.pose.position}\n"
            f"MuJoCo IK error: {poses['ik_error_mm']} mm"
        )

        if not self.enable_pose_output:
            self.get_logger().warn(
                "Pose output disabled. "
                "Set enable_pose_output:=true to publish."
            )

    # ======================================================
    # Pose conversion
    # ======================================================

    def to_pose_stamped(self, pose_data, frame_id):

        msg = PoseStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = frame_id

        p = pose_data["pos"]
        q = pose_data["quat_xyzw"]

        msg.pose.position.x = float(p[0])
        msg.pose.position.y = float(p[1])
        msg.pose.position.z = float(p[2])

        msg.pose.orientation.x = float(q[0])
        msg.pose.orientation.y = float(q[1])
        msg.pose.orientation.z = float(q[2])
        msg.pose.orientation.w = float(q[3])

        return msg

    # ======================================================
    # Status
    # ======================================================

    def publish_valid(self, valid):

        msg = Bool()
        msg.data = bool(valid)

        self.valid_pub.publish(msg)

    def destroy_node(self):

        if hasattr(self, "env"):
            if hasattr(self.env, "close"):
                self.env.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = GraspNode()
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
