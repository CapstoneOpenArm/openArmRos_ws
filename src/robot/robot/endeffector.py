#!/usr/bin/env python3
"""ROS 2 end-effector pose node (Pinocchio forward kinematics).

    sub  joint_states        sensor_msgs/JointState   (URDF radians; partial msgs OK)
    pub  ~/right/ee_pose     geometry_msgs/PoseStamped  (grasp frame in base frame)
    pub  ~/left/ee_pose      geometry_msgs/PoseStamped
    (optional) TF: base_frame -> openarm_{side}_grasp

The end effector is the same "grasp frame" used in ik_meshcat.py: the hand TCP frame
offset `tool_z` metres along its +z axis (the gripper approach axis), i.e. the middle
of the gripper. Pose is expressed in `base_frame` (default: the URDF root link).

Joint names are matched against the URDF, so the node accepts the output of the
hardware node (which publishes only the arms it could read) or of any other source.
An arm's pose is published only once all 7 of its joints have been received.

Run:
    ros2 run <pkg> openarm_ee_node --ros-args \
        -p urdf_path:=/abs/path/to/v1.urdf -r joint_states:=/joint_states
"""

import numpy as np
import pinocchio as pin
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from pathlib import Path


SIDES = ("right", "left")
TIP = {"right": "openarm_right_hand_tcp", "left": "openarm_left_hand_tcp"}

REPO = Path(__file__).resolve().parents[3]
print(f"REPO: {REPO}")
DEFAULT_URDF = REPO / "src/openarm_description/assets/robot/openarm_v1.0/urdf/example/v1.urdf"
print(f"DEFAULT_URDF: {DEFAULT_URDF}")

class EndEffectorNode(Node):
    def __init__(self):
        super().__init__("end_effector_node")

        self.declare_parameter("urdf_path", "")
        self.declare_parameter("tool_z", 0.15)          # grasp-centre offset along link7 +z (m)
        self.declare_parameter("arms", "both")          # right | left | both
        self.declare_parameter("base_frame", "")        # "" -> URDF root link name
        self.declare_parameter("publish_tf", False)

        urdf = self.get_parameter("urdf_path").value
        if not urdf:
            urdf = DEFAULT_URDF
        if not Path(urdf).exists():
            raise RuntimeError(f"URDF file not found: {urdf}")
        
        arms = self.get_parameter("arms").value
        self.sides = list(SIDES) if arms == "both" else [arms]
        tool_z = self.get_parameter("tool_z").value

        # --- Pinocchio model (kinematics only: no meshes needed) ---------------
        self.model = pin.buildModelFromUrdf(urdf)
        self.data = self.model.createData()
        self.q = pin.neutral(self.model)
        # print((f"self.q  = {len(self.q)} DOF: {self.q}"))

        # root link name = first real frame after "universe"
        root = self.model.frames[1].name if len(self.model.frames) > 1 else "base"
        self.base_frame = self.get_parameter("base_frame").value or root

        # grasp frame per arm (hand_tcp offset by tool_z along its +z)
        self.ee_id = {}
        for s in self.sides:
            hand = TIP[s]
            if not self.model.existFrame(hand):
                raise RuntimeError(f"Frame {hand!r} not in URDF.")
            hid = self.model.getFrameId(hand)
            hf = self.model.frames[hid]
            placement = hf.placement * pin.SE3(np.eye(3), np.array([0.0, 0.0, tool_z]))
            gname = f"openarm_{s}_grasp"
            self.model.addFrame(pin.Frame(gname, hf.parentJoint, hid, placement,
                                          pin.FrameType.OP_FRAME))
            self.ee_id[s] = self.model.getFrameId(gname)
        self.data = self.model.createData()             # rebuild after adding frames

        # name -> q index for the 7 arm joints; track which have been received
        self.q_idx = {}
        for s in self.sides:
            for i in range(1, 8):
                n = f"openarm_{s}_joint{i}"
                self.q_idx[n] = self.model.joints[self.model.getJointId(n)].idx_q
        self.seen = {s: set() for s in self.sides}

        # --- ROS interfaces ----------------------------------------------------
        self.create_subscription(JointState, "hardware/joint_states", self.on_joint_state, 10)
        self.pubs = {s: self.create_publisher(PoseStamped, f"~/{s}/ee_pose", 10)
                     for s in self.sides}
        self.tf = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None

        self.get_logger().info(
            f"URDF loaded (nq={self.model.nq}); EE frames {list(self.ee_id.values())} "
            f"in '{self.base_frame}', tool_z={tool_z} m.")

    def on_joint_state(self, msg: JointState):
        updated = set()
        for name, pos in zip(msg.name, msg.position):
            idx = self.q_idx.get(name)
            # print(f"joint: {name}, pos: {pos}, idx: {idx}")
            if idx is None:                              # gripper, other robots, etc.
                continue
            self.q[idx] = pos
            side = "right" if "_right_" in name else "left"
            self.seen[side].add(name)
            updated.add(side)

        if not updated:
            return

        pin.framesForwardKinematics(self.model, self.data, self.q)

        for s in updated:
            if len(self.seen[s]) < 7:                    # wait for the whole arm once
                continue
            T = self.data.oMf[self.ee_id[s]]
            qx, qy, qz, qw = pin.Quaternion(T.rotation).coeffs()   # [x, y, z, w]

            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = self.base_frame
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = \
                (float(v) for v in T.translation)
            pose.pose.orientation.x = float(qx)
            pose.pose.orientation.y = float(qy)
            pose.pose.orientation.z = float(qz)
            pose.pose.orientation.w = float(qw)
            # print(f"Publishing {s} ee_pose: {round(pose.pose.position.x, 3)}, {round(pose.pose.position.y, 3)}, {round(pose.pose.position.z, 3)}")
            self.pubs[s].publish(pose) 

            if self.tf is not None:
                tf = TransformStamped()
                tf.header = pose.header, 
                tf.child_frame_id = f"openarm_{s}_grasp"
                tf.transform.translation.x = pose.pose.position.x
                tf.transform.translation.y = pose.pose.position.y
                tf.transform.translation.z = pose.pose.position.z
                tf.transform.rotation = pose.pose.orientation
                self.tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = EndEffectorNode()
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