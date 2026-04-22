from __future__ import annotations

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from joint_interfaces.msg import JointCommand
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray


class L1PolicyDebugPublishers:
    def __init__(self, node: Node, joint_names: list[str]):
        self.node = node
        self.joint_names = list(joint_names)
        self.pub_cmd_named = node.create_publisher(
            DiagnosticArray, "/hardware/joint_command_named", 10
        )
        self.pub_obs_base_ang_vel = node.create_publisher(
            Float32MultiArray, "/inference/obs/base_ang_vel", 10
        )
        self.pub_obs_projected_gravity = node.create_publisher(
            Float32MultiArray, "/inference/obs/projected_gravity", 10
        )
        self.pub_obs_last_action = node.create_publisher(
            JointState, "/inference/obs/last_action_isaac", 10
        )
        self.pub_obs_gait_phase = node.create_publisher(
            Float32MultiArray, "/inference/obs/gait_phase", 10
        )

    def publish_observation_terms(
        self,
        base_ang_vel: np.ndarray,
        projected_gravity: np.ndarray,
        last_action_isaac: np.ndarray,
        gait_phase: np.ndarray,
    ) -> None:
        self._publish_float_array(self.pub_obs_base_ang_vel, base_ang_vel)
        self._publish_float_array(
            self.pub_obs_projected_gravity, projected_gravity
        )
        self._publish_named_action(last_action_isaac)
        self._publish_float_array(self.pub_obs_gait_phase, gait_phase)

    def publish_joint_command(self, cmd: JointCommand) -> None:
        debug_msg = DiagnosticArray()
        debug_msg.header = cmd.header

        for i, name in enumerate(cmd.name):
            status = DiagnosticStatus()
            status.level = DiagnosticStatus.OK
            status.name = name
            status.message = "joint_command"
            status.hardware_id = ""
            status.values = [
                KeyValue(
                    key="position",
                    value=str(float(cmd.position[i]) if i < len(cmd.position) else 0.0),
                ),
                KeyValue(
                    key="velocity",
                    value=str(float(cmd.velocity[i]) if i < len(cmd.velocity) else 0.0),
                ),
                KeyValue(
                    key="torque",
                    value=str(float(cmd.torque[i]) if i < len(cmd.torque) else 0.0),
                ),
                KeyValue(
                    key="torque_feedforward",
                    value=str(
                        float(cmd.torque_feedforward[i])
                        if i < len(cmd.torque_feedforward)
                        else 0.0
                    ),
                ),
                KeyValue(
                    key="stiffness",
                    value=str(float(cmd.stiffness[i]) if i < len(cmd.stiffness) else 0.0),
                ),
                KeyValue(
                    key="damping",
                    value=str(float(cmd.damping[i]) if i < len(cmd.damping) else 0.0),
                ),
            ]
            debug_msg.status.append(status)

        self.pub_cmd_named.publish(debug_msg)

    def _publish_float_array(self, publisher, values: np.ndarray) -> None:
        msg = Float32MultiArray()
        msg.data = [float(v) for v in values]
        publisher.publish(msg)

    def _publish_named_action(self, values: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [float(v) for v in values]
        self.pub_obs_last_action.publish(msg)
