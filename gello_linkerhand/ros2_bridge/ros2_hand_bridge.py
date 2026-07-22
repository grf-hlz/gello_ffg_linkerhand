#!/usr/bin/env python3
"""Bidirectional bridge between the two ROS 2 workspaces and gello.

Run this script with ROS 2 Jazzy active and both workspaces sourced.  It keeps
the Conda environment ROS-free while preserving the standard gello ``Agent`` and
``Robot`` abstractions.

ROS -> ZMQ:
    FFG retarget command, actual O6 state and the complete five-finger
    ``get_matrix_touch`` payload (5 fingers x 10 rows x 4 columns).
ZMQ -> ROS:
    O6 command selected by the gello control loop.

The hand driver must subscribe to a dedicated command topic (default
``/gello/right_hand_control_cmd``).  Remap the driver's original topic at launch
so the FFG publisher and this bridge never compete for the same subscriber.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import zmq

# Allow direct execution without installing gello into the ROS 2 interpreter.
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from gello.hand_io import (  # noqa: E402
    DEFAULT_GLOVE_PORT,
    DEFAULT_HAND_COMMAND_PORT,
    DEFAULT_HAND_TELEMETRY_PORT,
    MSG_GLOVE_COMMAND,
    MSG_HAND_COMMAND,
    MSG_HAND_TELEMETRY,
    O6_JOINT_NAMES,
    O6_NUM_DOFS,
    O6_SAFE_OPEN,
    TOUCH_DIM,
    TOUCH_SHAPE,
    TOUCH_SOURCE_MATRIX,
    coerce_matrix_touch,
    coerce_vector,
    make_message,
    normalize_matrix_touch,
    validate_message,
)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

DEFAULT_GLOVE_TOPIC = "/cb_right_hand_control_cmd"
DEFAULT_HAND_COMMAND_TOPIC = "/gello/right_hand_control_cmd"
DEFAULT_HAND_STATE_TOPIC = "/cb_right_hand_state"
DEFAULT_MATRIX_TOUCH_TOPIC = "/cb_right_hand_matrix_touch"


def _bind_endpoint(bind_host: str, port: int) -> str:
    if not 1 <= int(port) <= 65535:
        raise ValueError(f"端口超出范围: {port}")
    return f"tcp://{bind_host}:{int(port)}"


def _ros_stamp_seconds(message: JointState) -> float:
    stamp = message.header.stamp
    value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    return value if value > 0 else time.time()


def _matrix_stamp_seconds(payload: Mapping[str, Any]) -> float:
    """Read either SDK stamp spelling and fall back to callback wall time."""

    stamp = payload.get("stamp")
    if not isinstance(stamp, Mapping):
        return time.time()
    seconds = stamp.get("secs", stamp.get("sec", 0))
    nanoseconds = stamp.get("nsecs", stamp.get("nanosec", 0))
    try:
        value = float(seconds) + float(nanoseconds) * 1e-9
    except (TypeError, ValueError):
        return time.time()
    return value if value > 0 else time.time()


class ROS2HandBridge(Node):
    """Bridge ROS messages and versioned JSON ZMQ streams."""

    def __init__(
        self,
        *,
        glove_topic: str,
        hand_command_topic: str,
        hand_state_topic: str,
        matrix_touch_topic: str,
        bind_host: str,
        glove_port: int,
        telemetry_port: int,
        command_port: int,
    ) -> None:
        super().__init__("gello_ros2_hand_bridge")
        # ``rclpy.node.Node`` owns ``self._context``.  Keep the ZMQ context in
        # a distinct attribute so ROS timers and other entities still receive
        # the rclpy context created by ``Node.__init__``.
        self._zmq_context = zmq.Context()

        self._glove_pub = self._make_pub(_bind_endpoint(bind_host, glove_port))
        self._telemetry_pub = self._make_pub(
            _bind_endpoint(bind_host, telemetry_port)
        )
        self._command_sub = self._zmq_context.socket(zmq.SUB)
        self._command_sub.setsockopt(zmq.LINGER, 0)
        self._command_sub.setsockopt(zmq.CONFLATE, 1)
        self._command_sub.setsockopt_string(zmq.SUBSCRIBE, "")
        command_endpoint = _bind_endpoint(bind_host, command_port)
        self._command_sub.bind(command_endpoint)

        self._hand_command_pub = self.create_publisher(
            JointState, hand_command_topic, 10
        )
        self._glove_sub = self.create_subscription(
            JointState, glove_topic, self._on_glove_command, 10
        )
        self._state_sub = self.create_subscription(
            JointState, hand_state_topic, self._on_hand_state, 10
        )
        self._matrix_touch_sub = self.create_subscription(
            String, matrix_touch_topic, self._on_matrix_touch, 10
        )
        self._command_timer = self.create_timer(0.005, self._poll_hand_command)
        self._diagnostic_timer = self.create_timer(5.0, self._report_connections)

        self._position = list(O6_SAFE_OPEN)
        self._velocity = [0.0] * O6_NUM_DOFS
        self._touch = [0.0] * TOUCH_DIM
        self._touch_source = "none"
        self._state_source_time = 0.0
        self._touch_source_time = 0.0
        self._has_state = False
        self._glove_sequence = 0
        self._telemetry_sequence = 0
        self._command_count = 0
        self._diagnostic_count = 0

        self.get_logger().info(
            "ZMQ bridge ready: "
            f"glove=:{glove_port}, telemetry=:{telemetry_port}, "
            f"command={command_endpoint}"
        )
        self.get_logger().info(
            f"ROS topics: glove={glove_topic}, hand_command={hand_command_topic}, "
            f"state={hand_state_topic}, touch(matrix)={matrix_touch_topic}"
        )

    def _make_pub(self, endpoint: str) -> zmq.Socket:
        socket = self._zmq_context.socket(zmq.PUB)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.SNDHWM, 1)
        socket.bind(endpoint)
        return socket

    def _send_latest(self, socket: zmq.Socket, payload: dict[str, Any]) -> None:
        try:
            socket.send_json(payload, flags=zmq.NOBLOCK)
        except zmq.Again:
            # Dropping an old sample is preferable to adding teleoperation lag.
            pass
        except zmq.ZMQError as exc:
            self.get_logger().error(f"ZMQ 发送失败: {exc}")

    def _on_glove_command(self, message: JointState) -> None:
        try:
            position = coerce_vector(
                list(message.position),
                length=O6_NUM_DOFS,
                label="FFG JointState.position",
                minimum=0.0,
                maximum=255.0,
            )
        except ValueError as exc:
            self.get_logger().error(f"丢弃非法 FFG 命令: {exc}")
            return

        self._glove_sequence += 1
        payload = make_message(
            MSG_GLOVE_COMMAND,
            self._glove_sequence,
            time.time(),
            source_time=_ros_stamp_seconds(message),
            position=position,
            names=list(message.name),
        )
        self._send_latest(self._glove_pub, payload)
        if self._glove_sequence % 90 == 1:
            values = ", ".join(f"{value:.0f}" for value in position)
            self.get_logger().info(f"FFG 已转发 {self._glove_sequence} 帧: [{values}]")

    def _on_hand_state(self, message: JointState) -> None:
        try:
            position = coerce_vector(
                list(message.position),
                length=O6_NUM_DOFS,
                label="hand state position",
                minimum=0.0,
                maximum=255.0,
            )
            raw_velocity = (
                list(message.velocity)
                if len(message.velocity) == O6_NUM_DOFS
                else [0.0] * O6_NUM_DOFS
            )
            velocity = coerce_vector(
                raw_velocity,
                length=O6_NUM_DOFS,
                label="hand state velocity",
            )
        except ValueError as exc:
            self.get_logger().error(f"丢弃非法灵巧手状态: {exc}")
            return

        self._position = position
        self._velocity = velocity
        self._state_source_time = _ros_stamp_seconds(message)
        self._has_state = True
        self._publish_telemetry()

    def _on_matrix_touch(self, message: String) -> None:
        """Validate and forward all five O6 10x4 pressure matrices."""

        try:
            payload = json.loads(message.data)
            touch = normalize_matrix_touch(payload)
            # Re-check the wire representation here so shape metadata and
            # flattened length can never diverge inside one telemetry frame.
            self._touch = coerce_matrix_touch(touch, TOUCH_SHAPE)
            source_time = _matrix_stamp_seconds(payload)
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().error(f"丢弃非法 matrix_touch 触觉消息: {exc}")
            return
        self._touch_source = TOUCH_SOURCE_MATRIX
        self._touch_source_time = source_time
        self._publish_telemetry()

    def _publish_telemetry(self) -> None:
        if not self._has_state:
            return
        self._telemetry_sequence += 1
        payload = make_message(
            MSG_HAND_TELEMETRY,
            self._telemetry_sequence,
            time.time(),
            state_source_time=self._state_source_time,
            touch_source_time=self._touch_source_time,
            position=self._position,
            velocity=self._velocity,
            touch=self._touch,
            touch_shape=list(TOUCH_SHAPE),
            touch_source=self._touch_source,
        )
        self._send_latest(self._telemetry_pub, payload)

    def _poll_hand_command(self) -> None:
        try:
            payload = self._command_sub.recv_json(flags=zmq.NOBLOCK)
        except zmq.Again:
            return
        except zmq.ZMQError as exc:
            self.get_logger().error(f"ZMQ 命令接收失败: {exc}")
            return

        try:
            message = validate_message(payload, MSG_HAND_COMMAND)
            position = coerce_vector(
                message["position"],
                length=O6_NUM_DOFS,
                label="gello hand command",
                minimum=0.0,
                maximum=255.0,
                clip=True,
            )
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().error(f"丢弃非法 gello 手命令: {exc}")
            return

        ros_message = JointState()
        ros_message.header.stamp = self.get_clock().now().to_msg()
        ros_message.name = list(O6_JOINT_NAMES)
        ros_message.position = position
        # Empty velocity/effort means position-only control.  Sending zero speed
        # can be interpreted differently by SDK releases.
        ros_message.velocity = []
        ros_message.effort = []
        self._hand_command_pub.publish(ros_message)
        self._command_count += 1

    def _report_connections(self) -> None:
        """Make a missing remap or missing workspace visible instead of silent."""

        self._diagnostic_count += 1
        missing = []
        if self._glove_sub.get_publisher_count() == 0:
            missing.append("FFG publisher")
        if self._state_sub.get_publisher_count() == 0:
            missing.append("O6 state publisher")
        if self._matrix_touch_sub.get_publisher_count() == 0:
            missing.append("O6 matrix_touch publisher")
        if self._hand_command_pub.get_subscription_count() == 0:
            missing.append("O6 remapped command subscriber")
        if missing:
            self.get_logger().warn("ROS 连接未就绪: " + ", ".join(missing))
        elif self._diagnostic_count == 1:
            self.get_logger().info("ROS topic 连接检查通过")

    def close(self) -> None:
        for socket in (self._glove_pub, self._telemetry_pub, self._command_sub):
            socket.close(0)
        self._zmq_context.term()


def parse_args(argv: list[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(description="gello ROS 2 hand/FFG ZMQ bridge")
    parser.add_argument("--glove-topic", default=DEFAULT_GLOVE_TOPIC)
    parser.add_argument("--hand-command-topic", default=DEFAULT_HAND_COMMAND_TOPIC)
    parser.add_argument("--hand-state-topic", default=DEFAULT_HAND_STATE_TOPIC)
    parser.add_argument(
        "--matrix-touch-topic", default=DEFAULT_MATRIX_TOUCH_TOPIC
    )
    parser.add_argument("--bind-host", default="127.0.0.1")
    parser.add_argument("--glove-port", type=int, default=DEFAULT_GLOVE_PORT)
    parser.add_argument(
        "--telemetry-port", type=int, default=DEFAULT_HAND_TELEMETRY_PORT
    )
    parser.add_argument("--command-port", type=int, default=DEFAULT_HAND_COMMAND_PORT)
    return parser.parse_known_args(argv)


def main(argv: list[str] | None = None) -> None:
    args, ros_args = parse_args(argv)
    rclpy.init(args=ros_args)
    node = ROS2HandBridge(
        glove_topic=args.glove_topic,
        hand_command_topic=args.hand_command_topic,
        hand_state_topic=args.hand_state_topic,
        matrix_touch_topic=args.matrix_touch_topic,
        bind_host=args.bind_host,
        glove_port=args.glove_port,
        telemetry_port=args.telemetry_port,
        command_port=args.command_port,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
