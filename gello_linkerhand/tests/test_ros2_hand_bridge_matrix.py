import json
import socket
import threading
import time
import unittest
import uuid

import numpy as np

try:
    import rclpy
except ImportError:  # Conda intentionally has no ROS 2 Python packages.
    rclpy = None

from gello.hand_io import (
    MATRIX_TOUCH_COLUMNS,
    MATRIX_TOUCH_FINGER_KEYS,
    MATRIX_TOUCH_ROWS,
    TOUCH_DIM,
    TOUCH_SHAPE,
)


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _free_tcp_ports(count: int) -> list[int]:
    """Return distinct loopback ports for one integration-test instance."""

    ports: list[int] = []
    while len(ports) < count:
        port = _free_tcp_port()
        if port not in ports:
            ports.append(port)
    return ports


def _matrix_payload() -> dict:
    values = iter(range(TOUCH_DIM))
    payload = {
        key: [
            [next(values) for _ in range(MATRIX_TOUCH_COLUMNS)]
            for _ in range(MATRIX_TOUCH_ROWS)
        ]
        for key in MATRIX_TOUCH_FINGER_KEYS
    }
    now = time.time()
    payload["stamp"] = {
        "secs": int(now),
        "nsecs": int((now % 1.0) * 1e9),
    }
    return payload


@unittest.skipIf(rclpy is None, "需要 ROS 2 系统 Python")
class ROS2HandBridgeMatrixTest(unittest.TestCase):
    def test_ros_string_reaches_conda_wrapper_as_matrix(self) -> None:
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        from gello.robots.linker_hand import LinkerHandRobot
        from ros2_bridge.ros2_hand_bridge import ROS2HandBridge

        suffix = f"t_{uuid.uuid4().hex}"
        glove_topic = f"/test/{suffix}/glove"
        command_topic = f"/test/{suffix}/command"
        state_topic = f"/test/{suffix}/state"
        matrix_topic = f"/test/{suffix}/matrix_touch"
        glove_port, telemetry_port, command_port = _free_tcp_ports(3)

        rclpy.init()
        bridge = ROS2HandBridge(
            glove_topic=glove_topic,
            hand_command_topic=command_topic,
            hand_state_topic=state_topic,
            matrix_touch_topic=matrix_topic,
            bind_host="127.0.0.1",
            glove_port=glove_port,
            telemetry_port=telemetry_port,
            command_port=command_port,
        )
        source = Node(f"matrix_source_{suffix}")
        state_pub = source.create_publisher(JointState, state_topic, 10)
        matrix_pub = source.create_publisher(String, matrix_topic, 10)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(bridge)
        executor.add_node(source)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        hand = LinkerHandRobot(
            telemetry_port=telemetry_port,
            command_port=command_port,
            control_hz=50,
            state_timeout=1.0,
        )

        try:
            expected = np.arange(TOUCH_DIM, dtype=np.float64).reshape(TOUCH_SHAPE)
            deadline = time.monotonic() + 3.0
            while not hand.touch_ready() and time.monotonic() < deadline:
                state = JointState()
                state.header.stamp = source.get_clock().now().to_msg()
                state.position = [101.0, 102.0, 103.0, 104.0, 105.0, 106.0]
                state.velocity = [0.0] * 6
                state_pub.publish(state)

                matrix = String()
                matrix.data = json.dumps(_matrix_payload())
                matrix_pub.publish(matrix)
                time.sleep(0.03)

            self.assertTrue(hand.bridge_ready())
            self.assertTrue(hand.touch_ready())
            self.assertEqual(hand.get_touch_state().shape, TOUCH_SHAPE)
            np.testing.assert_allclose(hand.get_touch_state(), expected)
        finally:
            hand.close()
            executor.shutdown()
            spin_thread.join(timeout=1.0)
            executor.remove_node(source)
            executor.remove_node(bridge)
            source.destroy_node()
            bridge.close()
            bridge.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
