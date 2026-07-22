import time
import unittest

import numpy as np
import zmq

from gello.agents.ffg_glove_agent import FFGGloveAgent
from gello.hand_io import (
    MSG_GLOVE_COMMAND,
    MSG_HAND_COMMAND,
    MSG_HAND_TELEMETRY,
    TOUCH_DIM,
    TOUCH_SHAPE,
    TOUCH_SOURCE_MATRIX,
    make_message,
)
from gello.robots.linker_hand import LinkerHandRobot


def _random_bound_port(socket: zmq.Socket) -> int:
    socket.bind("tcp://127.0.0.1:*")
    endpoint = socket.getsockopt_string(zmq.LAST_ENDPOINT)
    return int(endpoint.rsplit(":", 1)[1])


class ROS2HandWrapperTest(unittest.TestCase):
    def test_ffg_agent_receives_json_command(self) -> None:
        context = zmq.Context()
        publisher = context.socket(zmq.PUB)
        publisher.setsockopt(zmq.LINGER, 0)
        port = _random_bound_port(publisher)
        agent = FFGGloveAgent(port=port)
        expected = [10, 20, 30, 40, 50, 60]
        try:
            # PUB/SUB subscription propagation is asynchronous, so send until ready.
            deadline = time.monotonic() + 2.0
            sequence = 0
            while not agent.is_ready() and time.monotonic() < deadline:
                sequence += 1
                publisher.send_json(
                    make_message(
                        MSG_GLOVE_COMMAND,
                        sequence,
                        time.time(),
                        position=expected,
                    )
                )
                time.sleep(0.02)
            self.assertTrue(agent.is_ready())
            np.testing.assert_allclose(agent.act({}), expected)
        finally:
            agent.close()
            publisher.close(0)
            context.term()

    def test_linker_hand_wrapper_command_and_telemetry(self) -> None:
        context = zmq.Context()
        telemetry_pub = context.socket(zmq.PUB)
        telemetry_pub.setsockopt(zmq.LINGER, 0)
        telemetry_port = _random_bound_port(telemetry_pub)

        command_sub = context.socket(zmq.SUB)
        command_sub.setsockopt(zmq.LINGER, 0)
        command_sub.setsockopt(zmq.RCVTIMEO, 2000)
        command_sub.setsockopt_string(zmq.SUBSCRIBE, "")
        command_port = _random_bound_port(command_sub)

        hand = LinkerHandRobot(
            telemetry_port=telemetry_port,
            command_port=command_port,
            control_hz=50,
        )
        state = [101, 102, 103, 104, 105, 106]
        touch = np.arange(TOUCH_DIM, dtype=np.float64).reshape(TOUCH_SHAPE)
        target = np.asarray([11, 22, 33, 44, 55, 66], dtype=np.float64)
        try:
            deadline = time.monotonic() + 2.0
            sequence = 0
            while not hand.bridge_ready() and time.monotonic() < deadline:
                sequence += 1
                telemetry_pub.send_json(
                    make_message(
                        MSG_HAND_TELEMETRY,
                        sequence,
                        time.time(),
                        position=state,
                        velocity=[0] * 6,
                        touch=touch.reshape(-1).tolist(),
                        touch_shape=list(TOUCH_SHAPE),
                        touch_source=TOUCH_SOURCE_MATRIX,
                        touch_source_time=time.time(),
                    )
                )
                time.sleep(0.02)
            self.assertTrue(hand.bridge_ready())
            np.testing.assert_allclose(hand.get_joint_state(), state)
            np.testing.assert_allclose(hand.get_touch_state(), touch)
            self.assertTrue(hand.touch_ready())

            hand.command_joint_state(target)
            command = command_sub.recv_json()
            self.assertEqual(command["type"], MSG_HAND_COMMAND)
            np.testing.assert_allclose(command["position"], target)
        finally:
            hand.close()
            telemetry_pub.close(0)
            command_sub.close(0)
            context.term()


if __name__ == "__main__":
    unittest.main()
