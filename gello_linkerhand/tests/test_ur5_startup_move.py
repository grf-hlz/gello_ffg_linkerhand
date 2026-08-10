import pickle
import unittest

import numpy as np

from experiments.run_teleop_linkerhand import (
    Args,
    _move_ur5_to_configured_start,
)
from gello.robots.ur import URRobot
from gello.robots.ur_with_hand import URWithHandRobot
from gello.zmq_core.robot_node import ZMQClientRobot


class ArgsValidationTest(unittest.TestCase):
    def test_start_joints_must_have_six_finite_values(self) -> None:
        with self.assertRaisesRegex(ValueError, "6 个关节角"):
            Args(start_joints=(0.0,) * 5)
        with self.assertRaisesRegex(ValueError, "NaN/Inf"):
            Args(start_joints=(0.0, 0.0, 0.0, 0.0, 0.0, np.nan))

    def test_startup_move_speed_has_safe_upper_bound(self) -> None:
        with self.assertRaisesRegex(ValueError, "startup-arm-speed"):
            Args(startup_arm_speed_rad_s=1.01)
        with self.assertRaisesRegex(ValueError, "startup-arm-acceleration"):
            Args(startup_arm_acceleration_rad_s2=2.01)


class _StartupRobot:
    def __init__(self, final_offset: float = 0.0) -> None:
        self.final_offset = final_offset
        self.calls = []

    def move_arm_to_joint_state(
        self,
        joint_state,
        *,
        speed_rad_s,
        acceleration_rad_s2,
    ):
        target = np.asarray(joint_state, dtype=np.float64)
        self.calls.append((target.copy(), speed_rad_s, acceleration_rad_s2))
        return target + self.final_offset


class StartupMoveTest(unittest.TestCase):
    def test_startup_move_forwards_target_and_medium_speed(self) -> None:
        robot = _StartupRobot(final_offset=0.005)
        target = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])

        actual = _move_ur5_to_configured_start(
            robot,
            target,
            speed_rad_s=0.5,
            acceleration_rad_s2=1.0,
        )

        self.assertEqual(len(robot.calls), 1)
        np.testing.assert_allclose(robot.calls[0][0], target)
        self.assertEqual(robot.calls[0][1:], (0.5, 1.0))
        np.testing.assert_allclose(actual, target + 0.005)

    def test_startup_move_rejects_not_reached_target(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "未到位"):
            _move_ur5_to_configured_start(
                _StartupRobot(final_offset=0.04),
                np.zeros(6),
                speed_rad_s=0.5,
                acceleration_rad_s2=1.0,
            )

    def test_missing_start_joints_does_not_command_robot(self) -> None:
        robot = _StartupRobot()
        self.assertIsNone(
            _move_ur5_to_configured_start(
                robot,
                None,
                speed_rad_s=0.5,
                acceleration_rad_s2=1.0,
            )
        )
        self.assertEqual(robot.calls, [])


class _FakeRTDEControl:
    def __init__(self, move_result=True) -> None:
        self.events = []
        self.move_result = move_result

    def servoStop(self) -> None:
        self.events.append(("servoStop",))

    def moveJ(self, target, speed, acceleration):
        self.events.append(("moveJ", target, speed, acceleration))
        return self.move_result


class _FakeRTDEReceive:
    def __init__(self, actual) -> None:
        self.actual = actual

    def getActualQ(self):
        return self.actual


class URRobotStartupMoveTest(unittest.TestCase):
    def test_movej_stops_servo_and_returns_actual_position(self) -> None:
        robot = object.__new__(URRobot)
        robot.robot = _FakeRTDEControl()
        robot.r_inter = _FakeRTDEReceive([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        target = np.asarray(robot.r_inter.actual)

        actual = robot.move_to_joint_state(
            target,
            speed_rad_s=0.5,
            acceleration_rad_s2=1.0,
        )

        self.assertEqual(robot.robot.events[0], ("servoStop",))
        self.assertEqual(
            robot.robot.events[1],
            ("moveJ", target.tolist(), 0.5, 1.0),
        )
        np.testing.assert_allclose(actual, target)

    def test_movej_false_result_is_an_error(self) -> None:
        robot = object.__new__(URRobot)
        robot.robot = _FakeRTDEControl(move_result=False)
        robot.r_inter = _FakeRTDEReceive(np.zeros(6))
        with self.assertRaisesRegex(RuntimeError, "拒绝执行"):
            robot.move_to_joint_state(np.zeros(6))


class _DirectArm:
    def __init__(self) -> None:
        self.calls = []

    def move_to_joint_state(self, target, **kwargs):
        self.calls.append((np.asarray(target).copy(), kwargs))
        return np.asarray(target)


class URWithHandStartupMoveTest(unittest.TestCase):
    def test_startup_move_delegates_only_to_ur_arm(self) -> None:
        robot = object.__new__(URWithHandRobot)
        robot._mock = False
        robot._ur = _DirectArm()
        robot._hand = object()
        target = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])

        actual = robot.move_arm_to_joint_state(
            target,
            speed_rad_s=0.5,
            acceleration_rad_s2=1.0,
        )

        self.assertEqual(len(robot._ur.calls), 1)
        np.testing.assert_allclose(robot._ur.calls[0][0], target)
        self.assertEqual(
            robot._ur.calls[0][1],
            {"speed_rad_s": 0.5, "acceleration_rad_s2": 1.0},
        )
        np.testing.assert_allclose(actual, target)


class _FakeZMQSocket:
    def __init__(self, reply) -> None:
        self.reply = reply
        self.request = None

    def send(self, payload) -> None:
        self.request = pickle.loads(payload)

    def recv(self):
        return pickle.dumps(self.reply)


class ZMQStartupMoveTest(unittest.TestCase):
    def test_client_sends_dedicated_startup_move_request(self) -> None:
        target = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
        client = object.__new__(ZMQClientRobot)
        client._socket = _FakeZMQSocket(target)

        actual = client.move_arm_to_joint_state(
            target,
            speed_rad_s=0.5,
            acceleration_rad_s2=1.0,
        )

        self.assertEqual(client._socket.request["method"], "move_arm_to_joint_state")
        np.testing.assert_allclose(
            client._socket.request["args"]["joint_state"], target
        )
        self.assertEqual(client._socket.request["args"]["speed_rad_s"], 0.5)
        self.assertEqual(
            client._socket.request["args"]["acceleration_rad_s2"], 1.0
        )
        np.testing.assert_allclose(actual, target)

    def test_client_propagates_server_error(self) -> None:
        client = object.__new__(ZMQClientRobot)
        client._socket = _FakeZMQSocket({"error": "protective stop"})
        with self.assertRaisesRegex(RuntimeError, "protective stop"):
            client.move_arm_to_joint_state(np.zeros(6))


if __name__ == "__main__":
    unittest.main()
