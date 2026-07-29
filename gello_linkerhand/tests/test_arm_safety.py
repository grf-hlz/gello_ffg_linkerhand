import unittest

import numpy as np

from gello.agents.gello_agent import GelloArmButtonAgent
from gello.robots.dynamixel import DynamixelRobot
from gello.utils.arm_safety import ArmControlMode, ArmSafetyController


class _SequenceAgent:
    def __init__(self, states):
        self._states = iter(states)

    def act(self, obs):
        del obs
        return np.asarray(next(self._states), dtype=np.float64)


class _ValiditySequenceAgent:
    def __init__(self, samples):
        self._samples = iter(samples)
        self._gripper_sample_initialized = False

    @property
    def gripper_sample_initialized(self):
        return self._gripper_sample_initialized

    def act(self, obs):
        del obs
        state, initialized = next(self._samples)
        self._gripper_sample_initialized = initialized
        return np.asarray(state, dtype=np.float64)


class _JointStateDriver:
    def __init__(self, joints):
        self.joints = np.asarray(joints, dtype=np.float64)

    def get_joints(self):
        return self.joints.copy()

    def close(self):
        pass


class GelloArmButtonAgentTest(unittest.TestCase):
    def test_six_dimensional_start_joints_work_with_gripper_button(self) -> None:
        robot = DynamixelRobot(
            joint_ids=(1, 2, 3, 4, 5, 6),
            joint_offsets=np.zeros(6),
            joint_signs=np.ones(6),
            gripper_config=(7, 0, 90),
            start_joints=np.zeros(6),
            real=False,
        )
        try:
            self.assertEqual(robot.num_dofs(), 7)
            self.assertEqual(robot.get_joint_state().shape, (7,))
        finally:
            robot.close()

    def test_missing_optional_gripper_sample_keeps_arm_live(self) -> None:
        robot = DynamixelRobot(
            joint_ids=(1, 2, 3, 4, 5, 6),
            joint_offsets=np.zeros(6),
            joint_signs=np.ones(6),
            gripper_config=(7, 0, 90),
            real=False,
        )
        try:
            robot._driver = _JointStateDriver(
                [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, np.nan]
            )
            state = robot.get_joint_state()
            np.testing.assert_allclose(
                state[:6], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
            )
            self.assertEqual(state[-1], 0.0)
            self.assertFalse(robot.gripper_sample_initialized)

            robot._driver.joints[-1] = np.pi / 2
            state = robot.get_joint_state()
            self.assertGreater(state[-1], 0.9)
            self.assertTrue(robot.gripper_sample_initialized)
        finally:
            robot.close()

    def test_gripper_hysteresis_emits_one_event_per_press(self) -> None:
        raw_states = [
            [1, 2, 3, 4, 5, 6, 0.0],
            [1, 2, 3, 4, 5, 6, 0.8],
            [1, 2, 3, 4, 5, 6, 0.9],
            [1, 2, 3, 4, 5, 6, 0.2],
            [1, 2, 3, 4, 5, 6, 0.9],
        ]
        agent = GelloArmButtonAgent(
            _SequenceAgent(raw_states),
            debounce_sec=0,
        )

        np.testing.assert_array_equal(agent.act({}), np.arange(1, 7))
        self.assertFalse(agent.consume_gripper_press())

        agent.act({})
        self.assertTrue(agent.consume_gripper_press())
        self.assertFalse(agent.consume_gripper_press())

        agent.act({})
        self.assertFalse(agent.consume_gripper_press())
        agent.act({})
        self.assertFalse(agent.consume_gripper_press())
        agent.act({})
        self.assertTrue(agent.consume_gripper_press())

    def test_initially_closed_gripper_does_not_emit_startup_event(self) -> None:
        agent = GelloArmButtonAgent(
            _SequenceAgent(
                [
                    [0, 0, 0, 0, 0, 0, 1.0],
                    [0, 0, 0, 0, 0, 0, 0.0],
                    [0, 0, 0, 0, 0, 0, 1.0],
                ]
            ),
            debounce_sec=0,
        )

        agent.act({})
        self.assertFalse(agent.consume_gripper_press())
        agent.act({})
        agent.act({})
        self.assertTrue(agent.consume_gripper_press())

    def test_gripper_recovery_does_not_emit_false_startup_press(self) -> None:
        agent = GelloArmButtonAgent(
            _ValiditySequenceAgent(
                [
                    ([0, 0, 0, 0, 0, 0, 0.0], False),
                    ([0, 0, 0, 0, 0, 0, 1.0], True),
                    ([0, 0, 0, 0, 0, 0, 0.0], True),
                    ([0, 0, 0, 0, 0, 0, 1.0], True),
                ]
            ),
            debounce_sec=0,
        )

        agent.act({})
        self.assertFalse(agent.consume_gripper_press())
        agent.act({})
        self.assertFalse(agent.consume_gripper_press())
        agent.act({})
        agent.act({})
        self.assertTrue(agent.consume_gripper_press())


class ArmSafetyControllerTest(unittest.TestCase):
    def _obs(self, arm):
        return {"joint_positions": np.r_[arm, [100.0, 101.0]]}

    def test_default_reset_speed_is_faster_but_still_limited(self) -> None:
        controller = ArmSafetyController(message_sink=None)
        self.assertAlmostEqual(controller.max_step_rad, 0.015)

    def test_button_pause_then_home_and_smooth_resume(self) -> None:
        messages = []
        controller = ArmSafetyController(
            home_joints=np.array([0.0, -0.03]),
            max_step_rad=0.01,
            completion_tolerance_rad=1e-9,
            message_sink=messages.append,
        )
        requested = np.array([0.04, -0.03, 200.0, 201.0])
        current = np.array([0.02, 0.0])

        paused = controller.filter_action(
            self._obs(current),
            requested,
            toggle_pause_requested=True,
        )
        self.assertEqual(controller.mode, ArmControlMode.PAUSED)
        np.testing.assert_allclose(paused[:2], current)
        np.testing.assert_allclose(paused[2:], requested[2:])

        held = controller.filter_action(self._obs(current), requested)
        np.testing.assert_allclose(held[:2], current)

        output = controller.filter_action(
            self._obs(current),
            requested,
            toggle_pause_requested=True,
        )
        self.assertEqual(controller.mode, ArmControlMode.RESETTING_TO_FOLLOW)

        for _ in range(20):
            previous = current.copy()
            current = output[:2].copy()
            self.assertLessEqual(
                float(np.max(np.abs(current - previous))),
                controller.max_step_rad + 1e-12,
            )
            output = controller.filter_action(self._obs(current), requested)
            np.testing.assert_allclose(output[2:], requested[2:])
            if controller.mode == ArmControlMode.FOLLOWING:
                break

        self.assertEqual(controller.mode, ArmControlMode.FOLLOWING)
        np.testing.assert_allclose(output[:2], requested[:2])
        self.assertTrue(any("已暂停" in message for message in messages))
        self.assertTrue(any("平滑恢复" in message for message in messages))

    def test_space_always_homes_then_stays_paused(self) -> None:
        controller = ArmSafetyController(
            home_joints=np.array([0.0, 0.02]),
            max_step_rad=0.01,
            completion_tolerance_rad=1e-9,
            message_sink=None,
        )
        requested = np.array([0.5, 0.5, 200.0, 201.0])
        current = np.array([0.0, 0.0])

        output = controller.filter_action(
            self._obs(current),
            requested,
            reset_requested=True,
        )
        for _ in range(10):
            current = output[:2].copy()
            output = controller.filter_action(self._obs(current), requested)
            if controller.mode == ArmControlMode.PAUSED:
                break

        self.assertEqual(controller.mode, ArmControlMode.PAUSED)
        np.testing.assert_allclose(output[:2], [0.0, 0.02])
        np.testing.assert_allclose(output[2:], requested[2:])

        held = controller.filter_action(
            self._obs(np.array([0.0, 0.02])),
            np.array([-0.5, -0.5, 123.0, 124.0]),
        )
        np.testing.assert_allclose(held[:2], [0.0, 0.02])
        np.testing.assert_allclose(held[2:], [123.0, 124.0])


if __name__ == "__main__":
    unittest.main()
