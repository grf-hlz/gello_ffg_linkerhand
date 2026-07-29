from threading import Event, Lock
import unittest

import numpy as np

from gello.dynamixel.driver import (
    MAX_CONSECUTIVE_READ_FAILURES,
    DynamixelDriver,
)


class _BrokenSyncRead:
    def txRxPacket(self):
        raise OSError("USB device disconnected")


class _TimeoutSyncRead:
    def txRxPacket(self):
        return -3001


class _SingleSuccessfulSyncRead:
    def __init__(self):
        self.stop_event = None
        self.available_addresses = []

    def txRxPacket(self):
        assert self.stop_event is not None
        self.stop_event.set()
        return 0

    def isAvailable(self, dxl_id, address, length):
        del dxl_id, length
        self.available_addresses.append(address)
        return True

    def getData(self, dxl_id, address, length):
        del dxl_id, length
        return 2048 if address == 132 else 0


class _TimeoutOptionalPacketHandler:
    def __init__(self):
        self.read_count = 0

    def read4ByteTxRx(self, port_handler, dxl_id, address):
        del port_handler, dxl_id, address
        self.read_count += 1
        return 0, -3001, 0


def _driver_for_read_test(sync_read) -> DynamixelDriver:
    driver = DynamixelDriver.__new__(DynamixelDriver)
    driver._ids = (1,)
    driver._required_ids = (1,)
    driver._optional_ids = ()
    driver._id_to_index = {1: 0}
    driver._optional_joint_angles = {}
    driver._optional_next_poll_monotonic = float("-inf")
    driver._optional_last_warning_monotonic = float("-inf")
    driver._optional_comm_unhealthy = False
    driver._read_velocity = True
    driver._read_period_seconds = 0.001
    driver._port = "/dev/test-gello"
    driver._lock = Lock()
    driver._stop_thread = Event()
    driver._read_error = None
    driver._groupSyncRead = sync_read
    driver._joint_angles = np.zeros(1, dtype=int)
    driver._velocities = np.zeros(1, dtype=int)
    driver._is_fake = False
    return driver


class DynamixelDisconnectTest(unittest.TestCase):
    def test_serial_disconnect_reaches_control_thread(self):
        driver = _driver_for_read_test(_BrokenSyncRead())

        driver._read_joint_states()

        self.assertTrue(driver._stop_thread.is_set())
        with self.assertRaisesRegex(RuntimeError, "GELLO Dynamixel 通信中断"):
            driver.get_joints()

    def test_repeated_comm_timeouts_stop_reader(self):
        driver = _driver_for_read_test(_TimeoutSyncRead())

        driver._read_joint_states()

        self.assertTrue(driver._stop_thread.is_set())
        self.assertIn(str(MAX_CONSECUTIVE_READ_FAILURES), str(driver._read_error))
        with self.assertRaisesRegex(RuntimeError, "consecutive reads"):
            driver.get_positions_and_velocities()

    def test_optional_timeout_does_not_invalidate_arm_sample(self):
        sync_read = _SingleSuccessfulSyncRead()
        driver = _driver_for_read_test(sync_read)
        sync_read.stop_event = driver._stop_thread
        driver._ids = (1, 7)
        driver._required_ids = (1,)
        driver._optional_ids = (7,)
        driver._id_to_index = {1: 0, 7: 1}
        driver._joint_angles = np.zeros(2, dtype=float)
        driver._velocities = np.zeros(2, dtype=float)
        driver._read_velocity = False
        driver._read_period_seconds = 1.0 / 30.0
        packet_handler = _TimeoutOptionalPacketHandler()
        driver._packetHandler = packet_handler
        driver._portHandler = object()

        driver._read_joint_states()
        driver._poll_optional_joint_positions()

        self.assertIsNone(driver._read_error)
        joints = driver.get_joints()
        self.assertAlmostEqual(joints[0], np.pi)
        self.assertTrue(np.isnan(joints[1]))
        self.assertTrue(driver._optional_comm_unhealthy)
        self.assertEqual(packet_handler.read_count, 1)
        self.assertNotIn(128, sync_read.available_addresses)
        self.assertIn(132, sync_read.available_addresses)


if __name__ == "__main__":
    unittest.main()
