import os
import subprocess
import time
from threading import Event, Lock, Thread
from typing import Optional, Protocol, Sequence, Tuple

import numpy as np
from dynamixel_sdk.group_sync_read import GroupSyncRead
from dynamixel_sdk.group_sync_write import GroupSyncWrite
from dynamixel_sdk.packet_handler import PacketHandler
from dynamixel_sdk.port_handler import PortHandler
from dynamixel_sdk.robotis_def import (
    COMM_SUCCESS,
    DXL_HIBYTE,
    DXL_HIWORD,
    DXL_LOBYTE,
    DXL_LOWORD,
)

# Constants
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
LEN_GOAL_POSITION = 4
ADDR_PRESENT_POSITION = 132
LEN_PRESENT_POSITION = 4
TORQUE_ENABLE = 1
TORQUE_DISABLE = 0
# Additional control table addresses and lengths for current mode and velocities
ADDR_GOAL_CURRENT = 102
LEN_GOAL_CURRENT = 2
ADDR_PRESENT_VELOCITY = 128
LEN_PRESENT_VELOCITY = 4
ADDR_OPERATING_MODE = 11
CURRENT_CONTROL_MODE = 0
POSITION_CONTROL_MODE = 3
MAX_CONSECUTIVE_READ_FAILURES = 5
INITIAL_STATE_TIMEOUT_SECONDS = 2.0
OPTIONAL_READ_PERIOD_SECONDS = 0.1
OPTIONAL_FAILURE_RETRY_SECONDS = 0.5
OPTIONAL_WARNING_INTERVAL_SECONDS = 2.0

# Servo-specific mappings and limits
TORQUE_TO_CURRENT_MAPPING = {
    "XC330_T288_T": 1158.73,
    "XM430_W210_T": 1000 / 2.69,
}

# Servo specifications for current limits (in mA)
SERVO_CURRENT_LIMITS = {
    "XC330_T288_T": 1193,
    "XM430_W210_T": 1263,
}


class DynamixelDriverProtocol(Protocol):
    def set_joints(self, joint_angles: Sequence[float]):
        """Set the joint angles for the Dynamixel servos.

        Args:
            joint_angles (Sequence[float]): A list of joint angles.
        """
        ...

    def set_current(self, currents: Sequence[float]):
        """Set motor currents (mA) for current control mode."""
        ...

    def set_torque(self, torques: Sequence[float]):
        """Set joint torques (Nm), mapped to motor currents using servo mappings."""
        ...

    def set_operating_mode(self, mode: int):
        """Set the operating mode (e.g., CURRENT_CONTROL_MODE or POSITION_CONTROL_MODE)."""
        ...

    def verify_operating_mode(self, expected_mode: int):
        """Verify that servos are in the expected operating mode."""
        ...

    def torque_enabled(self) -> bool:
        """Check if torque is enabled for the Dynamixel servos.

        Returns:
            bool: True if torque is enabled, False if it is disabled.
        """
        ...

    def set_torque_mode(self, enable: bool):
        """Set the torque mode for the Dynamixel servos.

        Args:
            enable (bool): True to enable torque, False to disable.
        """
        ...

    def get_joints(self) -> np.ndarray:
        """Get the current joint angles in radians.

        Returns:
            np.ndarray: An array of joint angles.
        """
        ...

    def get_positions_and_velocities(self) -> Tuple[np.ndarray, np.ndarray]:
        """Get joint positions (rad) and velocities (rad/s)."""
        ...

    def close(self):
        """Close the driver."""


class FakeDynamixelDriver(DynamixelDriverProtocol):
    def __init__(self, ids: Sequence[int]):
        self._ids = ids
        self._joint_angles = np.zeros(len(ids), dtype=float)
        self._velocities = np.zeros(len(ids), dtype=float)
        self._currents = np.zeros(len(ids), dtype=float)
        self._torque_enabled = False

    def set_joints(self, joint_angles: Sequence[float]):
        if len(joint_angles) != len(self._ids):
            raise ValueError(
                "The length of joint_angles must match the number of servos"
            )
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set joint angles")
        self._joint_angles = np.array(joint_angles, dtype=float)

    def set_current(self, currents: Sequence[float]):
        if len(currents) != len(self._ids):
            raise ValueError("The length of currents must match the number of servos")
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set currents")
        self._currents = np.array(currents, dtype=float)

    def set_torque(self, torques: Sequence[float]):
        # For fake driver, treat torques as currents for storage
        self.set_current(torques)

    def set_operating_mode(self, mode: int):
        pass

    def verify_operating_mode(self, expected_mode: int):
        pass

    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def set_torque_mode(self, enable: bool):
        self._torque_enabled = enable

    def get_joints(self) -> np.ndarray:
        return self._joint_angles.copy()

    def get_positions_and_velocities(self) -> Tuple[np.ndarray, np.ndarray]:
        return self._joint_angles.copy(), self._velocities.copy()

    def get_positions(self) -> np.ndarray:
        return self.get_joints()

    def close(self):
        pass


class DynamixelDriver(DynamixelDriverProtocol):
    def __init__(
        self,
        ids: Sequence[int],
        servo_types: Optional[Sequence[str]] = None,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 57600,
        max_retries: int = 3,
        use_fake_fallback: bool = False,
        optional_ids: Optional[Sequence[int]] = None,
        read_velocity: bool = True,
        read_rate_hz: Optional[float] = None,
    ):
        """Initialize the DynamixelDriver class.

        Args:
            ids (Sequence[int]): A list of IDs for the Dynamixel servos.
            servo_types (Optional[Sequence[str]]): Optional servo model names for torque->current mapping.
            port (str): The USB port to connect to the arm.
            baudrate (int): The baudrate for communication.
            max_retries (int): Maximum number of initialization attempts.
            use_fake_fallback (bool): Whether to fall back to a fake driver. This
                must remain disabled for real teleoperation.
            optional_ids (Optional[Sequence[int]]): IDs whose read failures must
                not invalidate the required joint state. Optional IDs are polled
                separately and less frequently than the main sync-read group.
            read_velocity (bool): Whether the required sync read also requests
                velocity. Position-only mode reduces serial bus traffic.
            read_rate_hz (Optional[float]): Maximum required-group poll rate.
                None retains the legacy back-to-back behavior.
        """
        if read_rate_hz is not None and read_rate_hz <= 0:
            raise ValueError("read_rate_hz 必须大于 0")
        self._ids = tuple(ids)
        if len(set(self._ids)) != len(self._ids):
            raise ValueError(f"Dynamixel IDs 不能重复: {self._ids}")
        optional_id_set = set(optional_ids or ())
        unknown_optional_ids = optional_id_set.difference(self._ids)
        if unknown_optional_ids:
            raise ValueError(
                "optional_ids 必须包含在 ids 中，未知 ID: "
                f"{sorted(unknown_optional_ids)}"
            )
        self._optional_ids = tuple(
            dxl_id for dxl_id in self._ids if dxl_id in optional_id_set
        )
        self._required_ids = tuple(
            dxl_id for dxl_id in self._ids if dxl_id not in optional_id_set
        )
        if not self._required_ids:
            raise ValueError("至少需要一个非 optional 的 Dynamixel ID")
        self._id_to_index = {
            dxl_id: index for index, dxl_id in enumerate(self._ids)
        }
        self._optional_joint_angles: dict[int, int] = {}
        self._optional_next_poll_monotonic = float("-inf")
        self._optional_last_warning_monotonic = float("-inf")
        self._optional_comm_unhealthy = False
        self._joint_angles = None
        self._velocities = None
        self._lock = Lock()
        self._port = port
        self._baudrate = baudrate
        self._read_velocity = bool(read_velocity)
        self._read_period_seconds = (
            0.001 if read_rate_hz is None else 1.0 / float(read_rate_hz)
        )
        self._max_retries = max_retries
        self._use_fake_fallback = use_fake_fallback
        self._is_fake = False
        self._torque_enabled = False
        self._stop_thread = Event()
        self._reading_thread: Optional[Thread] = None
        self._read_error: Optional[Exception] = None

        # Optional torque-current mapping
        self._servo_types = list(servo_types) if servo_types is not None else None
        if self._servo_types is not None:
            self.torque_to_current_map = np.array(
                [TORQUE_TO_CURRENT_MAPPING[s] for s in self._servo_types]
            )
            self.current_limits = np.array(
                [SERVO_CURRENT_LIMITS[s] for s in self._servo_types]
            )
        else:
            self.torque_to_current_map = None
            self.current_limits = None

        # Initialize with retry logic
        if not self._initialize_with_retries():
            if self._use_fake_fallback:
                print("Using fake Dynamixel driver")
                self._initialize_fake_driver()
            else:
                raise RuntimeError(
                    "Failed to initialize Dynamixel driver after all retries"
                )

    def _initialize_with_retries(self) -> bool:
        """Initialize the Dynamixel driver with retry logic."""
        for attempt in range(self._max_retries):
            print(
                f"Attempting to initialize Dynamixel driver (attempt {attempt + 1}/{self._max_retries})"
            )

            try:
                self._initialize_hardware()
                print(f"Successfully initialized Dynamixel driver on {self._port}")
                return True
            except Exception as e:
                print(f"Failed to initialize Dynamixel driver: {e}")
                self._cleanup_hardware()
                if attempt < self._max_retries - 1:
                    print("Retrying in 2 seconds...")
                    time.sleep(2)
                else:
                    print("Max retries reached")

        return False

    def _initialize_hardware(self):
        """Initialize the hardware connection."""
        self._stop_thread.clear()
        self._read_error = None
        self._joint_angles = None
        self._velocities = None

        # Check and prepare port before connection
        self._prepare_port()

        # Initialize the port handler, packet handler, and group sync read/write
        self._portHandler = PortHandler(self._port)
        self._packetHandler = PacketHandler(2.0)
        read_address = (
            ADDR_PRESENT_VELOCITY
            if self._read_velocity
            else ADDR_PRESENT_POSITION
        )
        read_length = (
            LEN_PRESENT_VELOCITY + LEN_PRESENT_POSITION
            if self._read_velocity
            else LEN_PRESENT_POSITION
        )
        self._groupSyncRead = GroupSyncRead(
            self._portHandler,
            self._packetHandler,
            read_address,
            read_length,
        )
        # Separate writers for position and current
        self._groupSyncWrite = GroupSyncWrite(
            self._portHandler,
            self._packetHandler,
            ADDR_GOAL_POSITION,
            LEN_GOAL_POSITION,
        )
        self._groupSyncWriteCurrent = GroupSyncWrite(
            self._portHandler,
            self._packetHandler,
            ADDR_GOAL_CURRENT,
            LEN_GOAL_CURRENT,
        )

        # Open the port and set the baudrate
        if not self._portHandler.openPort():
            raise RuntimeError("Failed to open the port")

        if not self._portHandler.setBaudRate(self._baudrate):
            raise RuntimeError(f"Failed to change the baudrate, {self._baudrate}")

        # Keep optional inputs (for example the GELLO gripper button) out of
        # the required sync-read group. One flaky optional servo must never
        # invalidate the six arm-joint samples used for follower control.
        for dxl_id in self._required_ids:
            if not self._groupSyncRead.addParam(dxl_id):
                raise RuntimeError(
                    f"Failed to add parameter for Dynamixel with ID {dxl_id}"
                )

        # Disable torque for each Dynamixel servo. A timeout here means the
        # serial port opened but the hardware is not actually reachable.
        self.set_torque_mode(self._torque_enabled)
        self._start_reading_thread()

        deadline = time.monotonic() + INITIAL_STATE_TIMEOUT_SECONDS
        while self._joint_angles is None or self._velocities is None:
            self._raise_if_read_failed()
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "Timed out waiting for the first Dynamixel joint state"
                )
            time.sleep(0.01)

    def _initialize_fake_driver(self):
        """Initialize as a fake driver."""
        self._is_fake = True
        self._fake_joint_angles = np.zeros(len(self._ids), dtype=float)
        self._fake_velocities = np.zeros(len(self._ids), dtype=float)
        self._fake_currents = np.zeros(len(self._ids), dtype=float)

    def set_joints(self, joint_angles: Sequence[float]):
        if len(joint_angles) != len(self._ids):
            raise ValueError(
                "The length of joint_angles must match the number of servos"
            )
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set joint angles")

        if self._is_fake:
            self._fake_joint_angles = np.array(joint_angles)
            return

        for dxl_id, angle in zip(self._ids, joint_angles):
            # Convert the angle to the appropriate value for the servo
            position_value = int(angle * 2048 / np.pi)

            # Allocate goal position value into byte array
            param_goal_position = [
                DXL_LOBYTE(DXL_LOWORD(position_value)),
                DXL_HIBYTE(DXL_LOWORD(position_value)),
                DXL_LOBYTE(DXL_HIWORD(position_value)),
                DXL_HIBYTE(DXL_HIWORD(position_value)),
            ]

            # Add goal position value to the Syncwrite parameter storage
            dxl_addparam_result = self._groupSyncWrite.addParam(
                dxl_id, param_goal_position
            )
            if not dxl_addparam_result:
                raise RuntimeError(
                    f"Failed to set joint angle for Dynamixel with ID {dxl_id}"
                )

        # Syncwrite goal position
        dxl_comm_result = self._groupSyncWrite.txPacket()
        if dxl_comm_result != COMM_SUCCESS:
            raise RuntimeError("Failed to syncwrite goal position")

        # Clear syncwrite parameter storage
        self._groupSyncWrite.clearParam()

    def set_current(self, currents: Sequence[float]):
        if self._is_fake:
            if len(currents) != len(self._ids):
                raise ValueError(
                    "The length of currents must match the number of servos"
                )
            if not self._torque_enabled:
                raise RuntimeError("Torque must be enabled to set currents")
            self._fake_currents = np.array(currents, dtype=float)
            return

        if len(currents) != len(self._ids):
            raise ValueError("The length of currents must match the number of servos")
        if not self._torque_enabled:
            raise RuntimeError("Torque must be enabled to set currents")

        # Clip currents to servo-specific limits if available
        currents_array = np.array(currents)
        if self.current_limits is not None:
            currents_array = np.clip(
                currents_array, -self.current_limits, self.current_limits
            )

        with self._lock:
            for dxl_id, current in zip(self._ids, currents_array.tolist()):
                current_value = int(current)
                param_goal_current = [
                    DXL_LOBYTE(current_value),
                    DXL_HIBYTE(current_value),
                ]
                if not self._groupSyncWriteCurrent.addParam(dxl_id, param_goal_current):
                    raise RuntimeError(
                        f"Failed to set current for Dynamixel with ID {dxl_id}"
                    )
            dxl_comm_result = self._groupSyncWriteCurrent.txPacket()
            if dxl_comm_result != COMM_SUCCESS:
                raise RuntimeError("Failed to syncwrite goal current")
            self._groupSyncWriteCurrent.clearParam()

    def set_torque(self, torques: Sequence[float]):
        if self.torque_to_current_map is None:
            raise RuntimeError(
                "Torque-to-current mapping is not configured. Provide servo_types to the driver."
            )
        torques_array = np.array(torques)
        currents = (self.torque_to_current_map * torques_array).tolist()
        self.set_current(currents)

    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def set_torque_mode(self, enable: bool):
        if self._is_fake:
            self._torque_enabled = enable
            return

        torque_value = TORQUE_ENABLE if enable else TORQUE_DISABLE
        with self._lock:
            for dxl_id in self._ids:
                dxl_comm_result, dxl_error = self._packetHandler.write1ByteTxRx(
                    self._portHandler, dxl_id, ADDR_TORQUE_ENABLE, torque_value
                )
                if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                    print(dxl_comm_result)
                    print(dxl_error)
                    raise RuntimeError(
                        f"Failed to set torque mode for Dynamixel with ID {dxl_id}"
                    )

        self._torque_enabled = enable

    def set_operating_mode(self, mode: int):
        if self._is_fake:
            return
        with self._lock:
            for dxl_id in self._ids:
                dxl_comm_result, dxl_error = self._packetHandler.write1ByteTxRx(
                    self._portHandler, dxl_id, ADDR_OPERATING_MODE, mode
                )
                if dxl_comm_result != COMM_SUCCESS or dxl_error != 0:
                    raise RuntimeError(
                        f"Failed to set operating mode for Dynamixel with ID {dxl_id}"
                    )

    def verify_operating_mode(self, expected_mode: int):
        if self._is_fake:
            return
        with self._lock:
            for dxl_id in self._ids:
                mode, dxl_comm_result, dxl_error = self._packetHandler.read1ByteTxRx(
                    self._portHandler, dxl_id, ADDR_OPERATING_MODE
                )
                if (
                    dxl_comm_result != COMM_SUCCESS
                    or dxl_error != 0
                    or mode != expected_mode
                ):
                    raise RuntimeError(
                        f"Operating mode mismatch for Dynamixel ID {dxl_id} (got {mode}, expected {expected_mode})"
                    )

    def _start_reading_thread(self):
        self._reading_thread = Thread(target=self._read_joint_states)
        self._reading_thread.daemon = True
        self._reading_thread.start()

    def _warn_optional_read_failure(
        self, dxl_id: int, comm_result: int, dxl_error: int
    ) -> None:
        now = time.monotonic()
        if (
            now - self._optional_last_warning_monotonic
            >= OPTIONAL_WARNING_INTERVAL_SECONDS
        ):
            print(
                "\n[DynamixelDriver] 可选输入舵机 "
                f"ID {dxl_id} 读取失败 "
                f"(comm={comm_result}, error={dxl_error})；"
                "保留上次按钮状态，GELLO 1～6 轴继续读取。"
            )
            self._optional_last_warning_monotonic = now
        self._optional_comm_unhealthy = True

    def _poll_optional_joint_positions(self) -> None:
        """Poll optional positions without coupling them to the arm sync read."""

        if not self._optional_ids:
            return
        now = time.monotonic()
        if now < self._optional_next_poll_monotonic:
            return

        all_reads_ok = True
        updated_angles = (
            None if self._joint_angles is None else self._joint_angles.copy()
        )
        for dxl_id in self._optional_ids:
            angle, comm_result, dxl_error = self._packetHandler.read4ByteTxRx(
                self._portHandler,
                dxl_id,
                ADDR_PRESENT_POSITION,
            )
            if comm_result != COMM_SUCCESS or dxl_error != 0:
                all_reads_ok = False
                self._warn_optional_read_failure(
                    dxl_id, comm_result, dxl_error
                )
                continue
            if angle > 0x7FFFFFFF:
                angle -= 0x100000000
            self._optional_joint_angles[dxl_id] = angle
            if updated_angles is not None:
                updated_angles[self._id_to_index[dxl_id]] = angle

        if updated_angles is not None:
            self._joint_angles = updated_angles
        retry_delay = (
            OPTIONAL_READ_PERIOD_SECONDS
            if all_reads_ok
            else OPTIONAL_FAILURE_RETRY_SECONDS
        )
        self._optional_next_poll_monotonic = (
            time.monotonic() + retry_delay
        )
        if all_reads_ok and self._optional_comm_unhealthy:
            print(
                "\n[DynamixelDriver] 可选输入舵机通信已恢复；"
                "GELLO 夹爪安全按钮重新可用。"
            )
            self._optional_comm_unhealthy = False

    def _read_joint_states(self):
        # Continuously read joint angles and velocities
        consecutive_failures = 0
        next_read_monotonic = time.monotonic()
        try:
            while not self._stop_thread.is_set():
                wait_seconds = next_read_monotonic - time.monotonic()
                if wait_seconds > 0 and self._stop_thread.wait(wait_seconds):
                    break
                cycle_started = time.monotonic()
                next_read_monotonic = (
                    cycle_started
                    + getattr(self, "_read_period_seconds", 0.001)
                )
                with self._lock:
                    _joint_angles = np.full(
                        len(self._ids), np.nan, dtype=float
                    )
                    _velocities = np.zeros(len(self._ids), dtype=float)
                    dxl_comm_result = self._groupSyncRead.txRxPacket()
                    if dxl_comm_result != COMM_SUCCESS:
                        consecutive_failures += 1
                        print(
                            "warning, Dynamixel required IDs "
                            f"{self._required_ids} comm failed "
                            f"({consecutive_failures}/"
                            f"{MAX_CONSECUTIVE_READ_FAILURES}): "
                            f"{dxl_comm_result}"
                        )
                        if (
                            consecutive_failures
                            >= MAX_CONSECUTIVE_READ_FAILURES
                        ):
                            raise RuntimeError(
                                "Dynamixel communication failed "
                                f"{consecutive_failures} consecutive reads "
                                f"(last result: {dxl_comm_result})"
                            )
                        continue

                    consecutive_failures = 0
                    for dxl_id in self._required_ids:
                        i = self._id_to_index[dxl_id]
                        if getattr(self, "_read_velocity", True):
                            if self._groupSyncRead.isAvailable(
                                dxl_id,
                                ADDR_PRESENT_VELOCITY,
                                LEN_PRESENT_VELOCITY,
                            ):
                                velocity = self._groupSyncRead.getData(
                                    dxl_id,
                                    ADDR_PRESENT_VELOCITY,
                                    LEN_PRESENT_VELOCITY,
                                )
                                # sign correction for 32-bit two's complement
                                if velocity > 0x7FFFFFFF:
                                    velocity -= 0x100000000
                                _velocities[i] = velocity
                            else:
                                raise RuntimeError(
                                    "Failed to get velocity for Dynamixel with "
                                    f"ID {dxl_id}"
                                )
                        # position
                        if self._groupSyncRead.isAvailable(
                            dxl_id, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION
                        ):
                            angle = self._groupSyncRead.getData(
                                dxl_id,
                                ADDR_PRESENT_POSITION,
                                LEN_PRESENT_POSITION,
                            )
                            # sign correction for 32-bit two's complement
                            if angle > 0x7FFFFFFF:
                                angle -= 0x100000000
                            _joint_angles[i] = angle
                        else:
                            raise RuntimeError(
                                "Failed to get joint angles for Dynamixel with "
                                f"ID {dxl_id}"
                            )
                    for dxl_id, angle in self._optional_joint_angles.items():
                        _joint_angles[self._id_to_index[dxl_id]] = angle
                    self._joint_angles = _joint_angles
                    self._velocities = _velocities
                    # Publish the newest arm sample before polling an optional
                    # servo. A timeout here can delay only the button update,
                    # never the six-joint state already visible to control.
                    self._poll_optional_joint_positions()
        except Exception as exc:  # noqa: BLE001
            self._read_error = exc
            self._stop_thread.set()
            print(
                f"\n[DynamixelDriver] GELLO 通信已中断 ({self._port}): {exc}"
            )

    def _raise_if_read_failed(self) -> None:
        if self._read_error is not None:
            raise RuntimeError(
                f"GELLO Dynamixel 通信中断 ({self._port}): "
                f"{self._read_error}"
            ) from self._read_error

    def get_positions_and_velocities(self) -> Tuple[np.ndarray, np.ndarray]:
        if self._is_fake:
            return self._fake_joint_angles.copy(), self._fake_velocities.copy()
        while self._joint_angles is None or self._velocities is None:
            self._raise_if_read_failed()
            time.sleep(0.01)
        self._raise_if_read_failed()
        positions_in_radians = self._joint_angles.copy() / 2048.0 * np.pi
        velocities_in_units = self._velocities.copy() * 0.229 * 2 * np.pi / 60
        return positions_in_radians, velocities_in_units

    def get_joints(self) -> np.ndarray:
        if self._is_fake:
            return self._fake_joint_angles.copy()

        # Return a copy of the joint_angles array to avoid race conditions
        while self._joint_angles is None:
            self._raise_if_read_failed()
            time.sleep(0.01)
        self._raise_if_read_failed()
        _j = self._joint_angles.copy()
        return _j / 2048.0 * np.pi

    def get_positions(self) -> np.ndarray:
        return self.get_joints()

    def _check_port_availability(self) -> bool:
        """Check if the port is available and not being used by other processes."""
        try:
            # Check if port exists
            if not os.path.exists(self._port):
                print(f"Port {self._port} does not exist")
                return False

            # Check for processes using the port
            result = subprocess.run(
                ["lsof", self._port], capture_output=True, text=True
            )

            if result.returncode == 0:
                lines = result.stdout.strip().split("\n")
                if len(lines) > 1:  # Header + processes
                    print(f"Port {self._port} is being used by other processes:")
                    for line in lines[1:]:
                        print(f"  {line}")
                    return False
            return True
        except Exception as e:
            print(f"Error checking port availability: {e}")
            return False

    def _kill_processes_using_port(self) -> bool:
        """Kill processes that are using the port."""
        try:
            result = subprocess.run(
                ["fuser", "-k", self._port], capture_output=True, text=True
            )
            if result.returncode == 0:
                print(f"Killed processes using {self._port}")
                time.sleep(1)  # Give time for processes to terminate
                return True
            return False
        except Exception as e:
            print(f"Error killing processes: {e}")
            return False

    def _fix_port_permissions(self) -> bool:
        """Fix port permissions if needed."""
        try:
            result = subprocess.run(
                ["sudo", "chmod", "666", self._port], capture_output=True, text=True
            )
            if result.returncode == 0:
                print(f"Fixed permissions for {self._port}")
                return True
            return False
        except Exception as e:
            print(f"Error fixing port permissions: {e}")
            return False

    def _prepare_port(self):
        """Validate the serial port without killing unrelated processes."""
        if not os.path.exists(self._port):
            raise FileNotFoundError(f"Dynamixel port does not exist: {self._port}")
        if not os.access(self._port, os.R_OK | os.W_OK):
            raise PermissionError(
                f"No read/write permission for {self._port}; "
                "add the user to the dialout group and log in again"
            )
        if not self._check_port_availability():
            raise RuntimeError(f"Dynamixel port is busy: {self._port}")

    def _cleanup_hardware(self) -> None:
        self._stop_thread.set()
        if self._reading_thread is not None and self._reading_thread.is_alive():
            self._reading_thread.join(timeout=1.0)
        port_handler = getattr(self, "_portHandler", None)
        if port_handler is not None:
            try:
                port_handler.closePort()
            except Exception:  # noqa: BLE001
                pass
        self._reading_thread = None

    def close(self):
        if self._is_fake:
            return
        self._cleanup_hardware()


def main():
    # Set the port, baudrate, and servo IDs
    ids = [1]

    # Create a DynamixelDriver instance
    try:
        driver = DynamixelDriver(ids)
    except FileNotFoundError:
        driver = DynamixelDriver(ids, port="/dev/cu.usbserial-FT7WBMUB")

    # Test setting torque mode
    driver.set_torque_mode(True)
    driver.set_torque_mode(False)

    # Test reading the joint angles
    try:
        while True:
            joint_angles = driver.get_joints()
            print(f"Joint angles for IDs {ids}: {joint_angles}")
            # print(f"Joint angles for IDs {ids[1]}: {joint_angles[1]}")
    except KeyboardInterrupt:
        driver.close()


if __name__ == "__main__":
    main()  # Test the driver
