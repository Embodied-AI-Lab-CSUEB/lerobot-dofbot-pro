# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import logging
import time
from copy import deepcopy
from enum import Enum

import smbus2 as smbus

from lerobot.motors.encoding_utils import decode_sign_magnitude, encode_sign_magnitude

from ..motors_bus import Motor, MotorCalibration, MotorNormMode, MotorsBus, NameOrID, Value, get_address
from .i2c_handler import (
    DEFAULT_I2C_BUS,
    I2CPortHandler,
    I2CPacketHandler,
    I2CGroupSyncRead,
    I2CGroupSyncWrite,
)
from .tables import (
    MODEL_CONTROL_TABLE,
    MODEL_ENCODING_TABLE,
    MODEL_NUMBER_TABLE,
    MODEL_RESOLUTION,
    P15M_ANGLE_RANGE,
    P15M_POSITION_MAX,
    P15M_POSITION_MIN,
)

DEFAULT_PROTOCOL_VERSION = 0
DEFAULT_TIMEOUT_MS = 1000
I2C_ADDR = 0x15

NORMALIZED_DATA = ["Goal_Position", "Present_Position"]

logger = logging.getLogger(__name__)


class TorqueMode(Enum):
    ENABLED = 1
    DISABLED = 0


def _split_into_byte_chunks(value: int, length: int) -> list[int]:
    """Convert an integer into a list of byte-sized integers (little-endian)."""
    if length == 1:
        data = [value & 0xFF]
    elif length == 2:
        data = [value & 0xFF, (value >> 8) & 0xFF]
    elif length == 4:
        data = [
            value & 0xFF,
            (value >> 8) & 0xFF,
            (value >> 16) & 0xFF,
            (value >> 24) & 0xFF,
        ]
    else:
        raise ValueError(f"Unsupported length: {length}")
    return data


class YahboomMotorsBus(MotorsBus):
    """
    The YahboomMotorsBus class allows to efficiently read and write to the attached motors
    via I2C communication (used by DOFBOT Pro).

    The port parameter should be the I2C bus number as a string (e.g., "7" for /dev/i2c-7).

    Motor IDs:
        IDs support range 1-250 (hardware limit).
        - IDs 1-6: Use direct register mapping (0x10 + id for write, 0x30 + id for read)
        - IDs 7-250: Use "any" servo interface (register 0x19 for write, 0x37 for read)

    Position Limits:
        Limits are stored in software only (not in hardware EEPROM like Feetech).
        Users must set limits using write_calibration() or by recording ranges with
        record_ranges_of_motion(). Limits default to full hardware range if not set.

    Example:
        >>> bus = YahboomMotorsBus(port="7", motors={"joint1": Motor(id=1, model="p15m")})
        >>> bus.connect()
        >>> bus.write_calibration({"joint1": MotorCalibration(id=1, drive_mode=0, 
        ...                                                   homing_offset=0, 
        ...                                                   range_min=1000, range_max=3000)})
        >>> bus.enable_torque()
    """

    apply_drive_mode = True
    available_baudrates = []  # I2C does not use baudrate
    default_baudrate = 1_000_000  # Compatibility value only
    default_timeout = DEFAULT_TIMEOUT_MS
    model_baudrate_table = {}  # I2C does not use baudrate
    model_ctrl_table = deepcopy(MODEL_CONTROL_TABLE)
    model_encoding_table = deepcopy(MODEL_ENCODING_TABLE)
    model_number_table = deepcopy(MODEL_NUMBER_TABLE)
    model_resolution_table = deepcopy(MODEL_RESOLUTION)
    normalized_data = deepcopy(NORMALIZED_DATA)

    def __init__(
        self,
        port: str,
        motors: dict[str, Motor],
        calibration: dict[str, MotorCalibration] | None = None,
        protocol_version: int = DEFAULT_PROTOCOL_VERSION,
    ):
        super().__init__(port, motors, calibration)
        self.protocol_version = protocol_version

        try:
            self.i2c_bus_num = int(port) if port.isdigit() else DEFAULT_I2C_BUS
        except (ValueError, AttributeError):
            self.i2c_bus_num = DEFAULT_I2C_BUS

        self.i2c_addr = I2C_ADDR
        self.i2c_bus = None  # Will be initialized in _connect

        self.port_handler = I2CPortHandler(port)
        self.packet_handler = I2CPacketHandler(protocol_version)
        self.sync_reader = I2CGroupSyncRead(self.port_handler, self.packet_handler, 0, 0)
        self.sync_writer = I2CGroupSyncWrite(self.port_handler, self.packet_handler, 0, 0)
        self._comm_success = I2CPacketHandler.COMM_SUCCESS
        self._no_error = 0x00

    def _assert_protocol_is_compatible(self, instruction_name: str) -> None:
        """Check if the protocol version supports the given instruction."""
        # I2C-based implementation supports all instructions
        pass

    def _connect(self, handshake: bool = True) -> None:
        """Override to initialize I2C bus."""
        if self.i2c_bus is not None:
            return  # Already connected

        try:
            self.i2c_bus = smbus.SMBus(self.i2c_bus_num)
            self.port_handler.is_open = True

            if handshake:
                self._handshake()
        except Exception as e:
            raise ConnectionError(
                f"Could not connect to I2C bus {self.i2c_bus_num} at address {self.i2c_addr}. "
                f"Make sure the device is connected and accessible."
            ) from e

    def _handshake(self) -> None:
        """Perform connection handshake: verify motors exist."""
        try:
            # Try to read hardware version to verify connection
            self.i2c_bus.write_byte_data(self.i2c_addr, 0x01, 0x01)
            time.sleep(0.001)
            _ = self.i2c_bus.read_byte_data(self.i2c_addr, 0x01)
        except Exception as e:
            raise ConnectionError(f"Failed to communicate with I2C device at address {self.i2c_addr}: {e}")

        # Verify motors exist by checking we can read from them
        self._assert_motors_exist()

    def _find_single_motor(self, motor: str, initial_baudrate: int | None = None) -> tuple[int, int]:
        """Find a single motor by ID."""
        model = self.motors[motor].model
        motor_id = self.motors[motor].id

        # Verify the motor exists by trying to read its position
        try:
            _ = self._i2c_read_position(motor_id)
            return 1_000_000, motor_id  # Default baudrate value for compatibility
        except Exception:
            raise RuntimeError(f"Motor '{motor}' (id={motor_id}, model '{model}') was not found.")

    def configure_motors(self) -> None:
        """Configure motors with recommended settings."""
        # For I2C-based DOFBOT Pro, motors are configured through the controller
        # No additional configuration needed beyond torque enable/disable
        pass

    @property
    def is_calibrated(self) -> bool:
        """Check if cached calibration matches motors."""
        motors_calibration = self.read_calibration()
        if set(motors_calibration) != set(self.calibration):
            return False

        same_ranges = all(
            self.calibration[motor].range_min == cal.range_min
            and self.calibration[motor].range_max == cal.range_max
            for motor, cal in motors_calibration.items()
        )
        if self.protocol_version == 1:
            return same_ranges

        same_offsets = all(
            self.calibration[motor].homing_offset == cal.homing_offset
            for motor, cal in motors_calibration.items()
        )
        return same_ranges and same_offsets

    def read_calibration(self) -> dict[str, MotorCalibration]:
        """Read calibration parameters from motors.

        For I2C-based DOFBOT Pro, limits are stored in software only (not in hardware).
        If calibration has been set previously, returns stored values.
        Otherwise, returns default full range limits.
        """
        # If calibration is already cached, return it
        if self.calibration:
            return self.calibration.copy()

        # Otherwise, return default full range limits
        calibration = {}
        for motor, m in self.motors.items():
            calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=0,  # No homing offset for I2C
                range_min=P15M_POSITION_MIN,
                range_max=P15M_POSITION_MAX,
            )

        return calibration

    def write_calibration(self, calibration_dict: dict[str, MotorCalibration], cache: bool = True) -> None:
        """Write calibration parameters to motors.

        For I2C-based DOFBOT Pro, limits are stored in software only (not in hardware EEPROM).
        The limits are used for normalization and software enforcement.
        """
        # Validate calibration ranges are within reasonable hardware limits
        for motor, calibration in calibration_dict.items():
            motor_id = calibration.id

            if calibration.range_min < 0 or calibration.range_max > 5000:
                logger.warning(
                    f"Motor '{motor}' (id={motor_id}) has limits that may be outside typical hardware range "
                    f"(0-5000). Limits: {calibration.range_min}-{calibration.range_max}"
                )

        if cache:
            self.calibration = calibration_dict.copy()
            logger.info(f"Calibration stored for motors: {list(calibration_dict.keys())}")

    def reset_calibration(self, motors: NameOrID | list[NameOrID] | None = None) -> None:
        """Restore full range calibration for the selected motors.

        For I2C-based DOFBOT Pro, limits are stored in software only.
        This method sets limits to the full hardware range.
        """
        if motors is None:
            motors = list(self.motors)
        elif isinstance(motors, (str | int)):
            motors = [motors]
        elif not isinstance(motors, list):
            raise TypeError(motors)

        calibration = {}
        for motor in motors:
            motor_id = self._get_motor_id(motor)
            calibration[motor] = MotorCalibration(
                id=motor_id,
                drive_mode=0,
                homing_offset=0,
                range_min=P15M_POSITION_MIN,
                range_max=P15M_POSITION_MAX,
            )

        if self.calibration:
            self.calibration.update(calibration)
        else:
            self.calibration = calibration

        logger.info(f"Reset calibration to full range for motors: {list(calibration.keys())}")

    def disable_torque(self, motors: str | list[str] | None = None, num_retry: int = 0) -> None:
        """Disable torque on selected motors."""
        # For I2C, torque is controlled globally via register 0x1A
        try:
            self.i2c_bus.write_byte_data(self.i2c_addr, 0x1A, TorqueMode.DISABLED.value)
        except Exception as e:
            logger.warning(f"Failed to disable torque: {e}")

    def _disable_torque(self, motor_id: int, model: str, num_retry: int = 0) -> None:
        """Disable torque on a single motor by ID."""
        # For I2C, torque is controlled globally
        self.disable_torque()

    def enable_torque(self, motors: str | list[str] | None = None, num_retry: int = 0) -> None:
        """Enable torque on selected motors."""
        # For I2C, torque is controlled globally via register 0x1A
        try:
            self.i2c_bus.write_byte_data(self.i2c_addr, 0x1A, TorqueMode.ENABLED.value)
            # Small delay to ensure the write completes
            time.sleep(0.01)
            logger.debug(f"Torque enabled globally via register 0x1A")
        except Exception as e:
            logger.warning(f"Failed to enable torque: {e}")
            raise

    def _get_half_turn_homings(self, positions: dict[NameOrID, Value]) -> dict[NameOrID, Value]:
        """Calculate half-turn homing offsets.

        For I2C-based DOFBOT Pro, homing offset is not supported in hardware,
        but we can calculate it for software normalization.
        """
        half_turn_homings = {}
        for motor, pos in positions.items():
            if motor in self.calibration:
                cal = self.calibration[motor]
                mid = (cal.range_min + cal.range_max) / 2
            else:
                mid = (P15M_POSITION_MIN + P15M_POSITION_MAX) / 2
            half_turn_homings[motor] = int(pos - mid)

        return half_turn_homings

    def _encode_sign(self, data_name: str, ids_values: dict[int, int]) -> dict[int, int]:
        """Encode sign magnitude for values."""
        for id_ in ids_values:
            model = self._id_to_model(id_)
            encoding_table = self.model_encoding_table.get(model)
            if encoding_table and data_name in encoding_table:
                sign_bit = encoding_table[data_name]
                ids_values[id_] = encode_sign_magnitude(ids_values[id_], sign_bit)

        return ids_values

    def _decode_sign(self, data_name: str, ids_values: dict[int, int]) -> dict[int, int]:
        """Decode sign magnitude for values."""
        for id_ in ids_values:
            model = self._id_to_model(id_)
            encoding_table = self.model_encoding_table.get(model)
            if encoding_table and data_name in encoding_table:
                sign_bit = encoding_table[data_name]
                ids_values[id_] = decode_sign_magnitude(ids_values[id_], sign_bit)

        return ids_values

    def _split_into_byte_chunks(self, value: int, length: int) -> list[int]:
        """Convert an integer into a list of byte-sized integers."""
        return _split_into_byte_chunks(value, length)

    def _normalize(self, ids_values: dict[int, int]) -> dict[int, float]:
        """Override to use angle-to-position mapping for DEGREES mode instead of resolution."""
        if not self.calibration:
            raise RuntimeError(f"{self} has no calibration registered.")

        normalized_values = {}
        for id_, val in ids_values.items():
            motor = self._id_to_name(id_)
            min_ = self.calibration[motor].range_min
            max_ = self.calibration[motor].range_max
            drive_mode = self.apply_drive_mode and self.calibration[motor].drive_mode
            if max_ == min_:
                raise ValueError(f"Invalid calibration for motor '{motor}': min and max are equal.")

            bounded_val = min(max_, max(min_, val))

            if self.motors[motor].norm_mode is MotorNormMode.RANGE_M100_100:
                norm = (((bounded_val - min_) / (max_ - min_)) * 200) - 100
                normalized_values[id_] = -norm if drive_mode else norm
            elif self.motors[motor].norm_mode is MotorNormMode.RANGE_0_100:
                norm = ((bounded_val - min_) / (max_ - min_)) * 100
                normalized_values[id_] = 100 - norm if drive_mode else norm
            elif self.motors[motor].norm_mode is MotorNormMode.DEGREES:
                # For I2C motors, convert position to angle based on calibration range
                angle_range = P15M_ANGLE_RANGE  # 180° for standard range
                angle = angle_range * (bounded_val - min_) / (max_ - min_)
                normalized_values[id_] = angle
            else:
                raise NotImplementedError

        return normalized_values

    def _unnormalize(self, ids_values: dict[int, float]) -> dict[int, int]:
        """Override to use angle-to-position mapping for DEGREES mode instead of resolution."""
        if not self.calibration:
            raise RuntimeError(f"{self} has no calibration registered.")

        unnormalized_values = {}
        for id_, val in ids_values.items():
            motor = self._id_to_name(id_)
            min_ = self.calibration[motor].range_min
            max_ = self.calibration[motor].range_max
            drive_mode = self.apply_drive_mode and self.calibration[motor].drive_mode
            if max_ == min_:
                raise ValueError(f"Invalid calibration for motor '{motor}': min and max are equal.")

            if self.motors[motor].norm_mode is MotorNormMode.RANGE_M100_100:
                val = -val if drive_mode else val
                bounded_val = min(100.0, max(-100.0, val))
                unnormalized_values[id_] = int(((bounded_val + 100) / 200) * (max_ - min_) + min_)
            elif self.motors[motor].norm_mode is MotorNormMode.RANGE_0_100:
                val = 100 - val if drive_mode else val
                bounded_val = min(100.0, max(0.0, val))
                unnormalized_values[id_] = int((bounded_val / 100) * (max_ - min_) + min_)
            elif self.motors[motor].norm_mode is MotorNormMode.DEGREES:
                # For I2C motors, convert angle to position based on calibration range
                angle_range = P15M_ANGLE_RANGE  # 180° for standard range
                bounded_angle = max(0.0, min(angle_range, val))
                pos = int(min_ + (max_ - min_) * (bounded_angle / angle_range))
                logger.debug(f"Unnormalize: motor={motor}, angle={val}°, range={min_}-{max_}, calculated pos={pos}")
                unnormalized_values[id_] = pos
            else:
                raise NotImplementedError

        return unnormalized_values

    def _read(
        self,
        address: int,
        length: int,
        motor_id: int,
        *,
        num_retry: int = 0,
        raise_on_error: bool = True,
        err_msg: str = "",
    ) -> tuple[int, int]:
        """Override to read from I2C.

        Maps control table addresses to I2C registers:
        - Present_Position (56, 2 bytes): read from 0x30 + motor_id
        - Other registers: not directly supported via I2C
        """
        if address == 56 and length == 2:  # Present_Position
            for n_try in range(1 + num_retry):
                try:
                    pos = self._i2c_read_position(motor_id)
                    if pos is not None:
                        return pos, self._comm_success, 0
                    # If read returned None, wait a bit before retrying
                    if n_try < num_retry:
                        time.sleep(0.01)
                except Exception as e:
                    logger.debug(f"Failed to read position from motor {motor_id} ({n_try=}): {e}")
                    if n_try < num_retry:
                        time.sleep(0.01)  # Brief delay before retry
                    if n_try == num_retry:
                        if raise_on_error:
                            raise ConnectionError(f"{err_msg} I2C read failed: {e}")
                        return 0, 1, 0

            if raise_on_error:
                raise ConnectionError(f"{err_msg} Failed to read position from motor {motor_id}")
            return 0, 1, 0
        else:
            logger.warning(f"Reading register {address} not supported via I2C")
            if raise_on_error:
                raise NotImplementedError(f"Reading register {address} not supported via I2C")
            return 0, 1, 0

    def _write(
        self,
        addr: int,
        length: int,
        motor_id: int,
        value: int,
        *,
        num_retry: int = 0,
        raise_on_error: bool = True,
        err_msg: str = "",
    ) -> tuple[int, int]:
        """Override to write to I2C.

        Maps control table addresses to I2C registers:
        - Goal_Position (42, 2 bytes): write to 0x10 + motor_id
        - Torque_Enable (40, 1 byte): write to 0x1A (global)
        - Other registers: not directly supported via I2C
        """
        if addr == 42 and length == 2:  # Goal_Position
            for n_try in range(1 + num_retry):
                try:
                    logger.debug(f"Writing position {value} to motor {motor_id} (try {n_try + 1})")
                    self._i2c_write_position(motor_id, value)
                    logger.debug(f"Successfully wrote position {value} to motor {motor_id}")
                    # Small delay to allow write to complete before returning
                    time.sleep(0.01)
                    return self._comm_success, 0
                except Exception as e:
                    logger.warning(f"Failed to write position to motor {motor_id} ({n_try=}): {e}")
                    if n_try < num_retry:
                        time.sleep(0.01)  # Brief delay before retry
                    if n_try == num_retry:
                        if raise_on_error:
                            raise ConnectionError(f"{err_msg} I2C write failed: {e}")
                        return 1, 0

            if raise_on_error:
                raise ConnectionError(f"{err_msg} Failed to write position to motor {motor_id}")
            return 1, 0
        elif addr == 40 and length == 1:  # Torque_Enable
            for n_try in range(1 + num_retry):
                try:
                    self.i2c_bus.write_byte_data(self.i2c_addr, 0x1A, value)
                    return self._comm_success, 0
                except Exception as e:
                    logger.debug(f"Failed to write torque ({n_try=}): {e}")
                    if n_try == num_retry:
                        if raise_on_error:
                            raise ConnectionError(f"{err_msg} I2C write failed: {e}")
                        return 1, 0
            return 1, 0
        else:
            logger.warning(f"Writing register {addr} not supported via I2C")
            if raise_on_error:
                raise NotImplementedError(f"Writing register {addr} not supported via I2C")
            return 1, 0

    def _sync_read(
        self,
        addr: int,
        length: int,
        motor_ids: list[int],
        *,
        num_retry: int = 0,
        raise_on_error: bool = True,
        err_msg: str = "",
    ) -> tuple[dict[int, int], int]:
        """Override to read from multiple motors via I2C."""
        if addr == 56 and length == 2:  # Present_Position
            values = {}
            for id_ in motor_ids:
                pos = None
                last_exception = None
                for n_try in range(1 + num_retry):
                    try:
                        pos = self._i2c_read_position(id_)
                        if pos is not None:
                            values[id_] = pos
                            break
                    except Exception as e:
                        logger.debug(f"Failed to sync read position from motor {id_} ({n_try=}): {e}")
                        last_exception = e
                        if n_try == num_retry:
                            if raise_on_error:
                                raise ConnectionError(f"{err_msg} Failed to read motor {id_}") from last_exception
                
                # If all retries failed (pos is still None), handle based on raise_on_error
                if id_ not in values:
                    if raise_on_error:
                        if last_exception is not None:
                            raise ConnectionError(f"{err_msg} Failed to read motor {id_}") from last_exception
                        else:
                            raise ConnectionError(f"{err_msg} Failed to read motor {id_}")
                    # If raise_on_error is False, add 0 as fallback for consistency with base class
                    values[id_] = 0
                    logger.warning(f"Motor {id_} failed to respond after {num_retry + 1} attempts, using 0 as fallback")
            return values, self._comm_success
        else:
            if raise_on_error:
                raise NotImplementedError(f"Sync reading register {addr} not supported via I2C")
            return {}, 1

    def _sync_write(
        self,
        addr: int,
        length: int,
        ids_values: dict[int, int],
        num_retry: int = 0,
        raise_on_error: bool = True,
        err_msg: str = "",
    ) -> int:
        """Override to write to multiple motors via I2C."""
        if addr == 42 and length == 2:  # Goal_Position
            motor_ids = sorted(ids_values.keys())
            if len(ids_values) == 6 and motor_ids == [1, 2, 3, 4, 5, 6]:
                # All 6 motors in order - use hardware sync write (register 0x1D)
                positions = [ids_values[i] for i in motor_ids]

                # Pack data: 12 bytes (2 bytes per position)
                data = []
                for pos in positions:
                    data.append((pos >> 8) & 0xFF)
                    data.append(pos & 0xFF)

                # Set sync time first (register 0x1E)
                time_ms = 2000  # Default time
                time_H = (time_ms >> 8) & 0xFF
                time_L = time_ms & 0xFF
                try:
                    self.i2c_bus.write_i2c_block_data(self.i2c_addr, 0x1E, [time_H, time_L])
                    self.i2c_bus.write_i2c_block_data(self.i2c_addr, 0x1D, data)
                    return self._comm_success
                except Exception as e:
                    if raise_on_error:
                        raise ConnectionError(f"{err_msg} I2C sync write failed: {e}")
                    return 1
            else:
                # Write individually for any number of motors or IDs outside 1-6
                for id_, value in ids_values.items():
                    try:
                        self._i2c_write_position(id_, value)
                    except Exception as e:
                        if raise_on_error:
                            raise ConnectionError(f"{err_msg} Failed to write motor {id_}: {e}")
                        logger.warning(f"Failed to write motor {id_}: {e}")
                return self._comm_success
        else:
            # For other registers, write individually
            for id_, value in ids_values.items():
                self._write(addr, length, id_, value, num_retry=num_retry, raise_on_error=raise_on_error, err_msg=err_msg)
            return self._comm_success

    def ping(self, motor: NameOrID, num_retry: int = 0, raise_on_error: bool = False) -> int | None:
        """Ping a single motor and return its model number."""
        id_ = self._get_motor_id(motor)

        if id_ < 1 or id_ > 250:
            if raise_on_error:
                raise ValueError(f"Motor ID must be 1-250 (hardware limit). Got {id_}.")
            return None

        # For I2C, use the ping register (0x38) which works for any ID 1-250
        try:
            self.i2c_bus.write_byte_data(self.i2c_addr, 0x38, id_)
            time.sleep(0.003)
            value = self.i2c_bus.read_byte_data(self.i2c_addr, 0x38)

            # Retry if value is 0 (no response)
            for n_try in range(num_retry):
                if value == 0:
                    self.i2c_bus.write_byte_data(self.i2c_addr, 0x38, id_)
                    time.sleep(0.003)
                    value = self.i2c_bus.read_byte_data(self.i2c_addr, 0x38)
                else:
                    break

            # Value 0xda (218) means motor responded
            if value == 0xda or value != 0:
                model = self._id_to_model(id_)
                return self.model_number_table.get(model, 0)
        except Exception as e:
            if raise_on_error:
                raise ConnectionError(f"Failed to ping motor {id_}: {e}")
            logger.debug(f"Ping failed for motor {id_}: {e}")

        return None

    def broadcast_ping(self, num_retry: int = 0, raise_on_error: bool = False) -> dict[int, int] | None:
        """Ping every ID on the bus using broadcast address."""
        self._assert_protocol_is_compatible("broadcast_ping")

        ids_to_check = set(self.ids) if self.motors else set(range(1, 251))

        ids_models = {}
        for id_ in sorted(ids_to_check):
            model = self.ping(id_, num_retry=num_retry, raise_on_error=raise_on_error)
            if model is not None:
                ids_models[id_] = model

        return ids_models if ids_models else None

    def disconnect(self, disable_torque: bool = True) -> None:
        """Close the I2C connection (optionally disabling torque first)."""
        from lerobot.utils.errors import DeviceNotConnectedError

        if not self.is_connected:
            raise DeviceNotConnectedError(
                f"{self.__class__.__name__}('{self.port}') is not connected. "
                f"Try running `{self.__class__.__name__}.connect()` first."
            )

        if disable_torque:
            try:
                self.disable_torque(num_retry=5)
            except Exception as e:
                logger.warning(f"Failed to disable torque during disconnect: {e}")

        if self.i2c_bus is not None:
            try:
                self.i2c_bus.close()
            except Exception:
                pass

        self.i2c_bus = None
        self.port_handler.is_open = False
        logger.debug(f"{self.__class__.__name__} disconnected.")

    # ==================== I2C COMMUNICATION HELPERS ====================

    def _i2c_read_position(self, id_: int) -> int | None:
        """Read position from a motor via I2C.

        Args:
            id_: Motor ID (1-250, hardware limit)

        Returns:
            Position in controller units (P15M: 900-3100 typically) or None if failed
        """
        if id_ < 1 or id_ > 250:
            raise ValueError(f"Motor ID must be 1-250 (hardware limit). Got {id_}.")

        try:
            if 1 <= id_ <= 6:
                # Use direct register mapping for IDs 1-6
                # Write command first
                self.i2c_bus.write_byte_data(self.i2c_addr, id_ + 0x30, 0x0)
                time.sleep(0.005)  # Increased delay for stability
                pos = self.i2c_bus.read_word_data(self.i2c_addr, id_ + 0x30)
            else:
                # Use "any" servo interface for IDs 7-250
                self.i2c_bus.write_byte_data(self.i2c_addr, 0x37, id_)
                time.sleep(0.005)  # Increased delay for stability
                pos = self.i2c_bus.read_word_data(self.i2c_addr, 0x37)
        except Exception as e:
            logger.debug(f"I2C read position failed for id {id_}: {e}")
            return None

        # Check for invalid position value (0 typically means no response)
        if pos == 0 or pos == 0xFFFF:
            return None

        # Swap byte order (little-endian to big-endian)
        pos = (pos >> 8 & 0xFF) | (pos << 8 & 0xFF00)

        return pos

    def _i2c_write_position(self, id_: int, pos: int, time_ms: int = 2000) -> None:
        """Write position to a motor via I2C.

        Args:
            id_: Motor ID (1-250, hardware limit; 0 not supported)
            pos: Position in controller units (P15M: 900-3100 typically)
            time_ms: Movement duration in milliseconds
        """
        if id_ == 0:
            raise NotImplementedError("Use sync_write for multiple motors")

        if id_ < 1 or id_ > 250:
            raise ValueError(f"Motor ID must be 1-250 (hardware limit). Got {id_}.")

        # Pack position and time into bytes
        value_H = (pos >> 8) & 0xFF
        value_L = pos & 0xFF
        time_H = (time_ms >> 8) & 0xFF
        time_L = time_ms & 0xFF

        try:
            if 1 <= id_ <= 6:
                # Use direct register mapping for IDs 1-6
                self.i2c_bus.write_i2c_block_data(
                    self.i2c_addr, 0x10 + id_, [value_H, value_L, time_H, time_L]
                )
            else:
                # Use "any" servo interface for IDs 7-250
                self.i2c_bus.write_i2c_block_data(
                    self.i2c_addr, 0x19, [id_ & 0xFF, value_H, value_L, time_H, time_L]
                )
            # Small delay after write to allow motor to process command
            time.sleep(0.01)
        except Exception as e:
            logger.debug(f"I2C write position failed for id {id_}: {e}")
            raise
