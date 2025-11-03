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
from functools import cached_property
from typing import Any

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.yahboom import YahboomMotorsBus
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from .config_dofbotpro import DofbotProConfig

logger = logging.getLogger(__name__)


class DofbotPro(Robot):
    """
    [DOFBOT Pro](https://www.yahboom.net/study/DOFBOT) designed by Yahboom
    
    This robot uses Yahboom P15M servos controlled via I2C communication.
    """

    config_class = DofbotProConfig
    name = "dofbotpro"

    def __init__(self, config: DofbotProConfig):
        super().__init__(config)
        self.config = config
        
        # Initialize MotorsBus with 6 motors (IDs 1-6 as per DOFBOT Pro standard)
        # According to Arm_Lib:
        # - Joints 1, 2, 3, 4, 6: 0-180° range (position 900-3100)
        # - Joint 5: 0-270° range (position 380-3700, extended)
        # - Joints 2, 3, 4: Hardware inversion handled in calibration/model
        norm_mode = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        self.bus = YahboomMotorsBus(
            port=self.config.port,
            motors={
                "joint1": Motor(id=1, model="p15m", norm_mode=norm_mode),
                "joint2": Motor(id=2, model="p15m", norm_mode=norm_mode),
                "joint3": Motor(id=3, model="p15m", norm_mode=norm_mode),
                "joint4": Motor(id=4, model="p15m", norm_mode=norm_mode),
                "joint5": Motor(id=5, model="p15m", norm_mode=norm_mode),  # Extended range 0-270°
                "joint6": Motor(id=6, model="p15m", norm_mode=norm_mode),
            },
            calibration=self.calibration,
        )
        
        self.cameras = make_cameras_from_configs(config.cameras)
        

    @property
    def _motors_ft(self) -> dict[str, type]:
        """Motor features based on motors in the bus."""
        return {f"{motor}.pos": float for motor in self.bus.motors}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        """Camera features."""
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        """Observation features combining motors and cameras."""
        return {**self._motors_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        """Action features - typically motor positions."""
        return self._motors_ft

    @property
    def is_connected(self) -> bool:
        """Check if robot is connected."""
        return self.bus.is_connected and all(cam.is_connected for cam in self.cameras.values())

    def connect(self, calibrate: bool = True) -> None:
        """Establish communication with the robot."""
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.bus.connect()
        if not self.is_calibrated and calibrate:
            logger.info(
                "Mismatch between calibration values in the motor and the calibration file or no calibration file found"
            )
            self.calibrate()

        for cam in self.cameras.values():
            cam.connect()

        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        """Check if robot is calibrated."""
        return self.bus.is_calibrated

    def calibrate(self) -> None:
        """Calibrate the robot."""
        if self.calibration:
            # Calibration file exists, ask user whether to use it or run new calibration
            user_input = input(
                f"Press ENTER to use provided calibration file associated with the id {self.id}, or type 'c' and press ENTER to run calibration: "
            )
            if user_input.strip().lower() != "c":
                logger.info(f"Writing calibration file associated with the id {self.id} to the motors")
                self.bus.write_calibration(self.calibration)
                return

        logger.info(f"\nRunning calibration of {self}")
        self.bus.disable_torque()
        
        # Record ranges of motion for all joints
        # According to Arm_Lib:
        # - Joints 1, 2, 3, 4, 6: 0-180° range
        # - Joint 5: 0-270° range (extended)
        print(
            "Move all joints sequentially through their entire ranges of motion.\n"
            "For joints 1, 2, 3, 4, and 6: move through 0-180° range.\n"
            "For joint 5: move through 0-270° range.\n"
            "Recording positions. Press ENTER to stop..."
        )
        range_mins, range_maxes = self.bus.record_ranges_of_motion(list(self.bus.motors.keys()))

        # Set homing offsets to middle of range
        input(f"Move {self} to the middle of its range of motion and press ENTER....")
        homing_offsets = self.bus.set_half_turn_homings()

        self.calibration = {}
        for motor, m in self.bus.motors.items():
            self.calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets[motor],
                range_min=range_mins[motor],
                range_max=range_maxes[motor],
            )

        self.bus.write_calibration(self.calibration)
        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        """Apply configuration to the robot."""
        # For I2C-based Yahboom motors, configuration is handled by the controller board
        # No additional motor configuration needed beyond calibration
        # The bus.configure_motors() is a no-op for YahboomMotorsBus
        self.bus.configure_motors()
        
        # Enable torque after configuration so the robot is ready to receive commands
        self.bus.enable_torque()

    def get_observation(self) -> dict[str, Any]:
        """Retrieve the current observation from the robot."""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected. Try running `connect()` first.")

        # Read arm position
        start = time.perf_counter()
        obs_dict = self.bus.sync_read("Present_Position", normalize=True)
        obs_dict = {f"{motor}.pos": val for motor, val in obs_dict.items()}
        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")

        # Capture images from cameras
        for cam_key, cam in self.cameras.items():
            start = time.perf_counter()
            obs_dict[cam_key] = cam.async_read()
            dt_ms = (time.perf_counter() - start) * 1e3
            logger.debug(f"{self} read {cam_key}: {dt_ms:.1f}ms")

        return obs_dict

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """Command arm to move to a target joint configuration.

        The relative action magnitude may be clipped depending on the configuration parameter
        `max_relative_target`. In this case, the action sent differs from original action.
        Thus, this function always returns the action actually sent.

        Raises:
            DeviceNotConnectedError: if robot is not connected.

        Returns:
            dict[str, Any]: the action sent to the motors, potentially clipped.
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        goal_pos = {key.removesuffix(".pos"): val for key, val in action.items() if key.endswith(".pos")}

        # Cap goal position when too far away from present position.
        # /!\ Slower fps expected due to reading from the follower.
        if self.config.max_relative_target is not None:
            present_pos = self.bus.sync_read("Present_Position", normalize=True)
            goal_present_pos = {key: (g_pos, present_pos[key]) for key, g_pos in goal_pos.items()}
            goal_pos = ensure_safe_goal_position(goal_present_pos, self.config.max_relative_target)

        # Send goal position to the arm
        self.bus.sync_write("Goal_Position", goal_pos, normalize=True)
        return {f"{motor}.pos": val for motor, val in goal_pos.items()}

    def _from_keyboard_to_base_action(self, pressed_keys: dict[str, Any]) -> dict[str, float]:
        """Convert keyboard key presses to joint position actions.
        
        This method is called by record_loop when teleop is a list (like lekiwi).
        It reads current positions from the robot and applies keyboard inputs.
        
        Args:
            pressed_keys: Dictionary of pressed keys from keyboard teleoperator (e.g., {'q': None, 'a': None})
        
        Returns:
            Dictionary of target joint positions
        """
        # Read current positions from robot
        current_positions = self.bus.sync_read("Present_Position", normalize=True)
        current_positions = {f"{motor}.pos": val for motor, val in current_positions.items()}
        
        # Use the internal method to convert keyboard keys to joint actions
        return self._from_keyboard_to_joint_action(pressed_keys, current_positions, step_size=2.0)
    
    def _from_keyboard_to_joint_action(self, pressed_keys: dict[str, Any], current_positions: dict[str, float], step_size: float = 2.0) -> dict[str, float]:
        """Convert keyboard key presses to joint position actions.
        
        Args:
            pressed_keys: Dictionary of pressed keys from keyboard teleoperator (e.g., {'q': None, 'a': None})
            current_positions: Dictionary of current joint positions (e.g., {'joint1.pos': 90.0, ...})
            step_size: Degrees to move per key press (default: 2.0 degrees)
        
        Returns:
            Dictionary of target joint positions
        """
        # Map keyboard keys to joints and directions
        # Format: (key_char, joint_name, direction_multiplier)
        key_mappings = [
            ('q', 'joint1', -1),  # Joint 1 decrease
            ('a', 'joint1', 1),   # Joint 1 increase
            ('w', 'joint2', -1),  # Joint 2 decrease
            ('s', 'joint2', 1),   # Joint 2 increase
            ('e', 'joint3', -1),  # Joint 3 decrease
            ('d', 'joint3', 1),   # Joint 3 increase
            ('r', 'joint4', -1),  # Joint 4 decrease
            ('f', 'joint4', 1),   # Joint 4 increase
            ('t', 'joint5', -1),  # Joint 5 decrease
            ('g', 'joint5', 1),   # Joint 5 increase
            ('y', 'joint6', -1),  # Joint 6 decrease
            ('h', 'joint6', 1),   # Joint 6 increase
        ]
        
        # Start with current positions
        action = {key: val for key, val in current_positions.items()}
        
        # Apply key presses to actions
        for key_char, joint_name, direction in key_mappings:
            joint_key = f"{joint_name}.pos"
            if key_char in pressed_keys:  # Check if key is pressed
                if joint_key in current_positions:
                    action[joint_key] = current_positions[joint_key] + (step_size * direction)
        
        return action

    def disconnect(self) -> None:
        """Disconnect from the robot and perform cleanup."""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        self.bus.disconnect(disable_torque=self.config.disable_torque_on_disconnect)
        for cam in self.cameras.values():
            cam.disconnect()

        logger.info(f"{self} disconnected.")

