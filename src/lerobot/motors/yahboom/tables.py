# Copyright 2024 The HuggingFace Inc. team. All rights reserved.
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

# Yahboom P15M motor specifications and control tables for I2C communication

# ============================================================================
# Position and Angle Range Constants (Yahboom P15M)
# ============================================================================

# Standard position range for most joints (0-180°)
# Controller units: 900-3100
P15M_POSITION_MIN = 900
P15M_POSITION_MAX = 3100
P15M_ANGLE_RANGE = 180.0  # degrees

# Extended position range for special joints (0-270°)
# Controller units: 380-3700 (used for joint 5 in some configurations)
P15M_POSITION_MIN_EXTENDED = 380
P15M_POSITION_MAX_EXTENDED = 3700
P15M_ANGLE_RANGE_EXTENDED = 270.0  # degrees

# ============================================================================
# Control Table (for API compatibility - I2C uses direct registers)
# ============================================================================

# Note: The control table is provided for compatibility with the MotorsBus interface.
# For I2C communication, registers are accessed directly:
# - Write: 0x10 + id (for IDs 1-6) or 0x19 (for IDs 7-250)
# - Read: 0x30 + id (for IDs 1-6) or 0x37 (for IDs 7-250)
# - Present_Position: 0x30 + id (for IDs 1-6) or 0x37 (for IDs 7-250)
# - Goal_Position: 0x10 + id (for IDs 1-6) or 0x19 (for IDs 7-250)

P15M_CONTROL_TABLE = {
    # SRAM registers (commonly used)
    "Torque_Enable": (40, 1),  # Controlled via I2C register 0x1A (global)
    "Goal_Position": (42, 2),  # Maps to I2C register 0x10 + id or 0x19
    "Present_Position": (56, 2),  # Maps to I2C register 0x30 + id or 0x37
    "Goal_Velocity": (46, 2),
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
    "Status": (65, 1),
    "Moving": (66, 1),
    
    # EPROM registers (for reference - not directly accessible via I2C)
    "ID": (5, 1),  # Not programmable via I2C
    "Baud_Rate": (6, 1),  # Not applicable for I2C
    "Min_Position_Limit": (9, 2),  # Software-managed in YahboomMotorsBus
    "Max_Position_Limit": (11, 2),  # Software-managed in YahboomMotorsBus
    "Homing_Offset": (31, 2),  # Not supported via I2C
}

MODEL_CONTROL_TABLE = {
    "p15m": P15M_CONTROL_TABLE,
}

# ============================================================================
# Model Specifications
# ============================================================================

MODEL_RESOLUTION = {
    "p15m": 4096,  # Typical resolution for P15M servo
}

MODEL_NUMBER_TABLE = {
    "p15m": 0,  # Model number not directly available via I2C, returns 0
}

# Sign-Magnitude encoding bits for P15M
# These are used for encoding/decoding position and velocity values
P15M_ENCODINGS_TABLE = {
    "Goal_Position": 15,
    "Present_Position": 15,
    "Goal_Velocity": 15,
    "Present_Velocity": 15,
}

MODEL_ENCODING_TABLE = {
    "p15m": P15M_ENCODINGS_TABLE,
}
