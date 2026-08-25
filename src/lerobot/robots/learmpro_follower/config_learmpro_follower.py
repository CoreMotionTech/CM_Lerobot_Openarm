#!/usr/bin/env python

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

from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig

from ..config import RobotConfig


DEFAULT_JOINTS_LIMITS: dict[str, tuple[float, float]] = {
    "joint_1": (-90.0, 90.0),
    "joint_2": (-90.0, 90.0),
    "joint_3": (-90.0, 90.0),
    "joint_4": (-90.0, 90.0),
    "joint_5": (-90.0, 90.0),
    "joint_6": (-90.0, 90.0),
    # "gripper": (-65.0, 0.0),
}

@dataclass
class LeArmProFollowerConfigBase:
    """Base configuration for the OpenArms follower robot with Damiao motors."""

    # CAN interfaces - one per arm
    # arm CAN interface (e.g., "can1")
    # Linux: "can0", "can1", etc.
    port: str

    # side of the arm: "left" or "right". If "None" default values will be used
    side: str | None = None

    # CAN interface type: "socketcan" (Linux), "slcan" (serial), or "auto" (auto-detect)
    can_interface: str = "socketcan"

    # CAN FD settings (OpenArms uses CAN FD by default)
    use_can_fd: bool = True
    can_bitrate: int = 1000000  # Nominal bitrate (1 Mbps)
    can_data_bitrate: int = 5000000  # Data bitrate for CAN FD (5 Mbps)

    # Whether to disable torque when disconnecting
    disable_torque_on_disconnect: bool = False

    # Safety limit for relative target positions
    # Set to a positive scalar for all motors, or a dict mapping motor names to limits
    max_relative_target: float | dict[str, float] | None = None

    # Camera configurations
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    # Motor configuration for OpenArms (7 DOF per arm)
    # Maps motor names to (send_can_id, recv_can_id, motor_type)
    # Based on: https://docs.openarm.dev/software/setup/configure-test
    # LeArmPro uses 4 types of motors:
    # - QDP4510_36  for shoulders (high torque)
    # - QDP4510_10  for shoulder rotation and elbow

    motor_config: dict[str, tuple[int, int, str]] = field(
        default_factory=lambda: {
            "joint_1": (0x01, 0x11, "qdp4510_10"),  # J1 - Shoulder pan (QDP4510_10)
            "joint_2": (0x02, 0x12, "qdp4510_36"),  # J2 - Shoulder lift (QDP4510_36)
            "joint_3": (0x03, 0x13, "qdp4510_36"),  # J3 - Shoulder rotation (QDP4510_36)
            "joint_4": (0x04, 0x14, "qdp4510_10"),  # J4 - Elbow flex (QDP4510_10)
            "joint_5": (0x05, 0x15, "qdp4510_10"),  # J5 - Wrist roll (QDP4510_10)
            "joint_6": (0x06, 0x16, "qdp4510_10"),  # J6 - Wrist pitch (QDP4510_10)
            # "gripper": (0x07, 0x17, "dm4310"),  # J8 - Gripper (DM4310)
        }
    )

    # MIT control parameters for position control (used in send_action)
    # List of 8 values: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7, gripper]

    " @9ineTree_modify "
    # position_kp: list[float] = field(
    #     default_factory=lambda: [240.0, 240.0, 240.0, 240.0, 24.0, 31.0, 25.0, 25.0]
    # )
    # position_kd: list[float] = field(default_factory=lambda: [5.0, 5.0, 3.0, 5.0, 0.3, 0.3, 0.3, 0.3])
    position_kp: list[float] = field(
        default_factory=lambda: [600.0, 900.0, 900.0, 400.0, 50.0, 60.0]
    )
    position_kd: list[float] = field(default_factory=lambda: [5.0, 5.0, 5.0, 2.0, 1.5, 1.5])
    "-------------end--------------"

    # Values for joint limits. Can be overridden via CLI (for custom values) or by setting config.side to either 'left' or 'right'.
    # If config.side is left set to None and no CLI values are passed, the default joint limit values are small for safety.
    joint_limits: dict[str, tuple[float, float]] = field(
        default_factory=lambda: {
            "joint_1": (-5.0, 5.0),
            "joint_2": (-0.0, 5.0),
            "joint_3": (-5.0, 5.0),
            "joint_4": (0.0, 5.0),
            "joint_5": (-5.0, 5.0),
            "joint_6": (-5.0, 5.0),
            # "gripper": (-1.0, 1.0),
        }
    )


@RobotConfig.register_subclass("learmpro_follower")
@dataclass
class LeArmProFollowerConfig(RobotConfig, LeArmProFollowerConfigBase):
    pass
