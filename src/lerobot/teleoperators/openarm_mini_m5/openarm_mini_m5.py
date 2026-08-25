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

import logging
import time
from typing import Any

from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import (
    FeetechMotorsBus,
    OperatingMode,
)

from lerobot.types import RobotAction
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..teleoperator import Teleoperator
from .config_openarm_mini_m5 import OpenArmMini_m5_Config

from pymycobot import Exoskeleton
import socket
import threading
import serial

lock = threading.Lock()

import math

import json
import os


logger = logging.getLogger(__name__)

# Motors whose direction is inverted during readout
RIGHT_MOTORS_TO_FLIP = ["joint_1", "joint_2", "joint_3", "joint_5"]
LEFT_MOTORS_TO_FLIP = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]

# Leader joint 6 maps to follower joint 7 and vice versa
JOINT_REMAP = {"joint_6": "joint_7", "joint_7": "joint_6"}
JOINT_REMAP_REVERSE = {"joint_7": "joint_6", "joint_6": "joint_7"}

left_positions = {'joint_1': 0.0, 'joint_2': 0.0, 'joint_3': 0.0, 'joint_4': 0.0, 'joint_5': 0.0, 'joint_6': 0.0, 'joint_7': 0.0, 'gripper':0.0}

right_positions = {'joint_1': 0.0, 'joint_2': 0.0, 'joint_3': 0.0, 'joint_4': 0.0, 'joint_5': 0.0, 'joint_6': 0.0, 'joint_7': 0.0, 'gripper':0.0}

GRIPPER_TELEOP_TO_DEGREES = -0.65


class OpenArmMini_m5(Teleoperator):
    """
    OpenArm Mini Teleoperator with dual Feetech-based arms (8 motors per arm).

    Each arm has 7 joints plus a gripper, using Feetech STS3215 servos.
    """

    config_class = OpenArmMini_m5_Config
    name = "openarm_mini_m5"

    def __init__(self, config: OpenArmMini_m5_Config):
        super().__init__(config)
        self.config = config

        norm_mode_body = MotorNormMode.DEGREES

        self.ser = serial.Serial(port=self.config.port, baudrate=1000000, timeout=0.5)
        time.sleep(0.01)
        self.dataLen = 0

        self.current_dir = os.path.dirname(os.path.realpath(__file__))

        self.json_file_path = os.path.join(self.current_dir, "openarm_mini_m5.json")

        with open(self.json_file_path, "r", encoding="utf-8") as f:
            self.calibration = json.load(f)
            f.close()


    def connect(self, calibrate: bool = True) -> None:
        if calibrate:
            self.calibrate()
            print('call')
        logger.info(f"{self} connected.")

    def calibrate(self) -> None:
        """
        Run calibration procedure for OpenArm Mini.

        1. Disable torque
        2. Ask user to position arms in hanging position with grippers closed
        3. Set this as zero position via half-turn homing
        4. Interactive gripper calibration (open/close positions)
        5. Save calibration
        """
        print('1121221')

        if os.path.isfile(self.json_file_path):
            user_input = input(
                f"Press ENTER to use existing calibration for, "
                f"or type 'c' and press ENTER to run new calibration: "
            )
            if user_input.strip().lower() != "c":
                logger.info(f"Using existing calibration for")
                print(f"\nCalibration complete and saved to {self.json_file_path}")
                left_gripper = self.calibration["left_gripper"]
                drive_mode=left_gripper['drive_mode']
                range_min=left_gripper['range_min']
                range_max=left_gripper['range_max']
                self.gripper_scope = drive_mode * (range_max - range_min)/2048
                print(self.gripper_scope)
                return

        self._calibrate_arm("right")
        self._calibrate_arm("left")

        logger.info(f"\nRunning calibration for {self}")


    def _calibrate_arm(self, arm_name: str) -> None:
        """Calibrate a single arm with Feetech motors."""
        logger.info(f"\n=== Calibrating {arm_name.upper()} arm ===")

        logger.info(f"Setting Phase to 12 for all motors in {arm_name.upper()} arm...")

        input(
            f"\nCalibration: Zero Position ({arm_name.upper()} arm)\n"
            "Position the arm in the following configuration:\n"
            "  - Arm hanging straight down\n"
            "  - Gripper closed\n"
            "Press ENTER when ready..."
        )
        arm = 2 if arm_name == 'right' else 1
        self.arm_set_zero(arm)
        logger.info(f"{arm_name.capitalize()} arm zero position set.")
        print(f"\nSetting motor ranges for {arm_name.upper()} arm\n")

        try:
            with open(self.json_file_path, "r", encoding="utf-8") as f:
                json_data = json.load(f)
        except (FileNotFoundError, json.JSONDecodeError):
            json_data = {}  # 文件空/不存在 → 创建空字典

        # ====================== 夹爪校准 ======================
        input(
            f"\nGripper Calibration ({arm_name.upper()} arm)\n"
            f"Step 1: CLOSE the gripper fully\n"
            f"Press ENTER when gripper is closed..."
        )

        send_array = [0xFD, 0xFD, 0x04, 0x03, arm, 0x08, 0xFE]
        closed_data = self._commmon(send_array)
        closed_pos = int(closed_data[10:12] + closed_data[8:10], 16)
        logger.info(f"  Gripper closed position recorded: {closed_pos}")

        input("\nStep 2: OPEN the gripper fully\nPress ENTER when gripper is fully open...")
        open_data = self._commmon(send_array)
        open_pos = int(open_data[10:12] + open_data[8:10], 16)
        logger.info(f"  Gripper open position recorded: {open_pos}")

        if closed_pos < open_pos:
            range_min = closed_pos
            range_max = open_pos
            drive_mode = -1
        else:
            range_min = open_pos
            range_max = closed_pos
            drive_mode = 1

        json_data[arm_name + "_gripper"] = {
            "drive_mode": drive_mode,
            "range_min": range_min,
            "range_max": range_max
        }
        self.gripper_scope = drive_mode * (range_max - range_min)/2048
        with open(self.json_file_path, "w", encoding="utf-8") as f:
            json.dump(json_data, f, indent=4, ensure_ascii=False)

        prefixed_name = f"{arm_name}_gripper"

        logger.info(
            f"  {prefixed_name}: range set to [{range_min}, {range_max}] "
            f"(0=closed, 100=open, drive_mode={drive_mode})"
        )



    def arm_set_zero(self, data):
        for i in range(1,9):
            print("zero")
            self.set_zero(data, i)

    def get_action(self) -> RobotAction:
        """Get current action from both arms (read positions from all motors)."""
        start = time.perf_counter()
        id = 0

        joint_data = self.get_joint_data()
        time.sleep(0.001)

        for key in left_positions:
            left_positions[key] = round((joint_data[id] / 1.3), 2) if joint_data != None else left_positions[key]
            id += 1
            
        for key in right_positions:
            right_positions[key] = round((joint_data[id] / 1.3), 2) if joint_data != None else right_positions[key]
            id += 1

        # print("right_positions:", right_positions)

        # print("left_positions:", left_positions)

        # Right first, then left — matches the robot (BiOpenArmFollower) ordering
        # and the dataset feature names recorded during data collection.
        # Joint 6↔7 remap: leader joint_6 → follower joint_7 and vice versa.
        action: dict[str, Any] = {}
        for motor, val in right_positions.items():
            target = JOINT_REMAP.get(motor, motor)
            if motor == "gripper":
                val = abs(val)
                val = max(0, min(100, val))
                # Convert gripper from teleop 0-100 to openarms degrees: 0→0°, 100→-65°
                action[f"right_{target}.pos"] = val * GRIPPER_TELEOP_TO_DEGREES / self.gripper_scope
            else:
                action[f"right_{target}.pos"] = -val if motor in RIGHT_MOTORS_TO_FLIP else val
        for motor, val in left_positions.items():
            target = JOINT_REMAP.get(motor, motor)
            if motor == "gripper":
                val = abs(val)
                val = max(0, min(100, val))
                action[f"left_{target}.pos"] = val * GRIPPER_TELEOP_TO_DEGREES / self.gripper_scope
            else:
                action[f"left_{target}.pos"] = -val if motor in LEFT_MOTORS_TO_FLIP else val

        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read action: {dt_ms:.1f}ms")
        return action
        
    def _commmon(self, command_array):
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        self.ser.write(command_array)

        read_bytes = self.ser.readline()
        read_hex = read_bytes.hex()

        return read_hex

    def send_and_receive_robust(self, hex_cmd):
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        self.ser.write(hex_cmd)
        start_wait = time.time()
        while self.ser.in_waiting < 37:
            if time.time() - start_wait > 0.01:  # 超时10ms
                break
            pass
        # time.sleep(0.001)
        data = self.ser.read(37).hex()
        
        if data[0: 2] != "fd" or data[2: 4] != "fd":
            print("\033[31merror data!!!\n\033[0m")
            return None

        return data[8: -2]


    def get_joint_data(self):
        send_array = [0xFD, 0xFD, 0x02, 0x01, 0xFE]
        data = self.send_and_receive_robust(send_array)
        if data is None:
            return None
        joint_data = []
        for i in range(16):
            i *= 4
            single_data = data[i: i+4]
            encode = int(single_data[2: 4] + single_data[0: 2], 16)
            angle = 0.0 if encode == 2048 else (180 * (encode - 2048) / 2048 if encode > 2048 else -180 * (2048 - encode) / 2048)
            joint_data.append(angle)
        return joint_data

    def set_zero(self, arm, id):
        if arm not in [1, 2] or id < 1 or id > 8:
            raise ValueError("error arm or id")

        send_array = [0xFD, 0xFD, 0x04, 0x04, arm, id, 0xFE]
        return self._commmon(send_array)

    def disconnect(self) -> None:
        logger.info(f"{self} disconnected.")


    @property
    def action_features(self) -> dict[str, type]:
        print('features')
        return features

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        print('is_connected')

    @property
    def is_calibrated(self) -> bool:
        print('is_calibrated')

    def configure(self) -> None:
        print('configure')

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError("Feedback is not yet implemented for OpenArm Mini.")