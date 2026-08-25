#!/usr/bin/env python3

from pymycobot import ExoskeletonSocket

obj = ExoskeletonSocket()

joint_data = obj.get_joint_data(1, 1)
print(joint_data)