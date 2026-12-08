#!/usr/bin/env python3
"""ROS 1 unicycle CBF with a near-identity diffeomorphism (NID)."""

import math
import sys
from pathlib import Path

import numpy as np
import rospy

# Catkin's devel relay executes this file from a different directory.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from unicycle_cbf import UnicycleCbf, limit_command


class NidUnicycleCbf(UnicycleCbf):
    default_speed_limits = {"max_forward_speed": 0.30, "max_yaw_rate": 0.80}

    def __init__(self):
        super().__init__()
        self.yaw_scale = self.positive_param("nid_lookahead", 0.15)
        self.nominal_virtual_speed_limit = self.optional_limit("nominal_virtual_speed_limit")
        self.filtered_virtual_axis_limit = self.optional_limit("filtered_virtual_axis_limit")

    def param(self, name, default=None):
        settings = self.profile.get("nid", {})
        if name in settings:
            return rospy.get_param("~" + name, settings[name])
        return super().param(name, default)

    def optional_limit(self, name):
        value = self.param(name)
        if value is None:
            return None
        value = float(value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def nominal_control(self, pose, goal):
        error = goal[:2] - pose[:2]
        if np.linalg.norm(error) <= self.position_tolerance:
            return super().nominal_control(pose, goal)

        cosine, sine = math.cos(pose[2]), math.sin(pose[2])
        world_to_body = np.array([[cosine, sine], [-sine, cosine]])
        # Translate the virtual point toward the goal at the same rate as the center error.
        virtual_velocity = self.position_gain * (world_to_body @ error)
        speed = np.linalg.norm(virtual_velocity)
        if self.nominal_virtual_speed_limit is not None and speed > self.nominal_virtual_speed_limit:
            virtual_velocity *= self.nominal_virtual_speed_limit / speed
        if virtual_velocity[0] < 0.0 and self.lower[0] == 0.0:
            # A directly rearward target needs a turn when reverse is disabled.
            return super().nominal_control(pose, goal)
        return virtual_velocity / [1.0, self.yaw_scale], False

    def filtered_control(self, nominal, points):
        command = super().filtered_control(nominal, points)
        if command is None or self.filtered_virtual_axis_limit is None:
            return command
        # Bound each body-aligned virtual velocity component with common scaling.
        limit = self.filtered_virtual_axis_limit / np.array([1.0, self.yaw_scale])
        return limit_command(command, -limit, limit)


if __name__ == "__main__":
    rospy.init_node("unicycle_cbf_nid")
    try:
        NidUnicycleCbf().run()
    except rospy.ROSInterruptException:
        pass
