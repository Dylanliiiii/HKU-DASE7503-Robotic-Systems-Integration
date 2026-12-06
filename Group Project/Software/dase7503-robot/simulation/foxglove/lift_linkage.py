"""Kinematic closure of the two-stage Compact50 SolidWorks lift."""

from dataclasses import dataclass
from math import asin, cos, sin, sqrt

from scene_geometry import Pose


@dataclass(frozen=True)
class LiftMotion:
    slide: float
    half_rise: float
    arm_angle: float
    pinion_angle: float

    def pose(self, origin, slide, rise, rotation):
        x, y, z = origin
        angle = self.pinion_angle if rotation == 'pinion' else rotation * self.arm_angle
        # The SolidWorks +Z shaft axis is -Y in the Gazebo car frame.
        return Pose((x + slide * self.slide, y, z + rise * self.half_rise),
                    (0.0, -sin(angle / 2), 0.0, cos(angle / 2)))


@dataclass(frozen=True)
class LiftLinkage:
    arm_length: float
    pitch_radius: float
    reference_half_height: float
    platform_z: float

    def at(self, platform_z):
        # Each stage contributes half the top plate's vertical travel. The
        # fixed arm length forces the sliders inwards as the stages open.
        half_height = self.reference_half_height + (platform_z - self.platform_z) / 2
        half_height = max(0.0, min(self.arm_length, half_height))
        base_span = sqrt(self.arm_length ** 2 - self.reference_half_height ** 2)
        slide = sqrt(self.arm_length ** 2 - half_height ** 2) - base_span
        turn = asin(half_height / self.arm_length) - asin(self.reference_half_height / self.arm_length)
        return LiftMotion(slide, half_height - self.reference_half_height, turn, slide / self.pitch_radius)
