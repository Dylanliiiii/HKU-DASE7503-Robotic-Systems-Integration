"""Rigid transforms from Gazebo's nested scene into the navigation map."""

from dataclasses import dataclass


def multiply(a, b):
    x, y, z, w = a
    i, j, k, s = b
    return (
        w*i + x*s + y*k - z*j,
        w*j - x*k + y*s + z*i,
        w*k + x*j - y*i + z*s,
        w*s - x*i - y*j - z*k,
    )


@dataclass(frozen=True)
class Pose:
    xyz: tuple = (0.0, 0.0, 0.0)
    q: tuple = (0.0, 0.0, 0.0, 1.0)

    def compose(self, child):
        x, y, z, w = self.q
        rotated = multiply(multiply(self.q, (*child.xyz, 0.0)), (-x, -y, -z, w))
        return Pose(tuple(a + b for a, b in zip(self.xyz, rotated)), multiply(self.q, child.q))


# Same origin and 180-degree orientation as navigate.py and mission_support.py.
MAP_FROM_WORLD = Pose((2.7, 1.0, 0.0), (0.0, 0.0, 1.0, 0.0))
