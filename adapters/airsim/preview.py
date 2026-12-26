"""Command-space preview, using exactly the controller of the fixed-action adapter."""
import math

from .sim import Pose, follow


class Preview:
    def __init__(self, origin):
        x, y, z, yaw = origin
        self.pose = Pose((y, x, -z), math.pi / 2 - yaw)
        self.trace = []
        self.positions = [list(origin)]

    def act(self, name):
        self.pose = self.pose.after(name)
        self.trace.append(name)
        self.positions.append(self.pose.enu())

    def route(self, waypoints):
        follow(self, waypoints)
        return self.trace, self.positions


def preview(origin, route):
    return Preview(origin).route(route)
