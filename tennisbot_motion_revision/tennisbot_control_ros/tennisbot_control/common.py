"""Shared immutable parameters for the ROS control nodes."""
import math
from rcl_interfaces.msg import ParameterDescriptor


def parameters(node, defaults):
    for name, value in defaults.items():
        node.declare_parameter(name, value, ParameterDescriptor(read_only=True))
    return {name: node.get_parameter(name).value for name in defaults}


def geometry(p):
    r, b = p['wheel_radius_m'], p['wheel_track_m']
    if not all(math.isfinite(x) and x > 0 for x in (r, b)):
        raise ValueError('Invalid wheel geometry')
    return r, b


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
