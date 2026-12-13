"""Read ROS parameters without tripping over 3 vs 3.0 in the YAML."""
from rcl_interfaces.msg import ParameterDescriptor


def declare_all(node, defaults):
    """Declare every parameter in `defaults` and return their values as a dict.

    ROS 2 normally rejects `3` where it expects a decimal. Here any number is
    accepted and converted to the type of the default.
    """
    flexible = ParameterDescriptor(dynamic_typing=True)
    values = {}
    for name, default in defaults.items():
        node.declare_parameter(name, default, flexible)
        value = node.get_parameter(name).value
        if isinstance(default, float) and isinstance(value, int) and not isinstance(value, bool):
            value = float(value)
        elif isinstance(default, int) and isinstance(value, float) and value.is_integer():
            value = int(value)
        values[name] = value
    return values
