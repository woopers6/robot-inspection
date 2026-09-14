"""Fake the ROS modules so the real field code can be imported without ROS.

This exists so the harness tests the *deployed* functions rather than a
reimplementation of them. Only the module surface the imports touch is
faked; no node is ever constructed through it. The map integrator is built
with ``object.__new__`` and given its four real attributes directly, so
``integrate``, ``trace_free``, ``ensure_bounds`` and ``world_to_cell`` are
the shipping implementations, byte for byte.

If an import here starts failing, the field code grew a new dependency --
that is a signal worth reading, not a shim to widen thoughtlessly.
"""
import sys
import types


def _module(name):
    module = types.ModuleType(name)
    sys.modules[name] = module
    return module


def install():
    #hi
    if 'rclpy' in sys.modules:
        return

    for name, attrs in (
        ('geometry_msgs.msg', ('PoseStamped', 'TransformStamped', 'Point')),
        ('nav_msgs.msg', ('OccupancyGrid',)),
        ('sensor_msgs.msg', ('PointCloud2', 'PointField')),
        ('std_msgs.msg', ('Bool', 'String')),
    ):
        package, _, _ = name.partition('.')
        parent = sys.modules.get(package) or _module(package)
        module = _module(name)
        setattr(parent, 'msg', module)
        for attr in attrs:
            setattr(module, attr, type(attr, (), {'__init__': lambda self: None}))

    rclpy = _module('rclpy')
    rclpy.init = rclpy.shutdown = rclpy.spin = lambda *a, **k: None
    time_module = _module('rclpy.time')
    time_module.Time = lambda *a, **k: None
    rclpy.time = time_module
    duration = _module('rclpy.duration')
    duration.Duration = lambda **k: None
    rclpy.duration = duration
    node = _module('rclpy.node')
    node.Node = type('Node', (), {})
    rclpy.node = node
    qos = _module('rclpy.qos')
    qos.qos_profile_sensor_data = object()
    rclpy.qos = qos

    sensor_msgs_py = _module('sensor_msgs_py')
    point_cloud2 = _module('sensor_msgs_py.point_cloud2')
    sensor_msgs_py.point_cloud2 = point_cloud2

    tf2_ros = _module('tf2_ros')
    tf2_ros.Buffer = type('Buffer', (), {})
    tf2_ros.TransformListener = type('TransformListener', (), {})
    tf2_ros.TransformException = type('TransformException', (Exception,), {})
    tf2_geometry = _module('tf2_geometry_msgs')
    tf2_geometry.do_transform_pose = lambda pose, transform: pose
