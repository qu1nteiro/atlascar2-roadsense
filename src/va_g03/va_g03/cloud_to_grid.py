"""Perception: SICK LD-MRS 4-layer cloud -> local occupancy grid.

Subscribes /cloud (sensor_msgs/PointCloud2 from sick_scan_xd 3.9.0) and
publishes `grelha_local` (nav_msgs/OccupancyGrid), the same output contract
as scan_to_grid, so the shared planner (local_astar) works unchanged.

Stage 1 (this file): geometric grid only.
  - parses x, y, z, layer using the field offsets declared in the message
    itself. The driver writes x/y/z FLOAT32, echowidth UINT16, layer UINT8,
    echo UINT8, flags UINT8 (the last field is misnamed "echo" upstream,
    which is exactly why offsets are read from the message, never hardcoded);
  - transforms hits into the grid frame: identity when grid_frame equals
    the cloud frame (no TF needed in the replay path), TF lookup otherwise;
  - marks free rays (sensor -> hit) and occupied cells at the hits.

Stage 2 (next): use z and layer to separate ground from obstacles
(kerbs, cars, people) instead of marking every hit as occupied.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from va_planeamento.grid import LocalGrid

# sensor_msgs/PointField datatype codes -> numpy
NUMPY_OF_DATATYPE = {
    1: np.uint8, 2: np.int8, 3: np.uint16, 4: np.int16,
    5: np.uint32, 6: np.int32, 7: np.float32, 8: np.float64,
}


def cloud_to_columns(msg):
    """PointCloud2 -> dict {field name: 1-D numpy array}.

    Uses the offsets and datatypes declared in the message, so it works
    with any point layout. Duplicate field names (the LDMRS driver
    publishes two fields named "echo") get a _2, _3, ... suffix.
    """
    n = msg.width * msg.height
    if n == 0 or msg.point_step == 0:
        return {}
    names, formats, offsets, seen = [], [], [], {}
    for f in msg.fields:
        fmt = NUMPY_OF_DATATYPE.get(f.datatype)
        if fmt is None or f.count != 1:
            continue  # array fields or unknown types: not used by this node
        name = f.name
        if name in seen:
            seen[name] += 1
            name = f'{name}_{seen[name]}'
        else:
            seen[name] = 1
        names.append(name)
        formats.append(fmt)
        offsets.append(f.offset)
    dt = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                   'itemsize': msg.point_step})
    arr = np.frombuffer(msg.data, dtype=dt, count=n)
    return {name: arr[name] for name in names}


class CloudToGrid(Node):

    def __init__(self):
        super().__init__('cloud_to_grid')
        self.declare_parameter('cloud_topic', '/cloud')
        self.declare_parameter('grid_frame', 'cloud')
        self.declare_parameter('resolution', 0.2)
        self.declare_parameter('x_min', -5.0)
        self.declare_parameter('x_max', 35.0)
        self.declare_parameter('y_min', -10.0)
        self.declare_parameter('y_max', 10.0)
        self.declare_parameter('mark_free', True)
        self.declare_parameter('range_min', 0.3)
        self.declare_parameter('range_max', 100.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(OccupancyGrid, 'grelha_local', 10)
        self.create_subscription(PointCloud2,
                                 self.get_parameter('cloud_topic').value,
                                 self.on_cloud, 10)

    def on_cloud(self, msg):
        gp = self.get_parameter
        frame = gp('grid_frame').value
        cols = cloud_to_columns(msg)
        if 'x' not in cols or 'y' not in cols:
            self.get_logger().warn('cloud without x/y fields, ignoring',
                                   throttle_duration_sec=5.0)
            return

        # 1. valid hits, in the sensor frame
        x, y = cols['x'], cols['y']
        r = np.hypot(x, y)
        ok = np.isfinite(x) & np.isfinite(y) \
            & (r > gp('range_min').value) & (r < gp('range_max').value)
        xs, ys = x[ok], y[ok]

        # 2. sensor frame -> grid frame: identity if the frames are the same
        #    (no TF exists in the replay path), TF lookup otherwise
        if frame != msg.header.frame_id:
            try:
                tf = self.tf_buffer.lookup_transform(frame, msg.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(
                    f'no TF {frame} <- {msg.header.frame_id}: {e}',
                    throttle_duration_sec=5.0)
                return
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            tx, ty = t.x, t.y
            xg, yg = tx + xs * c - ys * s, ty + xs * s + ys * c
        else:
            tx, ty = 0.0, 0.0
            xg, yg = xs, ys

        # 3. grid: free between the sensor and the hits, occupied at the hits
        g = LocalGrid(gp('resolution').value, gp('x_min').value, gp('x_max').value,
                      gp('y_min').value, gp('y_max').value)
        if gp('mark_free').value and xs.size:
            g.mark_free_rays(tx, ty, xg, yg)
        g.mark_points(xg, yg)

        out = g.to_msg(msg.header)
        out.header.frame_id = frame          # same instant as the cloud, other frame
        self.pub.publish(out)

        # stage-2 groundwork: what layers and heights are we actually seeing?
        if xs.size and 'layer' in cols and 'z' in cols:
            z = cols['z'][ok]
            layers = np.unique(cols['layer'][ok]).tolist()
            self.get_logger().info(
                f'{xs.size} pts, layers {layers}, '
                f'z [{z.min():.2f}, {z.max():.2f}] m, '
                f'occupied cells {int((g.data == 100).sum())}',
                throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = CloudToGrid()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
