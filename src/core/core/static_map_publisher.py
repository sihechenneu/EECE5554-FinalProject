#!/usr/bin/env python3
"""Small non-lifecycle map publisher for fixed demo maps."""

from __future__ import annotations

import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Pose
from nav_msgs.msg import MapMetaData, OccupancyGrid

try:
    import yaml
except ImportError:  # pragma: no cover - ROS installs PyYAML in normal deployments.
    yaml = None


def _read_pgm(path: Path) -> tuple[int, int, list[int]]:
    data = path.read_bytes()
    idx = 0

    def token() -> bytes:
        nonlocal idx
        while idx < len(data) and data[idx] in b' \t\r\n':
            idx += 1
        while idx < len(data) and data[idx] == ord('#'):
            while idx < len(data) and data[idx] not in b'\r\n':
                idx += 1
            while idx < len(data) and data[idx] in b' \t\r\n':
                idx += 1
        start = idx
        while idx < len(data) and data[idx] not in b' \t\r\n':
            idx += 1
        return data[start:idx]

    magic = token()
    if magic not in (b'P5', b'P2'):
        raise ValueError(f'Unsupported PGM magic {magic!r}; expected P5 or P2')
    width = int(token())
    height = int(token())
    maxval = int(token())
    if maxval <= 0 or maxval > 255:
        raise ValueError(f'Unsupported PGM max value {maxval}; expected 1..255')

    while idx < len(data) and data[idx] in b' \t\r\n':
        idx += 1

    count = width * height
    if magic == b'P5':
        pixels = list(data[idx:idx + count])
        if len(pixels) != count:
            raise ValueError(f'PGM has {len(pixels)} pixels, expected {count}')
        return width, height, pixels

    values = [int(x) for x in data[idx:].split()]
    if len(values) < count:
        raise ValueError(f'PGM has {len(values)} pixels, expected {count}')
    return width, height, values[:count]


def _load_map(yaml_path: str) -> OccupancyGrid:
    if yaml is None:
        raise RuntimeError('PyYAML is required to load map yaml files')

    yaml_file = Path(yaml_path).expanduser().resolve()
    with yaml_file.open('r') as stream:
        config = yaml.safe_load(stream)

    image_path = Path(config['image'])
    if not image_path.is_absolute():
        image_path = yaml_file.parent / image_path

    width, height, pixels = _read_pgm(image_path)
    resolution = float(config['resolution'])
    origin = config.get('origin', [0.0, 0.0, 0.0])
    negate = int(config.get('negate', 0))
    occupied_thresh = float(config.get('occupied_thresh', 0.65))
    free_thresh = float(config.get('free_thresh', 0.25))

    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info = MapMetaData()
    grid.info.resolution = resolution
    grid.info.width = width
    grid.info.height = height
    grid.info.origin = Pose()
    grid.info.origin.position.x = float(origin[0])
    grid.info.origin.position.y = float(origin[1])
    grid.info.origin.position.z = 0.0
    grid.info.origin.orientation.w = 1.0

    values = []
    for pixel in pixels:
        color = pixel / 255.0
        occ = color if negate else 1.0 - color
        if occ > occupied_thresh:
            values.append(100)
        elif occ < free_thresh:
            values.append(0)
        else:
            values.append(-1)
    grid.data = values
    return grid


class StaticMapPublisher(Node):
    def __init__(self):
        super().__init__('static_map_publisher')
        self.declare_parameter('yaml_filename', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_period', 1.0)

        yaml_filename = str(self.get_parameter('yaml_filename').value)
        if not yaml_filename:
            raise RuntimeError('yaml_filename parameter is required')

        self._map = _load_map(yaml_filename)
        self._map.header.frame_id = str(self.get_parameter('frame_id').value)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub = self.create_publisher(OccupancyGrid, '/map', qos)

        period = max(0.2, float(self.get_parameter('publish_period').value))
        self._timer = self.create_timer(period, self._publish)
        self._publish()

        info = self._map.info
        self.get_logger().info(
            f'Publishing fixed map /map: {info.width}x{info.height}, '
            f'{info.resolution:.3f} m/cell, origin='
            f'({info.origin.position.x:.2f}, {info.origin.position.y:.2f})'
        )

    def _publish(self):
        self._map.header.stamp = self.get_clock().now().to_msg()
        self._pub.publish(self._map)


def main(args=None):
    rclpy.init(args=args)
    node = StaticMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
