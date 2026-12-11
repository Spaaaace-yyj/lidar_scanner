"""Live ROS 2 adapter. Importing this module does not require ROS to be installed."""
import math
from pathlib import Path
import threading

import numpy as np


def cloud_xyzi(message):
    """Honor field offsets, byte order and row padding in PointCloud2."""
    fields = {field.name: field for field in message.fields}
    if not {'x', 'y', 'z'} <= fields.keys():
        raise ValueError('PointCloud2 缺少 x/y/z 字段')
    names = ['x', 'y', 'z']
    intensity = next((name for name in ['intensity', 'reflectivity'] if name in fields), None)
    if intensity:
        names.append(intensity)
    formats, offsets = [], []
    kinds = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    endian = '>' if message.is_bigendian else '<'
    for name in names:
        field = fields[name]
        if field.count != 1 or field.datatype not in kinds:
            raise ValueError('PointCloud2 字段类型无效：' + name)
        kind = np.dtype(endian + kinds[field.datatype])
        if field.offset < 0 or field.offset + kind.itemsize > message.point_step:
            raise ValueError('PointCloud2 字段偏移越界')
        formats.append(kind)
        offsets.append(field.offset)
    if message.width == 0 or message.height == 0:
        return b''
    required = (message.height - 1) * message.row_step + message.width * message.point_step
    if message.row_step < message.width * message.point_step or len(message.data) < required:
        raise ValueError('PointCloud2 行长度或数据长度无效')
    dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                      'itemsize': message.point_step})
    array = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                       strides=(message.row_step, message.point_step))
    channels = [array[name].reshape(-1) for name in names]
    if not intensity:
        channels.append(np.zeros(message.width * message.height))
    points = np.column_stack(channels).astype('<f4')
    points = points[np.isfinite(points).all(axis=1)]
    return points.tobytes()


class RosBridge:
    def __init__(self, manager):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu, PointCloud2
        from nav_msgs.msg import Odometry
        from livox_ros_driver2.msg import CustomMsg
        from std_srvs.srv import Trigger

        self.manager, self.rclpy = manager, rclpy
        # The application owns SIGINT/SIGTERM and must save the project while
        # ROS is still available (including the native Point-LIO save service).
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node('scanner_observer')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.save_type = Trigger
        self.save_client = self.node.create_client(Trigger, '/point_lio/save_map')
        self.subscriptions = [
            self.node.create_subscription(CustomMsg, manager.config['lidar_topic'],
                                          lambda _: manager.sensor('lidar'), qos_profile_sensor_data, raw=True),
            self.node.create_subscription(Imu, manager.config['imu_topic'],
                                          lambda _: manager.sensor('imu'), qos_profile_sensor_data, raw=True),
            self.node.create_subscription(PointCloud2, manager.config['cloud_topic'],
                                          self._cloud, QoSProfile(depth=20)),
            self.node.create_subscription(Odometry, manager.config['odom_topic'],
                                          self._odom, QoSProfile(depth=400)),
        ]
        self.thread = threading.Thread(target=self._spin, name='ros-observer', daemon=True)
        self.thread.start()

    def _spin(self):
        from rclpy.executors import ExternalShutdownException, ShutdownException
        try:
            self.executor.spin()
        except (ExternalShutdownException, ShutdownException):
            # SIGINT may shut down the ROS context before app cleanup reaches
            # executor.shutdown(). Both are normal termination of this worker.
            pass

    @staticmethod
    def _stamp(header):
        return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

    def _cloud(self, message):
        try:
            self.manager.cloud(cloud_xyzi(message), self._stamp(message.header), message.header.frame_id)
        except Exception as error:
            self.manager.fault('无法解析建图点云：' + str(error))

    def _odom(self, message):
        try:
            p, q = message.pose.pose.position, message.pose.pose.orientation
            values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            if not all(math.isfinite(value) for value in values) or sum(value * value for value in values[3:]) < 1e-8:
                raise ValueError('位姿不是有限值或四元数无效')
            self.manager.odometry(values, self._stamp(message.header), message.header.frame_id)
        except Exception as error:
            self.manager.fault('无法解析里程计：' + str(error))

    def ensure_exclusive_mapping(self):
        if self.node.count_publishers(self.manager.config['cloud_topic']) or self.node.count_publishers(self.manager.config['odom_topic']):
            raise RuntimeError('检测到已有建图输出。请停止外部 Point-LIO 实例后再开始扫描')

    @staticmethod
    def default_pointlio_config():
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('point_lio')) / 'config/mid360.yaml'

    def save_native_map(self, timeout):
        if not self.save_client.wait_for_service(timeout_sec=min(3.0, timeout)):
            raise TimeoutError('Point-LIO 保存服务不可用')
        event = threading.Event()
        future = self.save_client.call_async(self.save_type.Request())
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            raise TimeoutError('Point-LIO 保存服务超时')
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(result.message if result else '保存服务未返回结果')
        self.manager.log('pointlio', result.message)

    def close(self):
        self.executor.shutdown(timeout_sec=3)
        self.thread.join(timeout=3)
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown(uninstall_handlers=False)
