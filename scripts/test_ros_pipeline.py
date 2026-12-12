#!/usr/bin/env python3
"""Real ROS/recorder/Point-LIO lifecycle test with explicit synthetic raw input.

No radar hardware is used. This is an integration test, not an accuracy result.
"""
import argparse
import math
from pathlib import Path
import sys
import time


def publish_fixture():
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from livox_ros_driver2.msg import CustomMsg, CustomPoint
    from sensor_msgs.msg import Imu

    rclpy.init(args=[])
    node = Node('scanner_synthetic_raw_fixture')
    lidar = node.create_publisher(CustomMsg, '/livox/lidar', qos_profile_sensor_data)
    imu = node.create_publisher(Imu, '/livox/imu', qos_profile_sensor_data)
    random = np.random.default_rng(73)
    values = []
    for axis, wall in [(0, -5.0), (0, 5.0), (1, -4.0), (1, 4.0), (2, -1.0), (2, 2.0)]:
        xyz = random.uniform([-5, -4, -1], [5, 4, 2], (500, 3))
        xyz[:, axis] = wall
        values.extend(xyz.tolist())
    random.shuffle(values)
    points = []
    for i, (x, y, z) in enumerate(values):
        point = CustomPoint()
        point.x, point.y, point.z = float(x), float(y), float(z)
        point.reflectivity, point.tag, point.line = 70, 0, i % 4
        point.offset_time = i * 100_000_000 // len(values)
        points.append(point)

    def tick_imu():
        msg = Imu()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'livox_frame'
        msg.orientation.w = 1.0
        # The fixture configuration uses acc_norm=1 (g units).
        msg.linear_acceleration.z = 1.0
        imu.publish(msg)

    def tick_lidar():
        # Deliver a completed 100 ms scan, with IMU samples already covering it.
        stamp = node.get_clock().now().nanoseconds - 100_000_000
        msg = CustomMsg()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.header.frame_id = 'livox_frame'
        msg.timebase, msg.point_num, msg.points = stamp, len(points), points
        lidar.publish(msg)

    timers = [node.create_timer(.005, tick_imu), node.create_timer(.1, tick_lidar)]
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def verify_pipeline(root):
    import yaml
    from scanner_backend.config import load_config
    from scanner_backend.manager import ScannerManager
    from scanner_backend.pcd import read_pcd
    from scanner_backend.processes import ManagedProcess
    from scanner_backend.ros_bridge import RosBridge

    root = Path(root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    config = load_config(project_root=str(root))
    config['minimum_free_bytes'] = 0
    config['pcd_interval'] = 10
    config['initialization_timeout'] = 50
    config['disconnect_timeout'] = 8
    fixture_config = root / 'synthetic-fixture.yaml'
    settings = yaml.safe_load(RosBridge.default_pointlio_config().read_text())
    params = settings['laserMapping']['ros__parameters']
    params.update({'mapping/extrinsic_T': [0., 0., 0.], 'init_map_size': 20,
                   'mapping/acc_norm': 1.0, 'check_satu': False,
                   'filter_size_surf': .3, 'filter_size_map': .3})
    fixture_config.write_text(yaml.safe_dump(settings))
    config['pointlio_config'] = str(fixture_config)
    def factory(name, argv, logfile, on_log):
        if name == 'radar':
            argv = ['/usr/bin/python3', str(Path(__file__).resolve()), '--publish']
        return ManagedProcess(name, argv, logfile, on_log)

    manager = ScannerManager(config, process_factory=factory)
    manager.attach_bridge(RosBridge(manager))
    def wait_for(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            manager.tick()
            if manager.error: raise AssertionError(manager.error)
            if time.monotonic() > deadline:
                raise TimeoutError('Pipeline timeout: ' + repr(manager.status()))
            time.sleep(.05)
    try:
        project = manager.dispatch('project.create', {'name': 'SYNTHETIC ROS pipeline acceptance'})
        manager.dispatch('driver.start')
        wait_for(lambda: not manager.operation and manager.connected(), 20)
        manager.dispatch('scan.start')
        wait_for(lambda: not manager.operation and manager.state == 'scanning', 65)
        wait_for(lambda: manager.capture is not None and manager.capture.frame_count >= 15, 20)
        manager.dispatch('scan.stop')
        wait_for(lambda: not manager.operation and not manager.active_id, 65)
        item = manager.project_info(project['id'])
        path = Path(item['path'])
        assert item['status'] == 'completed', item
        preview, count = read_pcd(path / 'map.pcd', 1000)
        assert count > 0 and preview
        assert item['odometry_count'] > 0
        assert item['artifacts']['native_pcd']
        metadata = yaml.safe_load((path / 'raw/metadata.yaml').read_text())
        topics = metadata['rosbag2_bagfile_information']['topics_with_message_count']
        types = {row['topic_metadata']['name']: row['topic_metadata']['type'] for row in topics}
        assert types['/livox/lidar'] == 'livox_ros_driver2/msg/CustomMsg', types
        assert types['/livox/imu'] == 'sensor_msgs/msg/Imu', types
        assert types['/aft_mapped_to_init'] == 'nav_msgs/msg/Odometry', types
        from scanner_backend.dufomap_export import export_bag, project_source, read_frame
        bag, parameters, settings = project_source(path)
        exported = root / ('dufomap-' + project['id'])
        conversion = export_bag(bag, exported, parameters,
                                cloud_topic=settings['cloud_topic'], odom_topic=settings['odom_topic'],
                                map_frame=settings['map_frame'])
        assert conversion['frames'] >= 2 and conversion['points'] > 0
        assert conversion['exact_matches'] > 0
        converted, viewpoint = read_frame(exported / 'pcd/000000.pcd')
        assert converted.shape[1] == 4 and len(viewpoint) == 7
        print('ROS bag DUFOMap export passed: MCAP, real Point-LIO stamps, saved extrinsics and world-frame PCD', flush=True)
        print('ROS pipeline passed: official raw types, real Point-LIO outputs, MCAP, native PCD and archive', flush=True)
        print('SYNTHETIC integration project: ' + str(path), flush=True)
    finally:
        manager.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--publish', action='store_true')
    parser.add_argument('--project-root', default='/tmp/scanner-ros-acceptance')
    args = parser.parse_args()
    publish_fixture() if args.publish else verify_pipeline(args.project_root)
