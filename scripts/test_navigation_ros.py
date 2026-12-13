#!/usr/bin/env python3
"""Acceptance with real Humble map_server, robot_state_publisher TF and PCL.

Run after source install/setup.bash. No lidar, navigation source checkout,
rosbag or external robot is needed. Evidence remains in /tmp for CI upload.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/scanner_backend'))
from scanner_backend.dufomap_export import rotation, write_frame
from scanner_backend.navigation_export import NavigationOptions, default_robot_urdf, export_navigation, rpy_matrix
from scanner_backend.cloud_processing import ProcessingOptions, process_cloud


def main():
    import rclpy
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener
    from ament_index_python.packages import get_package_share_directory

    root = Path('/tmp/scanner-navigation-acceptance')/uuid.uuid4().hex[:8]
    root.mkdir(parents=True)
    x, y = np.meshgrid(np.arange(-.975, 1., .05), np.arange(-.975, 1., .05))
    floor = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, -1.25), np.full(x.size, 42.)])
    y, z = np.meshgrid(np.arange(-.975, 1., .05), np.arange(-1.25, .75, .05))
    wall = np.column_stack([np.full(y.size, .525), y.ravel(), z.ravel(), np.full(y.size, 83.)])
    x, y = np.meshgrid(np.arange(1.025, 7., .05), np.arange(-.975, 1., .05))
    slope = np.tan(np.deg2rad(28.))
    ramp = np.column_stack([x.ravel(), y.ravel(), -1.25+slope*(x.ravel()-1.), np.full(x.size, 27.)])
    elevated = np.array([[5.025, .425, -1.25+slope*4.025+.22, 111.],
                         [5.025, -.425, -1.25+3.5, 91.]])
    source_points = np.vstack([floor, wall, ramp, elevated])
    tilt = rpy_matrix(.13, 0., 0.)
    source_points[:, :3] = source_points[:, :3]@tilt.T
    source = root/'handheld.pcd'
    write_frame(source, source_points.astype('<f4').tobytes(), [0,0,0,1,0,0,0])
    source_bytes = source.read_bytes()
    processed = process_cloud(source, root/'processed', ProcessingOptions(seed=tuple(tilt@np.array([0., 0., -1.25])),
                              remove_outliers=False, planar_smoothing=False), progress=print)
    assert source.read_bytes()==source_bytes, 'offline processing changed the original map'
    assert processed['ground_plane']['tilt_deg'] > 7., 'tilted floor was not actually calibrated'
    # Actual dev_new_urdf robot has a tilted MID360 and an IMU offset. It is
    # reference TF only: loading the MAP must not apply this mount again.
    default_urdf = default_robot_urdf()
    assert default_urdf.is_file()
    installed_config=Path(get_package_share_directory('scanner_backend'))/'config'
    assert (installed_config/'lcrm_navigation.urdf').is_file()
    assert (installed_config/'LCRM_Navigation-LICENSE.txt').is_file()
    robot = root/'lc_sentry2027.urdf'
    robot.write_text(default_urdf.read_text())
    report = export_navigation(processed['pcd'], root/'bundle', NavigationOptions(ground_z=0., yaw_deg=90.,
                               offset_x=2., offset_y=-3., ground_fill_radius=0.), robot,
                               joint_positions={'yaw_joint':.63}, progress=print)
    # Compile against actual Humble/PCL instead of reimplementing its PCD IO.
    build = root/'pcl-check-build'
    subprocess.run(['cmake', '-S', str(Path(__file__).with_name('navigation_pcd_check')), '-B', str(build),
                    '-DCMAKE_BUILD_TYPE=Release'], check=True)
    subprocess.run(['cmake', '--build', str(build), '--parallel', '1'], check=True)
    binary = build/'check_navigation_pcd'
    parameters = root/'robot_parameters.json'
    parameters.write_text(json.dumps({'navigation_export_robot': {'ros__parameters': {'robot_description': robot.read_text()}}}))
    processes, streams = [], []
    rclpy.init()
    node = rclpy.create_node('navigation_export_acceptance')
    received = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    subscription = node.create_subscription(OccupancyGrid, '/map', received.append, qos)
    tf_buffer = Buffer(); tf_listener = TransformListener(tf_buffer, node)
    publisher = node.create_publisher(JointState, '/joint_states', 10)
    try:
        commands = [
            ['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-r', '__node:=navigation_export_map',
             '-p', 'yaml_filename:='+str(root/'bundle/map.yaml'), '-p', 'frame_id:=map'],
            ['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args',
             '-r', '__node:=navigation_export_robot', '--params-file', str(parameters)],
        ]
        for index, command in enumerate(commands):
            stream = (root/f'process-{index}.log').open('w'); streams.append(stream)
            processes.append(subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True))
        client = node.create_client(ChangeState, '/navigation_export_map/change_state')
        assert client.wait_for_service(timeout_sec=15.), 'map_server lifecycle service missing'
        for transition in [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]:
            request = ChangeState.Request(); request.transition.id = transition
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
            assert future.done() and future.result().success, 'map_server lifecycle transition failed'
        deadline = time.monotonic()+15.
        while time.monotonic()<deadline:
            joint = JointState(); joint.header.stamp=node.get_clock().now().to_msg()
            joint.name=['yaw_joint']; joint.position=[.63]
            publisher.publish(joint)
            rclpy.spin_once(node, timeout_sec=.05)
            if received and tf_buffer.can_transform('base_footprint', 'mid360_imu', rclpy.time.Time()):
                break
        assert received, 'map_server did not publish the exported map'
        tf = tf_buffer.lookup_transform('base_footprint','mid360_imu',rclpy.time.Time()).transform
        a = np.eye(4)
        a[:3,:3] = rotation([tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w])
        a[:3,3] = [tf.translation.x,tf.translation.y,tf.translation.z]
        np.testing.assert_allclose(a, report['T_robot_base_body'], atol=1e-10)
        assert not np.allclose(a,np.eye(4)), 'test must include a nontrivial mounting transform'
        np.testing.assert_array_equal(report['T_map_pcd_runtime'],np.eye(4))
        assert report['navigation_branch']=='dev_new_urdf'
        assert report['output_points']==processed['statistics']['output_points'], 'navigation export lost processed 3D points'
        assert report['statistics']['ground_height_max'] > 2.5, 'ramp still limited by global Z band'
        assert (root/'bundle/scan.pcd').read_bytes()==(root/'bundle/map_frame.pcd').read_bytes()
        subprocess.run([str(binary), str(root/'bundle/scan.pcd'), str(root/'bundle/map_frame.pcd')], check=True)
        message = received[-1]
        assert message.header.frame_id=='map'
        assert message.info.width==report['width'] and message.info.height==report['height']
        np.testing.assert_allclose([message.info.origin.position.x, message.info.origin.position.y],
                                   report['map_origin'][:2], atol=1e-6)
        cells = np.asarray(message.data, dtype=np.int16).reshape(message.info.height, message.info.width)
        stats = report['statistics']
        assert int((cells==-1).sum())==stats['unknown_cells'], 'unknown PGM pixels reloaded incorrectly'
        assert int((cells==0).sum())==stats['free_cells'], 'free PGM pixels reloaded incorrectly'
        assert int((cells==100).sum())==stats['occupied_cells'], 'occupied PGM pixels reloaded incorrectly'
        def at(x,y):
            col = int(np.floor((x-message.info.origin.position.x)/message.info.resolution))
            row = int(np.floor((y-message.info.origin.position.y)/message.info.resolution))
            return int(cells[row,col])
        assert at(1.975, -2.475)==100, 'world XY wall coordinates do not match Nav2'
        assert at(2.525, -3.475)==0, 'observed floor is not traversable'
        assert at(.6,-4.4)==-1, 'unobserved padding must remain unknown'
        assert at(1.975,2.025)==0, 'high ramp ground was blocked by datum-relative height'
        assert at(1.575,2.025)==100, 'obstacle on the high ramp is missing'
        assert at(2.425,2.025)==0, 'overhead return incorrectly blocks ground far below it'
        (root/'acceptance.json').write_text(json.dumps({'state':'passed','robot_reference_TF':a.tolist(),
          'prior_map_loading':'as_is_map_frame','T_map_pcd_runtime':report['T_map_pcd_runtime'],
          'navigation_branch':report['navigation_branch'], 'map_server_statistics':stats,
          'processing_T':processed['T_processed_input'], 'processing_ground_plane':processed['ground_plane'],
          'source_navigation_commit':report['navigation_commit']}, indent=2))
        print('PASS: tilted floor processing, dev_new_urdf PCL AS-IS loading, lc_sentry2027 TF, Nav2 origin/axis, continuous ramp and relative-height obstacles', flush=True)
        return 0
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try: process.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3.)
        for stream in streams: stream.close()
        node.destroy_subscription(subscription)
        node.destroy_node(); rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
