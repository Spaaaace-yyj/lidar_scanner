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
from scanner_backend.navigation_export import NavigationOptions, default_robot_urdf, export_navigation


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
    source = root/'handheld.pcd'
    write_frame(source, np.vstack([floor, wall]).astype('<f4').tobytes(), [0,0,0,1,0,0,0])
    # A real tilted mount tests compensation of BOTH rotation and translation.
    # Also resolve the shipped snapshot so missing installed data fails CI.
    default_urdf = default_robot_urdf()
    assert default_urdf.is_file()
    installed_config=Path(get_package_share_directory('scanner_backend'))/'config'
    assert (installed_config/'lcrm_navigation.urdf').is_file()
    assert (installed_config/'LCRM_Navigation-LICENSE.txt').is_file()
    robot = root/'tilted_robot.urdf'
    robot.write_text(default_urdf.read_text().replace('xyz="-0.2 0.1 0.44" rpy="0 0 0"',
                                                   'xyz="-0.2 0.1 0.44" rpy="0.1 0.3 -0.2"'))
    report = export_navigation(source, root/'bundle', NavigationOptions(ground_z=-1.25, yaw_deg=90.,
                               offset_x=2., offset_y=-3., ground_fill_radius=0.), robot, progress=print)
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
            joint.name=['gimbal_yaw_joint','gimbal_yaw_odom_joint']; joint.position=[0.,0.]
            publisher.publish(joint)
            rclpy.spin_once(node, timeout_sec=.05)
            if received and tf_buffer.can_transform('base_footprint', 'front_mid360', rclpy.time.Time()):
                break
        assert received, 'map_server did not publish the exported map'
        tf = tf_buffer.lookup_transform('base_footprint','front_mid360',rclpy.time.Time()).transform
        a = np.eye(4)
        a[:3,:3] = rotation([tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w])
        a[:3,3] = [tf.translation.x,tf.translation.y,tf.translation.z]
        np.testing.assert_allclose(a, report['T_map_pcd_runtime'], atol=1e-10)
        subprocess.run([str(binary), str(root/'bundle/scan.pcd'), str(root/'bundle/map_frame.pcd'),
                        *[f'{v:.17g}' for v in a.ravel()]], check=True)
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
        (root/'acceptance.json').write_text(json.dumps({'state':'passed','TF':a.tolist(),
          'map_server_statistics':stats,'source_navigation_commit':report['navigation_commit']}, indent=2))
        print('PASS: actual robot_state_publisher TF, PCL prior loading, Nav2 origin/axis and unknown/free/occupied cells', flush=True)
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
