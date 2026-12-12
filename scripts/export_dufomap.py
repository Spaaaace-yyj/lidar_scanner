#!/usr/bin/env python3
"""Offline DUFOMap export. Read a completed scanner project or a rosbag2 directory."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/scanner_backend'))
from scanner_backend.dufomap_export import export_bag, project_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--project', help='完整扫描仪项目目录，自动使用raw和采集时配置')
    source.add_argument('--bag', help='独立rosbag2目录，需要同时提供--pointlio-config')
    parser.add_argument('--pointlio-config', action='append', default=[], help='实际采集时Point-LIO配置；可重复，后者覆盖前者')
    parser.add_argument('--output', required=True, help='新的导出目录；拒绝覆盖已有目录')
    parser.add_argument('--cloud-topic')
    parser.add_argument('--odom-topic')
    parser.add_argument('--map-frame')
    parser.add_argument('--start', type=float, default=0., help='相对第一帧建图点云的起点秒数')
    parser.add_argument('--duration', type=float, help='导出片段秒数，省略则到包末尾')
    parser.add_argument('--stride', type=int, default=1, help='每N帧保留一帧；首次测试建议1')
    parser.add_argument('--max-pose-gap', type=float, default=.15, help='插值允许的最大前后位姿间隔，秒；不外推')
    args = parser.parse_args()
    if args.project:
        if args.pointlio_config: parser.error('--project 自动读取采集时配置，不与--pointlio-config混用')
        bag, paths, config = project_source(args.project)
    else:
        if not args.pointlio_config: parser.error('--bag 需要 --pointlio-config 指定采集时实际参数')
        bag, paths, config = args.bag, args.pointlio_config, {}
    export_bag(bag, args.output, paths,
               cloud_topic=args.cloud_topic or config.get('cloud_topic', '/cloud_registered'),
               odom_topic=args.odom_topic or config.get('odom_topic', '/aft_mapped_to_init'),
               map_frame=args.map_frame or config.get('map_frame', 'camera_init'),
               start=args.start, duration=args.duration, stride=args.stride, maximum_gap=args.max_pose_gap)


if __name__ == '__main__':
    try: main()
    except (RuntimeError, ValueError, OSError, KeyError) as error:
        print('DUFOMap导出失败：' + str(error), file=sys.stderr); raise SystemExit(2)
