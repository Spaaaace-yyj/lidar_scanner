#!/usr/bin/env python3
"""Verify the same native Livox message module loaded by the GUI backend."""
import importlib.util
import sys
import traceback


def main():
    print('后台 Python：' + sys.executable + ' (' + sys.version.split()[0] + ')', flush=True)
    try:
        spec = importlib.util.find_spec('livox_ros_driver2')
        print('Livox 消息包：' + str(spec.origin if spec else '未找到'), flush=True)
        from rosidl_generator_py import import_type_support
        import_type_support('livox_ros_driver2')
        from livox_ros_driver2.msg import CustomMsg
        from rclpy.type_support import check_for_type_support
        check_for_type_support(CustomMsg)
    except Exception:
        traceback.print_exc()
        print('Livox Python 消息扩展加载失败。请关闭扫描仪后运行 ./build.sh --fresh；'
              '完整异常见上方。', file=sys.stderr)
        return 1
    print('官方 Livox 消息类型支持加载正常。', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
