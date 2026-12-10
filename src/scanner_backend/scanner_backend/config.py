import ipaddress
import json
from pathlib import Path

from .storage import atomic_json


def default_config():
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('scanner_backend')) / 'config/defaults.json'
    except (ImportError, LookupError):
        path = Path(__file__).resolve().parents[1] / 'config/defaults.json'
    with path.open(encoding='utf-8') as stream:
        return json.load(stream)


def validate(config):
    for name in ['lidar_ip', 'host_ip']:
        ipaddress.IPv4Address(config[name])
    for name in ['lidar_topic', 'imu_topic', 'cloud_topic', 'odom_topic']:
        if not isinstance(config[name], str) or not config[name].startswith('/') or any(c.isspace() for c in config[name]):
            raise ValueError('话题名称必须为以 / 开头、不含空格的绝对名称')
    if config['bag_storage'] not in ['mcap', 'sqlite3']:
        raise ValueError('录包格式只支持 mcap 或 sqlite3')
    if not 0.01 <= float(config['preview_voxel']) <= 10:
        raise ValueError('预览体素大小须在 0.01–10 米之间')
    if not 1000 <= int(config['preview_max_points']) <= 500000:
        raise ValueError('预览点数须在 1000–500000 之间')
    if int(config['preview_cache_points']) < int(config['preview_max_points']):
        raise ValueError('预览缓存点数不能小于显示点数')
    if not 1 <= int(config['pcd_interval']) <= 10000:
        raise ValueError('Point-LIO 分片间隔须为 1–10000 帧')
    for name in ['disconnect_timeout', 'initialization_timeout', 'recorder_start_timeout']:
        if not 0.1 <= float(config[name]) <= 300:
            raise ValueError(name + ' 超出范围')
    if int(config['capture_queue_bytes']) < 1024 * 1024 or int(config['minimum_free_bytes']) < 0:
        raise ValueError('存储或缓存容量配置无效')
    if not isinstance(config['configure_dest'], bool):
        raise ValueError('configure_dest 必须为布尔值')
    config['project_root'] = str(Path(config['project_root']).expanduser().resolve())
    return config


def load_config(path=None, project_root=None):
    config = default_config()
    if path and Path(path).exists():
        with Path(path).open(encoding='utf-8') as stream:
            overrides = json.load(stream)
        unknown = set(overrides) - set(config)
        if unknown:
            raise ValueError('未知配置项：' + ', '.join(sorted(unknown)))
        config.update(overrides)
    if project_root:
        config['project_root'] = project_root
    return validate(config)
