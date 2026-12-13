"""Offline LCRM navigation bundle. ROS is NOT needed to export or inspect it.

LCRM dev_new_urdf loads the prior PCD AS-IS in map coordinates. scan.pcd,
map_frame.pcd and the PGM all use T_map_scan p. Robot URDF and joint poses
describe the robot TF only and MUST NOT transform the complete world map.

The offline rasterizer follows terrain_analysis's neighborhood ground quantile
and relative-height obstacle test. It is not a replay of slam_toolbox: observed
ground supplies free-space evidence and unobserved regions remain unknown.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import math
from pathlib import Path
import shutil
import time
import xml.etree.ElementTree as ET

import numpy as np

from .pcd import _header, iter_pcd_xyzi
from .storage import atomic_json, utc_now

NAV_REPOSITORY = 'https://github.com/LC-RoboMaster/LCRM_Navigation'
NAV_BRANCH = 'dev_new_urdf'
NAV_COMMIT = '83824fccd82cd0318e0c1d0cd286a5fb1fa609d4'
NAV_PROFILE = 'lcrm-dev_new_urdf-map-v2'
URDF_SOURCE_PATH = 'src/lc_robot_description/urdf/lc_sentry2027.urdf'
URDF_SOURCE_BLOB = 'e8d7d8f7b4dbe09b6b021d687ffe17aa6063301a'


@dataclass(frozen=True)
class NavigationOptions:
    resolution: float = .05
    roll_deg: float = 0.
    pitch_deg: float = 0.
    yaw_deg: float = 0.
    offset_x: float = 0.
    offset_y: float = 0.
    ground_z: float | None = None  # measured AFTER rotation, before translation
    ground_band: float = .3
    ground_tolerance: float = .06
    ground_quantile: float = .2
    terrain_cell: float = .2
    minimum_ground_points: int = 10
    min_obstacle_height: float = .1
    max_obstacle_height: float = .5
    minimum_obstacle_points: int = 1
    max_step_height: float = .1
    ground_fill_radius: float = .1
    padding: float = .5
    maximum_cells: int = 12_000_000
    # Optional crop in FINAL map coordinates. Crops BOTH 3D and 2D products.
    bounds: tuple | None = None  # xmin, ymin, xmax, ymax

    def validate(self):
        values = asdict(self)
        numeric = [v for k, v in values.items() if k != 'bounds' and v is not None]
        if not np.isfinite(numeric).all():
            raise ValueError('导航导出参数必须为有限数字')
        if not (.01 <= self.resolution <= .5 and .05 <= self.terrain_cell <= 1.
                and self.resolution <= self.terrain_cell and 0. <= self.ground_quantile <= .5
                and 0.02 <= self.ground_band <= 1. and 0 < self.ground_tolerance <= self.ground_band
                and 0 < self.min_obstacle_height < self.max_obstacle_height <= 5.
                and self.ground_tolerance < self.min_obstacle_height
                and 0 < self.max_step_height <= 1. and 0 <= self.ground_fill_radius <= .5
                and 0 <= self.padding <= 10.):
            raise ValueError('分辨率、地面范围或障碍高度参数无效，请检查参数关系')
        for k in ['minimum_ground_points', 'minimum_obstacle_points', 'maximum_cells']:
            if isinstance(values[k], bool) or int(values[k]) != values[k] or values[k] < 1:
                raise ValueError(k + ' 必须为正整数')
        if self.maximum_cells > 12_000_000:
            raise ValueError('栅格上限不得超过 1200 万；请裁剪地图或增大分辨率')
        if self.bounds is not None:
            if (len(self.bounds) != 4 or not np.isfinite(self.bounds).all()
                    or self.bounds[0] >= self.bounds[2] or self.bounds[1] >= self.bounds[3]):
                raise ValueError('裁剪范围应为 xmin ymin xmax ymax')
        return self


def default_robot_urdf():
    local = Path(__file__).resolve().parents[1] / 'config/lcrm_navigation.urdf'
    if local.is_file():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('scanner_backend')) / 'config/lcrm_navigation.urdf'


def rpy_matrix(roll, pitch, yaw):
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]], dtype=np.float64)


def robot_transform(path=None, base_frame='base_footprint', lidar_frame='mid360_imu', joint_positions=None):
    """Resolve URDF joint origins and joint motion; never use mesh visual poses."""
    path = Path(path or default_robot_urdf()).expanduser().resolve()
    if path.stat().st_size > 4 * 1024 * 1024:
        raise ValueError('URDF 超过 4 MiB，请使用不含网格数据的 URDF')
    raw = path.read_bytes()
    if b'<!DOCTYPE' in raw.upper() or b'<!ENTITY' in raw.upper():
        raise ValueError('URDF 不允许 XML 外部实体')
    root = ET.fromstring(raw)
    if root.tag != 'robot':
        raise ValueError('需要展开后的 URDF；不能直接传入 SDF/xacro')
    joints, links = {}, {e.attrib['name'] for e in root.findall('link')}
    positions = dict(joint_positions or {})
    if not all(isinstance(k, str) and np.isfinite(v) for k, v in positions.items()):
        raise ValueError('关节位置须为名称到有限数值的映射，角度单位为弧度')
    for joint in root.findall('joint'):
        parent, child = joint.find('parent'), joint.find('child')
        if parent is None or child is None:
            raise ValueError('URDF joint 缺少 parent/child')
        child = child.attrib['link']
        if child in joints:
            raise ValueError('URDF 同一 link 有多个父关节')
        joints[child] = (parent.attrib['link'], joint)
    if base_frame not in links or lidar_frame not in links:
        raise ValueError(f'URDF 缺少 {base_frame} 或 {lidar_frame}；请导入机器人实际展开的 URDF')
    chain, child, seen = [], lidar_frame, set()
    while child != base_frame:
        if child in seen or child not in joints:
            raise ValueError('URDF 中无法找到 base_frame 到 lidar_frame 的无环关节链')
        seen.add(child)
        parent, joint = joints[child]
        chain.append(joint)
        child = parent
    result, used, implicit_zero = np.eye(4), {}, []
    for joint in reversed(chain):
        origin = joint.find('origin')
        def triple(name, default):
            text = origin.attrib.get(name, default) if origin is not None else default
            vector = np.asarray(text.split(), dtype=float)
            if vector.shape != (3,) or not np.isfinite(vector).all():
                raise ValueError('URDF origin 无效')
            return vector
        transform = np.eye(4)
        transform[:3, 3] = triple('xyz', '0 0 0')
        transform[:3, :3] = rpy_matrix(*triple('rpy', '0 0 0'))
        kind, name = joint.attrib.get('type'), joint.attrib['name']
        if kind != 'fixed':
            if kind not in {'continuous', 'revolute', 'prismatic'} or joint.find('mimic') is not None:
                raise ValueError('URDF 关节类型暂不支持；请提供已固定实际关节位置的 URDF')
            axis_element = joint.find('axis')
            axis = np.asarray((axis_element.attrib.get('xyz', '1 0 0') if axis_element is not None else '1 0 0').split(), dtype=float)
            if axis.shape != (3,) or not np.isfinite(axis).all() or np.linalg.norm(axis) < 1e-12:
                raise ValueError('URDF 关节轴无效')
            axis /= np.linalg.norm(axis)
            value = float(positions.get(name, 0.))
            used[name] = value
            if name not in positions:
                implicit_zero.append(name)
            motion = np.eye(4)
            if kind == 'prismatic':
                motion[:3, 3] = axis * value
            else:
                x, y, z = axis
                cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                motion[:3, :3] = np.eye(3) + math.sin(value)*cross + (1-math.cos(value))*(cross @ cross)
            transform = transform @ motion
        result = result @ transform
    unknown = positions.keys() - used.keys()
    if unknown:
        raise ValueError('指定了不在雷达 TF 链上的活动关节：' + ', '.join(sorted(unknown)))
    bundled = path == default_robot_urdf().resolve()
    return result, {'path': str(path), 'sha256': hashlib.sha256(raw).hexdigest(),
                    'base_frame': base_frame, 'lidar_frame': lidar_frame,
                    'joint_positions': used, 'implicit_zero_joints': implicit_zero,
                    'bundled_snapshot': bundled, 'role': 'robot_tf_reference_only',
                    'source': {'repository': NAV_REPOSITORY, 'branch': NAV_BRANCH,
                               'commit': NAV_COMMIT, 'path': URDF_SOURCE_PATH,
                               'blob': URDF_SOURCE_BLOB} if bundled else None}


def _pcd_header(count):
    return ('# .PCD v0.7 - Lidar Scanner navigation export\nVERSION 0.7\n'
            'FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
            f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n').encode('ascii')


def _stat(path):
    stat = path.stat()
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns


def _crop(points, bounds):
    if bounds is None:
        return points
    xmin, ymin, xmax, ymax = bounds
    return points[(points[:, 0] >= xmin) & (points[:, 0] < xmax)
                  & (points[:, 1] >= ymin) & (points[:, 1] < ymax)]


def _inspect(path, options, rotation, check):
    with path.open('rb') as stream:
        count = _header(stream)[4]
    stride = max(1, math.ceil(count / 200000))
    samples, low, high, total, valid, index = [], np.full(2, np.inf), np.full(2, -np.inf), 0, 0, 0
    for block in iter_pcd_xyzi(path):
        check()
        total += len(block)
        select = np.arange(index, index + len(block)) % stride == 0
        index += len(block)
        mask = np.isfinite(block).all(axis=1)
        block, select = block[mask], select[mask]
        block[:, :3] = block[:, :3] @ rotation.T
        block[:, :2] += [options.offset_x, options.offset_y]
        if not np.isfinite(block).all() or (np.abs(block[:, :3]) > 1_000_000).any():
            raise ValueError('坐标范围超过 1000 km；请检查点云单位是否为米及地图偏移')
        if options.bounds is not None:
            keep = ((block[:, 0] >= options.bounds[0]) & (block[:, 0] < options.bounds[2])
                    & (block[:, 1] >= options.bounds[1]) & (block[:, 1] < options.bounds[3]))
            block, select = block[keep], select[keep]
        valid += len(block)
        if len(block):
            low = np.minimum(low, block[:, :2].min(axis=0))
            high = np.maximum(high, block[:, :2].max(axis=0))
            samples.append(block[select, :3])
    if valid < 3:
        raise ValueError('有效点少于 3 个；请检查 PCD 和裁剪范围')
    sample = np.concatenate(samples) if samples else np.empty((0, 3))
    return total, valid, low, high, sample


def _estimate_ground(sample):
    """Lowest supported horizontal plane, independent of ceiling point density.

    A suggestion for a SINGLE LEVEL, not semantic floor detection. Ceilings and
    multi-level terrain require the user's height/crop selection and preview.
    """
    if len(sample) < 20:
        raise ValueError('自动估计地面需要更多点；请手动指定旋转后的地面 Z')
    z_low, z_high = sample[:, 2].min(), sample[:, 2].max()
    if z_high - z_low > 200:
        raise ValueError('高度范围过大，请裁剪到一层并手动指定地面 Z')
    step = .05
    selected = sample
    z_bin = np.floor(selected[:, 2] / step).astype(np.int64)
    covered = np.column_stack([np.floor(selected[:, :2] / .2).astype(np.int64), z_bin])
    covered = np.unique(covered, axis=0)
    bins, counts = np.unique(covered[:, 2], return_counts=True)
    # Adjacent bins may split a noisy floor. A global fraction-of-maximum
    # threshold would reject a small observed floor below a much wider ceiling.
    support = dict(zip(bins.tolist(), counts.tolist()))
    scores = np.array([support.get(int(b)-1, 0) + int(n) + support.get(int(b)+1, 0)
                       for b, n in zip(bins, counts)])
    score_map = dict(zip(bins.tolist(), scores.tolist()))
    # A floor should be below the bulk of non-planar scene returns. If only a
    # high ceiling is supported, ask for a floor pick rather than exporting it
    # as traversable terrain. An entirely planar floor-only cloud is allowed.
    upper = float('inf') if z_high-z_low < .18 else float(np.median(sample[:, 2])-.15)
    candidates = [int(b) for b, score in zip(bins, scores) if score >= 10
                  and (b+.5)*step <= upper
                  and score >= score_map.get(int(b)-1, 0) and score >= score_map.get(int(b)+1, 0)]
    random = np.random.default_rng(19)
    for height_bin in candidates:
        near = selected[np.abs(selected[:, 2]-(height_bin+.5)*step) <= .09]
        if len(near) < 30:
            continue
        # Balance repeated scans in all three dimensions, not just XY: selecting
        # only one z per XY would make a horizontal wall cross-section look flat.
        _, indices = np.unique(np.floor(near / [.05, .05, .01]).astype(np.int64), axis=0, return_index=True)
        near = near[indices]
        if len(near) < 30:
            continue
        if len(near) > 6000:
            near = near[random.choice(len(near), 6000, replace=False)]
        best = None
        for _ in range(64):
            a, b, c = near[random.choice(len(near), 3, replace=False)]
            normal = np.cross(b-a, c-a)
            norm = np.linalg.norm(normal)
            if norm < 1e-8 or abs(normal[2])/norm < math.cos(math.radians(15)):
                continue
            residual = np.abs((near-a) @ (normal/norm))
            inliers = residual <= .025
            if inliers.mean() >= .65 and (best is None or inliers.sum() > best.sum()):
                best = inliers
        if best is None:
            continue
        plane = near[best]
        # Reject one wall edge / a narrow stripe, even when RANSAC finds a plane.
        if (len(np.unique(np.floor(plane[:, :2]/.2), axis=0)) < 10
                or np.linalg.eigvalsh(np.cov(plane[:, :2].T))[0] < .015):
            continue
        return float(np.median(plane[:, 2]))
    raise ValueError('未找到有足够面积的近水平地面；请在三维视图拾取地面或手动指定旋转后的地面 Z')


def _neighbor_sum(values):
    padded = np.pad(values, 1)
    result = np.zeros_like(values)
    for y in range(3):
        for x in range(3):
            result += padded[y:y+values.shape[0], x:x+values.shape[1]]
    return result


def _rasterize(path, options, origin, width, height, check, progress):
    resolution = options.resolution
    scale = max(1, math.ceil(options.terrain_cell / resolution))
    coarse_width, coarse_height = math.ceil(width/scale), math.ceil(height/scale)
    bin_width = .02
    bins = max(1, math.ceil(2 * options.ground_band / bin_width))
    # Explicit memory bound independent of map scan count and UI preview budget.
    if coarse_width * coarse_height * bins > 32_000_000:
        raise ValueError('地面统计网格过大；请裁剪地图、增大地形单元或减小地面高度范围')
    hist = np.zeros((bins, coarse_height, coarse_width), dtype=np.uint32)
    height_sums = np.zeros(hist.shape, dtype=np.float64)
    for points in iter_pcd_xyzi(path):
        check()
        mask = np.abs(points[:, 2]) <= options.ground_band
        ground = points[mask]
        xy = np.floor((ground[:, :2]-origin) / (resolution * scale)).astype(np.int64)
        xy[:, 0] = np.clip(xy[:, 0], 0, coarse_width-1)
        xy[:, 1] = np.clip(xy[:, 1], 0, coarse_height-1)
        zi = np.clip(((ground[:, 2]+options.ground_band)/bin_width).astype(np.int64), 0, bins-1)
        np.add.at(hist, (zi, xy[:, 1], xy[:, 0]), 1)
        np.add.at(height_sums, (zi, xy[:, 1], xy[:, 0]), ground[:, 2])
    total = _neighbor_sum(hist.sum(axis=0, dtype=np.uint64))
    required = np.floor(options.ground_quantile * total).astype(np.uint64) + 1
    cumulative = np.zeros_like(total)
    elevation = np.full(total.shape, np.nan, dtype=np.float32)
    for b in range(bins):
        check()
        bin_counts = _neighbor_sum(hist[b].astype(np.uint64))
        cumulative += bin_counts
        hit = (cumulative >= required) & np.isnan(elevation) & (total >= options.minimum_ground_points)
        bin_heights = _neighbor_sum(height_sums[b])
        elevation[hit] = bin_heights[hit] / bin_counts[hit]
    del hist, height_sums
    progress('地面高度统计完成，正在生成障碍与可通行栅格')
    free = np.zeros((height, width), dtype=bool)
    hits = np.zeros((height, width), dtype=np.uint32)
    for points in iter_pcd_xyzi(path):
        check()
        xy = np.floor((points[:, :2]-origin) / resolution).astype(np.int64)
        # Float32 PCD rounding at an exact grid border can move a point by a
        # fraction of a micrometre. The original bounds were checked above.
        xy[:, 0] = np.clip(xy[:, 0], 0, width-1)
        xy[:, 1] = np.clip(xy[:, 1], 0, height-1)
        cx, cy = xy[:, 0]//scale, xy[:, 1]//scale
        ground = elevation[cy, cx]
        known = np.isfinite(ground)
        relative = points[:, 2] - np.where(known, ground, 0.)
        ground_hits = known & (np.abs(relative) <= options.ground_tolerance)
        free[xy[ground_hits, 1], xy[ground_hits, 0]] = True
        obstacles = (relative >= options.min_obstacle_height) & (relative <= options.max_obstacle_height)
        np.add.at(hits, (xy[obstacles, 1], xy[obstacles, 0]), 1)
    # Height discontinuities block platform edges even where the raised surface
    # itself becomes a locally flat ground estimate.
    edges = np.zeros(elevation.shape, dtype=bool)
    for axis in [0, 1]:
        difference = np.abs(np.diff(elevation, axis=axis)) > options.max_step_height
        if axis == 0:
            edges[:-1] |= difference
            edges[1:] |= difference
        else:
            edges[:, :-1] |= difference
            edges[:, 1:] |= difference
    occupied = (hits >= options.minimum_obstacle_points)
    occupied |= np.repeat(np.repeat(edges, scale, axis=0), scale, axis=1)[:height, :width]
    free &= ~occupied
    radius = math.floor(options.ground_fill_radius / resolution + 1e-9)
    if radius:
        # Small, explicit ground coverage assumption. Never fill the bounding
        # rectangle / convex hull; occupied evidence always wins below.
        for _ in range(radius):
            check()
            source = np.pad(free, 1)
            free |= source[:-2, 1:-1] | source[2:, 1:-1] | source[1:-1, :-2] | source[1:-1, 2:]
            free &= ~occupied
    image = np.full((height, width), 205, dtype=np.uint8)
    image[free] = 254
    image[occupied] = 0
    stats = {'occupied_cells': int(occupied.sum()), 'free_cells': int(((image == 254)).sum()),
             'unknown_cells': int((image == 205).sum()), 'ground_cells': int(np.isfinite(elevation).sum()),
             'effective_terrain_cell': resolution * scale}
    if not stats['free_cells']:
        raise ValueError('没有可通行地面证据；请检查地面 Z、旋转角、地面范围和输入是否包含地面')
    # ROS cell (0,0) is bottom-left; PGM row 0 is top-left.
    return np.flipud(image), stats


def export_navigation(source, output, options=None, robot_urdf=None, joint_positions=None,
                      base_frame='base_footprint', lidar_frame='mid360_imu',
                      progress=None, cancelled=None):
    options = (options or NavigationOptions()).validate()
    progress = progress or (lambda message: None)
    def check():
        if cancelled and cancelled():
            raise RuntimeError('导航导出已取消；原始地图未修改')
    source, output = Path(source).expanduser().resolve(), Path(output).expanduser().resolve()
    if source.suffix.lower() != '.pcd' or not source.is_file():
        raise ValueError('请选择完整的 PCD 地图文件')
    legacy_manifest = source.parent / 'navigation_export.json'
    if source.name == 'scan.pcd' and legacy_manifest.is_file():
        import json
        if legacy_manifest.stat().st_size > 1024*1024:
            raise ValueError('输入目录的导航导出清单过大，请选择原始项目地图')
        prior = json.loads(legacy_manifest.read_text(encoding='utf-8'))
        if prior.get('schema_version') == 1:
            raise ValueError('这是旧版 main 的 scan.pcd，不能作为 dev_new_urdf 输入；请选择原始 map.pcd 或旧包的 map_frame.pcd 重新导出')
    robot_mount, robot = robot_transform(robot_urdf, base_frame, lidar_frame, joint_positions)
    if output.exists():
        raise ValueError('导出目录已存在，请选择一个新的目录；不会覆盖已有地图')
    original_stat = _stat(source)
    rotation = rpy_matrix(*np.deg2rad([options.roll_deg, options.pitch_deg, options.yaw_deg]))
    progress('检查完整 PCD、坐标范围和地面高度（不使用预览抽稀）')
    total, valid, low, high, sample = _inspect(source, options, rotation, check)
    ground_z = _estimate_ground(sample) if options.ground_z is None else float(options.ground_z)
    to_map = np.eye(4)
    to_map[:3, :3] = rotation
    to_map[:3, 3] = [options.offset_x, options.offset_y, -ground_z]
    # dev_new_urdf::loadGlobalMap does not pre-transform the prior cloud.
    # The mounting pose is reference metadata, independent of the map frame.
    to_file = to_map.copy()
    origin = np.floor((low-options.padding)/options.resolution)*options.resolution
    size = np.floor((high+options.padding-origin)/options.resolution).astype(np.int64)+1
    width, height = map(int, size)
    if width * height > options.maximum_cells:
        raise ValueError(f'二维地图需要 {width}×{height} 个格子，超过上限；请增大分辨率或裁剪范围')
    output.parent.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(output.parent).free < valid * 32 + width*height*4 + 64*1024*1024:
        raise ValueError('剩余空间不足以保存两份完整三维地图及二维地图')
    output.mkdir(exist_ok=False)
    started = time.monotonic()
    report = {'schema_version': 2, 'state': 'exporting', 'created_at': utc_now(),
              'navigation_repository': NAV_REPOSITORY, 'navigation_branch': NAV_BRANCH,
              'navigation_commit': NAV_COMMIT, 'compatibility_profile': NAV_PROFILE,
              'prior_map_loading': 'as_is_map_frame', 'robot_name': 'lc_sentry2027',
              'input': str(source), 'input_stat': list(original_stat), 'output': str(output),
              'options': asdict(options), 'input_points': total, 'output_points': valid,
              'ground_z_after_rotation': ground_z, 'ground_was_estimated': options.ground_z is None,
              'map_frame': 'map', 'map_origin': [*origin.tolist(), 0.], 'width': width, 'height': height,
              'T_map_input': to_map.tolist(), 'T_map_pcd_runtime': np.eye(4).tolist(),
              'T_robot_base_body': robot_mount.tolist(),
              'T_pcd_input': to_file.tolist(), 'robot': robot,
              'rasterizer': 'offline-neighborhood-ground-relative-height-v1',
              'warnings': ['二维图为单层地面投影；导出后检查地面、障碍与未知区域。',
                           'dev_new_urdf 默认持续局部重定位，仍需要合理初始位姿，不是全局位置搜索。',
                           '机器人 URDF/关节位置仅用于 TF 参考，禁止用安装外参再次旋转或平移完整地图。']}
    atomic_json(output / 'navigation_export.json', report)
    artifacts = ['scan.pcd', 'map_frame.pcd', 'map.pgm', 'map.yaml', 'robot.urdf', 'run_navigation.sh',
                 'README.md', 'LCRM_Navigation-LICENSE.txt']
    try:
        check()
        progress(f'按 dev_new_urdf 统一三维/二维 map 坐标；地面 Z = {ground_z:.3f} m')
        written = 0
        with (output/'.map_frame.pcd.part').open('xb') as common, (output/'.scan.pcd.part').open('xb') as compatible:
            common.write(_pcd_header(valid)); compatible.write(_pcd_header(valid))
            for block in iter_pcd_xyzi(source):
                check()
                block = block[np.isfinite(block).all(axis=1)]
                points = block.copy()
                points[:, :3] = points[:, :3] @ to_map[:3, :3].T + to_map[:3, 3]
                points = _crop(points, options.bounds)
                if not np.isfinite(points.astype('<f4')).all():
                    raise ValueError('PCD 坐标超出 float32 范围')
                binary = points.astype('<f4').tobytes()
                common.write(binary)
                compatible.write(binary)
                written += len(points)
        if written != valid or _stat(source) != original_stat:
            raise ValueError('输入点云在导出过程中发生变化；请结束建图或其他写入后重试')
        image, stats = _rasterize(output/'.map_frame.pcd.part', options, origin, width, height, check, progress)
        with (output/'.map.pgm.part').open('xb') as stream:
            stream.write(f'P5\n# map frame, bottom-left origin in map.yaml\n{width} {height}\n255\n'.encode('ascii'))
            stream.write(image.tobytes())
        import yaml
        metadata = {'image': 'map.pgm', 'mode': 'trinary', 'resolution': options.resolution,
                    'origin': [float(origin[0]), float(origin[1]), 0.],
                    # With PGM unknown=205, 1-205/255=0.196078. A 0.25
                    # threshold would silently reload unknown pixels as FREE.
                    'negate': 0, 'occupied_thresh': .65, 'free_thresh': .196}
        (output/'.map.yaml.part').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
        shutil.copyfile(robot['path'], output/'.robot.urdf.part')
        if hashlib.sha256((output/'.robot.urdf.part').read_bytes()).hexdigest() != robot['sha256']:
            raise ValueError('机器人 URDF 在导出过程中发生变化，请重新导出')
        launcher = ('#!/usr/bin/env bash\nset -euo pipefail\n'
                    '# Requires BUILT LCRM_Navigation dev_new_urdf (map PCD loaded as-is).\n'
                    '# First source its install/setup.bash.\n'
                    'bundle="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"\n'
                    'navigation_share="$(ros2 pkg prefix --share pb2025_nav_bringup)"\n'
                    'if [[ ! -f "$navigation_share/config/reality/lc_sentry2027.yaml" ]]; then\n'
                    '  echo "需要先构建并 source LCRM_Navigation 的 dev_new_urdf 分支；当前环境缺少 lc_sentry2027 配置。" >&2\n'
                    '  exit 2\n'
                    'fi\n'
                    'exec ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \\\n'
                    '  robot_name:=lc_sentry2027 slam:=False "map:=$bundle/map.yaml" "prior_pcd_file:=$bundle/scan.pcd" "$@"\n')
        (output/'.run_navigation.sh.part').write_text(launcher, encoding='utf-8')
        (output/'.run_navigation.sh.part').chmod(0o755)
        readme = ('# 机器人导航地图包\n\n'
                  '- `scan.pcd`：直接给 LCRM dev_new_urdf GICP 加载的 map 坐标完整点云。\n'
                  '- `map_frame.pcd`：相同坐标、相同内容的三维查看副本，可与二维图叠加。\n'
                  '- `map.pgm` / `map.yaml`：配套单层二维地图，黑=障碍、白=地面、灰=未知。\n'
                  '- `navigation_export.json`：输入路径、参数、三维变换、机器人关节位置和统计。\n\n'
                  '先在机器人终端 source 已构建的导航工作空间 `install/setup.bash`，再执行：\n\n'
                  '```bash\nbash ./run_navigation.sh\n```\n\n'
                  'dev_new_urdf 默认每 0.5 秒持续局部 GICP 重定位，收敛后继续更新 map→odom。'
                  '仍需合理初值，可在 RViz 设置初始位置；持续匹配不能替代全局位置搜索。\n\n'
                  '手持地图的原点不需要等于机器人出生点。二维地图与 map_frame.pcd 共用 map 坐标；'
                  'scan.pcd、map_frame.pcd 和二维图直接共用同一 map 坐标。'
                  'robot.urdf 仅用于机器人 TF 参考，安装角与关节角不参与整张地图坐标变换。\n\n'
                  'schema_version=1 的旧导出针对 main 分支，不能直接用在 dev_new_urdf。'
                  '请从原始 map.pcd 或旧包的 map_frame.pcd 重新导出，勿使用旧 scan.pcd 作为输入。\n\n'
                  '自动地面估计只适用于单层近水平地面。请检查净空高度、低障碍、台阶和未知区域。'
                  '通道、禁行区和既有导航目标坐标需要按新地图重新标注。\n\n'
                  f'参考导航仓库：{NAV_REPOSITORY}/tree/{NAV_BRANCH}，检查提交 {NAV_COMMIT}\n\n'
                  '附带 TF 快照来源为该分支 lc_sentry2027.urdf 的实体与别名关节链（Apache-2.0），'
                  '许可证见 LCRM_Navigation-LICENSE.txt。\n')
        (output/'.README.md.part').write_text(readme, encoding='utf-8')
        shutil.copyfile(default_robot_urdf().parent/'LCRM_Navigation-LICENSE.txt', output/'.LCRM_Navigation-LICENSE.txt.part')
        check()
        for name in artifacts:
            (output/('.'+name+'.part')).replace(output/name)
        report.update(state='completed', statistics=stats, elapsed_seconds=time.monotonic()-started,
                      artifacts={name: str(output/name) for name in artifacts})
        progress(f'导航地图已导出：{width}×{height}，三维点数 {valid}')
    except Exception as error:
        report.update(state='failed', error=str(error))
        for part in output.glob('.*.part'):
            part.unlink(missing_ok=True)
        raise
    finally:
        atomic_json(output/'navigation_export.json', report)
    return report


def main(argv=None):
    import argparse
    import json
    parser = argparse.ArgumentParser(description='从完整 PCD 导出 LCRM GICP 地图及配套 Nav2 二维地图，不修改原始数据')
    parser.add_argument('--pcd', required=True, help='项目 map.pcd 或外部优化/清理后的完整 PCD')
    parser.add_argument('--output', required=True, help='尚不存在的新目录')
    parser.add_argument('--robot-urdf', help='机器人 TF 参考（不变换整张地图），默认 lc_sentry2027 快照')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--lidar-frame', default='mid360_imu')
    parser.add_argument('--joint', action='append', default=[], metavar='NAME=VALUE', help='关节位置，角度为弧度，可重复')
    parser.add_argument('--bounds', nargs=4, type=float, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'), help='最终 map 坐标中的 XY 裁剪范围，同时裁剪三维和二维输出')
    defaults = asdict(NavigationOptions())
    for name, default in defaults.items():
        if name == 'bounds':
            continue
        parser.add_argument('--'+name.replace('_', '-'), type=int if isinstance(default, int) else float,
                            default=default, help='默认 '+str(default)+('（自动估计）' if name == 'ground_z' else ''))
    args = parser.parse_args(argv)
    try:
        joints = {}
        for item in args.joint:
            name, value = item.split('=', 1)
            if name in joints:
                raise ValueError('重复的关节名：'+name)
            joints[name] = float(value)
        options = NavigationOptions(**{name: getattr(args, name) for name in defaults})
        result = export_navigation(args.pcd, args.output, options, args.robot_urdf, joints,
                                   args.base_frame, args.lidar_frame, progress=lambda value: print(value, flush=True))
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
        return 0
    except (ValueError, OSError, RuntimeError, ET.ParseError) as error:
        print('导航导出失败：'+str(error), file=__import__('sys').stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
