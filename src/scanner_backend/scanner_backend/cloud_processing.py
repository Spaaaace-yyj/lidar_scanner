"""Offline XYZI cleaning and a single rigid, picked-plane levelling transform.

Voxel centroids use every finite source point, not the viewer's point budget.
Neighbour operations are bounded by an explicit voxel limit and query batches.
The source, bags and trajectory are never rewritten. Local planar smoothing is
small geometry denoising; it does not solve SLAM drift or doubled walls.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from pathlib import Path
import shutil
import time

import numpy as np

from .pcd import _header, iter_pcd_xyzi
from .storage import atomic_json, utc_now


class ProcessingCancelled(RuntimeError):
    pass


@dataclass(frozen=True)
class ProcessingOptions:
    voxel_size: float = .02
    remove_outliers: bool = True
    mean_k: int = 20
    std_ratio: float = 2.
    planar_smoothing: bool = True
    smooth_neighbors: int = 48
    smooth_radius: float = .18
    smooth_strength: float = .5
    smooth_max_move: float = .02
    level_ground: bool = True
    seed: tuple | None = None  # picked XYZ in the INPUT PCD coordinates
    ground_radius: float = 2.
    plane_distance: float = .03
    max_ground_tilt: float = 45.
    maximum_voxels: int = 3_000_000

    def validate(self):
        values = asdict(self)
        for name in ['remove_outliers', 'planar_smoothing', 'level_ground']:
            if not isinstance(values[name], bool):
                raise ValueError(name+' 必须为布尔值')
        for name in ['mean_k', 'smooth_neighbors', 'maximum_voxels']:
            value = values[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or int(value) != value:
                raise ValueError(name+' 必须为有限整数')
        numeric = [v for k, v in values.items() if k != 'seed']
        if not np.isfinite(numeric).all() or not (
                .005 <= self.voxel_size <= .5 and 4 <= self.mean_k <= 128
                and .5 <= self.std_ratio <= 10. and 8 <= self.smooth_neighbors <= 128
                and .03 <= self.smooth_radius <= 1. and 0. < self.smooth_strength <= 1.
                and .001 <= self.smooth_max_move <= .05
                and .3 <= self.ground_radius <= 20. and .003 <= self.plane_distance <= .15
                and 1. <= self.max_ground_tilt <= 60. and 100 <= self.maximum_voxels <= 5_000_000):
            raise ValueError('体素、离群过滤、表面平滑或地面拟合参数超出范围')
        if self.seed is not None and (len(self.seed) != 3 or not np.isfinite(self.seed).all()):
            raise ValueError('地面起点必须为输入点云的有限 XYZ')
        if self.level_ground and self.seed is None:
            raise ValueError('请先在原点云的平整地面上 Ctrl＋左键拾取一点，或关闭地面校正')
        return self


_KEY = np.dtype([('x', '<i4'), ('y', '<i4'), ('z', '<i4')])


def _merge(left, right, limit):
    keys = np.concatenate([left[0], right[0]])
    order = np.argsort(keys, kind='stable')
    keys = keys[order]
    starts = np.r_[0, np.flatnonzero(keys[1:] != keys[:-1])+1]
    if len(starts) > limit:
        raise ValueError(f'体素化后超过 {limit} 点；请增大体素尺寸或分区处理，不会使用预览抽稀代替')
    counts = np.add.reduceat(np.concatenate([left[1], right[1]])[order], starts)
    sums = np.add.reduceat(np.concatenate([left[2], right[2]])[order], starts, axis=0)
    return keys[starts], counts, sums


def _voxel_centroids(path, options, check, progress):
    levels, total, finite = [], 0, 0
    with path.open('rb') as stream:
        declared = _header(stream)[4]
    for block in iter_pcd_xyzi(path):
        check()
        total += len(block)
        block = block[np.isfinite(block).all(axis=1)]
        finite += len(block)
        if not len(block):
            continue
        if (np.abs(block[:, :3]) > 1_000_000).any():
            raise ValueError('点云坐标超过 1000 km；请检查坐标单位是否为米')
        indices = np.floor(block[:, :3]/options.voxel_size).astype('<i4')
        keys, inverse = np.unique(np.ascontiguousarray(indices).view(_KEY).ravel(), return_inverse=True)
        counts = np.bincount(inverse).astype(np.uint64)
        sums = np.column_stack([np.bincount(inverse, weights=block[:, k]) for k in range(4)])
        run = keys, counts, sums
        level = 0
        # Balanced merges avoid repeatedly re-sorting the complete accumulated
        # cloud for every source block. Counts preserve correct weighted means.
        while level < len(levels) and levels[level] is not None:
            check()
            run = _merge(levels[level], run, options.maximum_voxels)
            levels[level] = None
            level += 1
        if level == len(levels):
            levels.append(None)
        levels[level] = run
        if sum(len(r[0]) for r in levels if r is not None) > 2*options.maximum_voxels:
            combined = None
            for run in levels:
                if run is not None:
                    check()
                    combined = run if combined is None else _merge(combined, run, options.maximum_voxels)
            levels = [combined]
        progress(f'体素平均：已读取 {total}/{declared} 个原始点')
    combined = None
    for run in levels:
        if run is not None:
            check()
            combined = run if combined is None else _merge(combined, run, options.maximum_voxels)
    if combined is None or finite < 10:
        raise ValueError('有效点不足，无法处理点云')
    if len(combined[0]) > options.maximum_voxels:
        raise ValueError('体素化后点数超过上限，请增大体素尺寸')
    points = combined[2]/combined[1][:, None]
    return points, {'input_points': total, 'finite_points': finite,
                    'invalid_points_removed': total-finite, 'voxel_points': len(points)}


def _tree(points):
    try:
        from scipy.spatial import cKDTree
    except ImportError as error:
        raise RuntimeError('离线滤波需要系统 Python 的 SciPy，请运行 ./scripts/install_dependencies.sh') from error
    return cKDTree(np.ascontiguousarray(points[:, :3]))


def _outliers(points, options, check, progress):
    if len(points) < 5:
        raise ValueError('体素平均后点数太少，请减小体素尺寸')
    tree = _tree(points)
    k = int(min(options.mean_k, len(points)-1))
    distances = np.empty(len(points), dtype=float)
    for start in range(0, len(points), 8192):
        check()
        stop = min(len(points), start+8192)
        distance, _ = tree.query(points[start:stop, :3], k=k+1, workers=2)
        distances[start:stop] = distance[:, 1:].mean(axis=1)
    threshold = float(distances.mean()+options.std_ratio*distances.std())
    keep = distances <= threshold
    progress(f'离群过滤：移除 {int((~keep).sum())} 点，保留 {int(keep.sum())} 点')
    return points[keep], {'outlier_points_removed': int((~keep).sum()), 'sor_distance_threshold': threshold}


def _smooth(points, options, check, progress):
    tree = _tree(points)
    result = points.copy()
    moved, maximum, total_move = 0, 0., 0.
    k = int(min(options.smooth_neighbors, len(points)))
    for start in range(0, len(points), 4096):
        check()
        stop = min(len(points), start+4096)
        distance, indices = tree.query(points[start:stop, :3], k=k,
                                       distance_upper_bound=options.smooth_radius, workers=2)
        valid = np.isfinite(distance)
        neighbours = points[np.minimum(indices, len(points)-1), :3]
        weights = np.where(valid, np.exp(-np.minimum(distance/options.smooth_radius, 100.)**2*4.), 0.)
        weight = np.maximum(weights.sum(axis=1), 1.)
        mean = (neighbours*weights[..., None]).sum(axis=1)/weight[:, None]
        centred = neighbours-mean[:, None]
        covariance = np.einsum('nki,nkj,nk->nij', centred, centred, weights)/weight[:, None, None]
        values, vectors = np.linalg.eigh(covariance)
        # Volumetric corners and line-like thin structures are left alone.
        planar = ((valid.sum(axis=1) >= 8) & (values[:, 1] > 1e-8)
                  & (values[:, 0] <= .04*np.maximum(values.sum(axis=1), 1e-12))
                  & (values[:, 1] >= .15*values[:, 2]))
        normal = vectors[:, :, 0]
        signed = np.einsum('ni,ni->n', points[start:stop, :3]-mean, normal)
        move = np.clip(-options.smooth_strength*signed, -options.smooth_max_move, options.smooth_max_move)
        move[~planar] = 0.
        result[start:stop, :3] += move[:, None]*normal
        absolute = np.abs(move)
        moved += int((absolute > 1e-8).sum())
        maximum = max(maximum, float(absolute.max()))
        total_move += float(absolute.sum())
        if start % (4096*16) == 0:
            progress(f'局部平面收薄：{stop}/{len(points)} 点；边角和细杆保持原位置')
    return result, {'smoothed_points': moved, 'maximum_surface_move': maximum,
                    'mean_surface_move': total_move/len(points)}


def _fit_ground(points, options, check):
    seed = np.asarray(options.seed, dtype=float)
    local = points[np.linalg.norm(points[:, :3]-seed, axis=1) <= options.ground_radius, :3]
    if len(local) < 30:
        raise ValueError('拾取点附近地面样本少于 30；请扩大拟合半径或选择地面更密集的位置')
    random = np.random.default_rng(19)
    sample = local if len(local) <= 80000 else local[random.choice(len(local), 80000, replace=False)]
    cosine, best, best_count = math.cos(math.radians(options.max_ground_tilt)), None, 0
    seed_tolerance = max(.08, 3*options.plane_distance)
    for iteration in range(256):
        if iteration % 16 == 0:
            check()
        a, b, c = sample[random.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-10 or abs(normal[2])/length < cosine:
            continue
        normal /= length
        offset = -normal@a
        if abs(normal@seed+offset) > seed_tolerance:
            continue
        count = int((np.abs(sample@normal+offset) <= options.plane_distance).sum())
        if count > best_count:
            best, best_count = (normal, offset), count
    if best is None or best_count < max(30, .1*len(sample)):
        raise ValueError('拾取点附近未找到有足够支撑的地面平面；请避开台阶、墙边和坡道转折处')
    normal, offset = best
    for _ in range(4):
        check()
        inliers = local[np.abs(local@normal+offset) <= options.plane_distance]
        if len(inliers) < 30:
            raise ValueError('地面拟合支撑不足，请重新拾取平整地面')
        signed = inliers@normal+offset
        sigma = max(.001, 1.4826*float(np.median(np.abs(signed-np.median(signed)))))
        cutoff = min(options.plane_distance, 4.685*sigma)
        weights = np.maximum(0., 1.-(signed/cutoff)**2)**2
        if (weights > 0).sum() < 30:
            raise ValueError('稳健地面拟合支撑不足，请选择更平整或更密集的区域')
        centre = np.sum(inliers*weights[:, None], axis=0)/weights.sum()
        centred = inliers-centre
        covariance = (centred*weights[:, None]).T@centred/weights.sum()
        values, vectors = np.linalg.eigh(covariance)
        normal = vectors[:, 0]
        if normal[2] < 0:
            normal = -normal
        offset = -normal@centre
    residual = local@normal+offset
    inliers = local[np.abs(residual) <= options.plane_distance]
    if (normal[2] < cosine or abs(normal@seed+offset) > seed_tolerance
            or values[1] < .01 or len(inliers) < max(30, .1*len(local))):
        raise ValueError('拟合平面面积、倾角或拾取点距离不满足地面约束，请重新选择地面区域')
    cross = np.cross(normal, [0., 0., 1.])
    x, y, z = cross
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    rotation = np.eye(3)+skew+skew@skew/(1.+normal[2])
    transform = np.eye(4)
    transform[:3, :3], transform[2, 3] = rotation, offset
    return transform, inliers, {'normal_input': normal.tolist(), 'offset_input': float(offset),
                'tilt_deg': float(np.degrees(np.arccos(np.clip(normal[2], -1., 1.)))),
                'region_points': len(local), 'inlier_points': len(inliers),
                'rms_distance': float(np.sqrt(np.mean((inliers@normal+offset)**2))),
                'seed_plane_distance': float(abs(normal@seed+offset)),
                'equation': 'normal_input dot p_input + offset_input = 0'}


def _write_pcd(path, points, transform, check):
    header = ('# Lidar Scanner offline processing\nVERSION 0.7\nFIELDS x y z intensity\n'
              'SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n')
    with path.open('xb') as stream:
        stream.write(header.encode('ascii'))
        for start in range(0, len(points), 131072):
            check()
            part = points[start:start+131072].copy()
            part[:, :3] = part[:, :3]@transform[:3, :3].T+transform[:3, 3]
            if not np.isfinite(part.astype('<f4')).all():
                raise ValueError('处理结果超出 float32 有效范围')
            stream.write(part.astype('<f4').tobytes())


def process_cloud(source, output, options=None, progress=None, cancelled=None):
    options = (options or ProcessingOptions()).validate()
    progress = progress or (lambda message: None)
    def check():
        if cancelled and cancelled():
            raise ProcessingCancelled('点云处理已取消；原始数据未修改')
    source, output = Path(source).expanduser().resolve(), Path(output).expanduser().resolve()
    if not source.is_file() or source.suffix.lower() != '.pcd':
        raise ValueError('请选择完整 PCD 文件')
    if output.exists():
        raise ValueError('输出目录已存在，请选择新目录；不会覆盖原始点云或已有结果')
    source_stat = source.stat()
    original = [source_stat.st_size, source_stat.st_mtime_ns, source_stat.st_ino]
    output.parent.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(output.parent).free < options.maximum_voxels*32+64*1024*1024:
        raise ValueError('剩余磁盘空间不足以保存处理结果')
    output.mkdir(exist_ok=False)
    started = time.monotonic()
    report = {'schema_version': 1, 'state': 'processing', 'created_at': utc_now(),
              'input': str(source), 'output': str(output), 'input_stat': original, 'options': asdict(options),
              'warnings': ['体素和表面平滑会改变局部几何；不是回环或位姿优化，不能保证消除重影。',
                           '处理矩阵只描述刚体坐标变换，不逆转点的平均、删除或表面平滑。',
                           '原录包、轨迹和回放保留输入坐标；新 PCD 不与未变换的原轨迹叠加。']}
    atomic_json(output/'processing.json', report)
    try:
        check()
        points, statistics = _voxel_centroids(source, options, check, progress)
        if options.remove_outliers:
            progress('构建邻域索引，执行统计离群点过滤')
            points, stats = _outliers(points, options, check, progress)
            statistics.update(stats)
        else:
            statistics['outlier_points_removed'] = 0
        if len(points) < 10:
            raise ValueError('过滤后有效点少于 10，请放宽过滤参数')
        if options.planar_smoothing:
            progress('构建局部平面，温和减小表面厚度')
            points, stats = _smooth(points, options, check, progress)
            statistics.update(stats)
        transform, ground, plane = np.eye(4), None, None
        if options.level_ground:
            progress('拟合拾取地面附近的平面，计算整图刚体校正')
            transform, ground, plane = _fit_ground(points, options, check)
        progress('写入新的完整处理结果与坐标变换记录')
        _write_pcd(output/'.processed.pcd.part', points, transform, check)
        artifacts = ['processed.pcd']
        if ground is not None:
            patch = np.column_stack([ground, np.ones(len(ground))])
            _write_pcd(output/'.ground_patch.pcd.part', patch, transform, check)
            artifacts.append('ground_patch.pcd')
        current = source.stat()
        if [current.st_size, current.st_mtime_ns, current.st_ino] != original:
            raise ValueError('原点云在处理过程中发生变化，请结束其他写入后重试')
        check()
        for name in artifacts:
            (output/('.'+name+'.part')).replace(output/name)
        statistics['output_points'] = len(points)
        report.update(state='completed', statistics=statistics, ground_plane=plane,
                      T_processed_input=transform.tolist(), T_input_processed=np.linalg.inv(transform).tolist(),
                      elapsed_seconds=time.monotonic()-started, pcd=str(output/'processed.pcd'),
                      artifacts={name: str(output/name) for name in artifacts})
        progress(f'点云处理完成：{statistics["input_points"]} → {len(points)} 点')
    except Exception as error:
        report.update(state='cancelled' if isinstance(error, ProcessingCancelled) else 'failed', error=str(error))
        for part in output.glob('.*.part'):
            part.unlink(missing_ok=True)
        raise
    finally:
        atomic_json(output/'processing.json', report)
    return report


def main(argv=None):
    import argparse
    import json
    parser = argparse.ArgumentParser(description='完整 PCD 体素平均、去噪、温和表面收薄和拾取地面校正，不修改原图')
    parser.add_argument('--pcd', required=True)
    parser.add_argument('--output', required=True, help='尚不存在的新目录')
    parser.add_argument('--seed', type=float, nargs=3, metavar=('X', 'Y', 'Z'), help='输入 PCD 中拾取的真实平整地面点')
    defaults = asdict(ProcessingOptions())
    for name, default in defaults.items():
        if name == 'seed':
            continue
        parser.add_argument('--'+name.replace('_', '-'), default=default,
                            **({'action': argparse.BooleanOptionalAction} if isinstance(default, bool)
                               else {'type': int if isinstance(default, int) else float}))
    args = parser.parse_args(argv)
    try:
        result = process_cloud(args.pcd, args.output, ProcessingOptions(**{name: getattr(args, name) for name in defaults}),
                               progress=lambda value: print(value, flush=True))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except (ValueError, OSError, RuntimeError) as error:
        print('点云处理失败：'+str(error), file=__import__('sys').stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
