"""Bounded, single-layer terrain extraction for an offline navigation map.

Normals alone cannot distinguish a ceiling or table from the floor. Start at a
floor datum/pick, and only admit locally planar surfaces connected to it. XY
sampling balances repeated scans; all source points are still used for the
subsequent obstacle/free-space test and remain in the exported 3D cloud.
"""
from collections import deque
import math

import numpy as np

from .pcd import iter_pcd_xyzi


def surface_samples(path, options, origin, width, height, check):
    """One actual lowest return per map pixel, without a global ground Z band.

    Store XY offsets to avoid float32 precision loss on large map coordinates.
    The three float32 maps cost at most 144 MB at the 12-million-pixel limit.
    Isolated low returns are handled by the following quantile/plane checks.
    """
    z = np.full((height, width), np.inf, dtype=np.float32)
    dx, dy = np.zeros_like(z), np.zeros_like(z)
    flat_z, flat_x, flat_y = z.ravel(), dx.ravel(), dy.ravel()
    for points in iter_pcd_xyzi(path):
        check()
        if options.ceiling_z is not None:
            points = points[points[:, 2] <= options.ceiling_z]
        if not len(points):
            continue
        xy = np.floor((points[:, :2]-origin)/options.resolution).astype(np.int64)
        xy[:, 0] = np.clip(xy[:, 0], 0, width-1)
        xy[:, 1] = np.clip(xy[:, 1], 0, height-1)
        ids = xy[:, 1]*width + xy[:, 0]
        order = np.lexsort((points[:, 2], ids))
        ordered = ids[order]
        first = np.r_[True, ordered[1:] != ordered[:-1]]
        selected, ids = order[first], ordered[first]
        lower = points[selected, 2] < flat_z[ids]
        selected, ids = selected[lower], ids[lower]
        flat_z[ids] = points[selected, 2]
        offsets = points[selected, :2] - (origin + (xy[selected]+.5)*options.resolution)
        flat_x[ids], flat_y[ids] = offsets.T
    return z, dx, dy


def _anchors(samples, options, scale, check):
    """Lower quantile per terrain cell, retaining the selected return's XY."""
    z, dx, dy = samples
    height, width = z.shape
    rows, cols = math.ceil(height/scale), math.ceil(width/scale)
    anchor = np.full((rows, cols, 3), np.nan, dtype=np.float32)
    counts = np.zeros((rows, cols), dtype=np.uint32)
    # Bound temporary matrices even for terrain_cell=1 m, resolution=1 cm.
    batch = max(1, min(16384, 1_000_000 // (scale*scale)))
    local_y, local_x = np.indices((scale, scale))
    for start in range(0, rows*cols, batch):
        check()
        ids = np.arange(start, min(rows*cols, start+batch))
        fy = ids[:, None]//cols*scale+local_y.ravel()
        fx = ids[:, None] % cols*scale+local_x.ravel()
        inside = (fy < height) & (fx < width)
        fy, fx = np.clip(fy, 0, height-1), np.clip(fx, 0, width-1)
        def cells(values, fill):
            return np.where(inside, values[fy, fx], fill)
        values = cells(z, np.inf)
        count = np.isfinite(values).sum(axis=1)
        indices = np.floor(options.ground_quantile * np.maximum(count-1, 0)).astype(int)
        order = np.argsort(values, axis=1)
        selected = order[np.arange(len(values)), indices]
        height_z = values[np.arange(len(values)), selected]
        valid = count > 0
        result = anchor.reshape(-1, 3)[ids].copy()
        result[valid, 2] = height_z[valid]
        for axis, offsets in enumerate([dx, dy]):
            local = selected % scale if axis == 0 else selected // scale
            result[valid, axis] = ((local[valid]+.5)*options.resolution-scale*options.resolution/2
                                   + cells(offsets, 0.)[np.arange(len(values))[valid], selected[valid]])
        anchor.reshape(-1, 3)[ids] = result
        counts.ravel()[ids] = count
    return anchor, counts


def _planes(anchor, counts, options, step, check):
    """PCA normals from 3x3 quantile anchors; evaluate planes at each cell centre.

    Fit in local coordinates for numerical stability. Reject line-like support,
    inconsistent own-cell anchors, and non-planar residuals. A second fit removes
    isolated outliers; surface reachability is a separate requirement below.
    """
    rows, cols = counts.shape
    result = np.full((rows*cols, 4), np.nan, dtype=np.float32)  # z, dz/dx, dz/dy, slope degrees
    support = np.zeros(rows*cols, dtype=np.uint32)
    offsets = [(y, x) for y in [-1, 0, 1] for x in [-1, 0, 1]]
    gate_slope = math.tan(math.radians(min(75., options.max_slope_deg+15.)))
    for start in range(0, rows*cols, 16384):
        check()
        ids = np.arange(start, min(rows*cols, start+16384))
        y, x = ids//cols, ids % cols
        points = np.zeros((len(ids), 9, 3), dtype=np.float64)
        available = np.zeros((len(ids), 9), dtype=bool)
        weights = np.zeros((len(ids), 9), dtype=np.uint32)
        own = anchor[y, x].astype(float)
        for k, (oy, ox) in enumerate(offsets):
            ny, nx = np.clip(y+oy, 0, rows-1), np.clip(x+ox, 0, cols-1)
            points[:, k] = anchor[ny, nx]
            points[:, k, :2] += [ox*step, oy*step]
            distance = np.linalg.norm(points[:, k, :2]-own[:, :2], axis=1)
            available[:, k] = ((y+oy >= 0) & (y+oy < rows) & (x+ox >= 0) & (x+ox < cols)
                                & np.isfinite(points[:, k, 2]) & np.isfinite(own[:, 2])
                                & (np.abs(points[:, k, 2]-own[:, 2]) <=
                                   gate_slope*distance+options.max_step_height+options.ground_tolerance))
            weights[:, k] = counts[ny, nx]
        points = np.nan_to_num(points)
        for iteration in range(2):
            number = available.sum(axis=1)
            mean = (points*available[..., None]).sum(axis=1)/np.maximum(number[:, None], 1)
            centred = (points-mean[:, None])*available[..., None]
            covariance = np.einsum('nki,nkj->nij', centred, centred)/np.maximum(number[:, None, None], 1)
            eigenvalues, eigenvectors = np.linalg.eigh(covariance)
            normal = eigenvectors[:, :, 0]
            normal *= np.where(normal[:, 2:3] < 0, -1., 1.)
            nz = np.maximum(normal[:, 2], .01)
            residual = np.abs(np.einsum('nki,ni->nk', points-mean[:, None], normal))/nz[:, None]
            if iteration == 0:
                # Do not turn a mixed wall/ceiling patch into a plane by keeping
                # only an arbitrary triplet. At least 70% must agree.
                inliers = available & (residual <= options.ground_tolerance)
                available = np.where((inliers.sum(axis=1) >= .7*number)[:, None], inliers, available)
        spread = np.linalg.eigvalsh(covariance[:, :2, :2])[:, 0]
        own_residual = np.abs(np.einsum('ni,ni->n', own-mean, normal))/nz
        rms = np.sqrt((residual**2*available).sum(axis=1)/np.maximum(number, 1))
        evidence = (weights*available).sum(axis=1)
        good = ((number >= 3) & (spread >= (.05*step)**2) & (normal[:, 2] > .01)
                & (own_residual <= options.ground_tolerance) & (rms <= options.ground_tolerance)
                & (evidence >= options.minimum_ground_points))
        slope = np.degrees(np.arccos(np.clip(normal[:, 2], 0., 1.)))
        a, b = -normal[:, 0]/nz, -normal[:, 1]/nz
        centre_z = mean[:, 2]-a*mean[:, 0]-b*mean[:, 1]
        result[ids[good]] = np.column_stack([centre_z, a, b, slope])[good]
        support[ids] = evidence
    return result.reshape(rows, cols, 4), support.reshape(rows, cols)


def _step_edges(samples, planes, options, scale, check):
    """Actual adjacent returns distinguish an abrupt step from a smooth ramp.

    Subtract the tangent-plane rise before applying max_step_height. Using only
    coarse-cell height differences would block a valid 30-degree ramp at 0.2 m.
    Fine evidence also vetoes coarse joins across a step smoothed by a PCA fit.
    """
    z, dx, dy = samples
    height, width = z.shape
    rows, cols = planes.shape[:2]
    blocked = np.zeros(z.shape, dtype=bool)
    breaks = np.zeros((rows, cols), dtype=np.uint32)
    veto = [np.zeros((rows, max(0, cols-1)), bool), np.zeros((max(0, rows-1), cols), bool)]
    gradients = np.nan_to_num(planes[:, :, 1:3])
    batch = max(1, min(256, 400_000//width))
    for axis in [1, 0]:
        bad_count = np.zeros(veto[1-axis].shape, dtype=np.uint32)
        pair_count = np.zeros_like(bad_count)
        columns = np.arange(width-(axis == 1))
        for row in range(0, height-(axis == 0), batch):
            check()
            stop = min(height-(axis == 0), row+batch)
            yy = np.arange(row, stop)[:, None]
            xx = columns[None, :]
            ya, yb = yy, yy+(axis == 0)
            xa, xb = xx, xx+(axis == 1)
            za, zb = z[ya, xa], z[yb, xb]
            known = np.isfinite(za) & np.isfinite(zb)
            ga = gradients[ya//scale, xa//scale]
            gb = gradients[yb//scale, xb//scale]
            gx, gy = ((ga+gb)*.5).transpose(2, 0, 1)
            predicted = (gx*(dx[yb, xb]-dx[ya, xa]+options.resolution*(axis == 1))
                         + gy*(dy[yb, xb]-dy[ya, xa]+options.resolution*(axis == 0)))
            difference = np.zeros_like(za)
            np.subtract(zb, za, out=difference, where=known)
            bad = known & (np.abs(difference-predicted) > options.max_step_height+1e-6)
            blocked[ya, xa] |= bad
            blocked[yb, xb] |= bad
            by, bx = np.nonzero(bad)
            np.add.at(breaks, ((by+row)//scale, bx//scale), 1)
            np.add.at(breaks, ((by+row+(axis == 0))//scale, (bx+(axis == 1))//scale), 1)
            # Only pairs crossing a coarse boundary can veto a coarse join.
            boundary = ((xx+1) % scale == 0) if axis == 1 else ((yy+1) % scale == 0)
            iy, ix = np.nonzero(known & boundary)
            cy, cx = (iy+row)//scale, ix//scale
            np.add.at(pair_count, (cy, cx), 1)
            np.add.at(bad_count, (cy, cx), bad[iy, ix].astype(np.uint32))
        veto[1-axis] = (bad_count > 0) & (2*bad_count >= pair_count)
    # A real jump inside a coarse cell must not become a bridge between two
    # fitted planes. Fine evidence prevents a small tabletop appearing ramped.
    return blocked, veto, breaks >= 2


def ground_model(path, options, origin, width, height, check, progress):
    scale = max(1, math.ceil(options.terrain_cell/options.resolution))
    step = scale*options.resolution
    if math.ceil(width/scale)*math.ceil(height/scale) > 1_000_000:
        raise ValueError('地形单元超过 100 万；请增大地形单元尺寸或裁剪地图')
    progress('提取二维低层采样与局部分位数（不限制坡道累计高差）')
    samples = surface_samples(path, options, origin, width, height, check)
    anchor, counts = _anchors(samples, options, scale, check)
    progress('拟合局部地面法向、坡度和真实台阶边界')
    planes, support = _planes(anchor, counts, options, step, check)
    blocked, veto, rough = _step_edges(samples, planes, options, scale, check)
    del samples
    planar = np.isfinite(planes[:, :, 0])
    walkable = planar & ~rough & (planes[:, :, 3] <= options.max_slope_deg+1e-4)
    # Two local planes must meet at their common boundary. Their centre heights
    # may differ by much more than max_step_height on a continuous ramp.
    right = (walkable[:, :-1] & walkable[:, 1:] & ~veto[0]
             & (np.abs(planes[:, :-1, 0]+planes[:, :-1, 1]*step/2
                       -planes[:, 1:, 0]+planes[:, 1:, 1]*step/2) <= options.max_step_height))
    down = (walkable[:-1] & walkable[1:] & ~veto[1]
            & (np.abs(planes[:-1, :, 0]+planes[:-1, :, 2]*step/2
                      -planes[1:, :, 0]+planes[1:, :, 2]*step/2) <= options.max_step_height))
    # A pick makes the component unambiguous. CLI users specifying only Z get
    # the closest supported datum, with denser support breaking height ties.
    candidates = walkable & (np.abs(anchor[:, :, 2]) <= options.ground_band)
    yy, xx = np.indices(counts.shape)
    if options.ground_seed_x is not None:
        centre_x = origin[0]+(xx+.5)*step
        centre_y = origin[1]+(yy+.5)*step
        distance = np.hypot(centre_x-options.ground_seed_x, centre_y-options.ground_seed_y)
        at_pick = (planes[:, :, 0]+planes[:, :, 1]*(options.ground_seed_x-centre_x)
                   +planes[:, :, 2]*(options.ground_seed_y-centre_y))
        candidates = walkable & (distance <= 1.5*step) & (np.abs(at_pick) <= options.ground_band)
        rank = distance
    else:
        rank = np.abs(anchor[:, :, 2])
    choices = np.flatnonzero(candidates)
    if not len(choices):
        raise ValueError(f'没有可通行地面起点；请检查拾取位置、地面 Z、{options.max_slope_deg:g}° 坡度限制或天花板上限')
    best = np.lexsort((-support.ravel()[choices].astype(float), rank.ravel()[choices]))[0]
    seed = int(choices[best])
    accepted = np.zeros(counts.size, dtype=bool)
    accepted[seed] = True
    queue = deque([seed])
    rows, cols = counts.shape
    visited = 0
    progress('从地面起点沿连续坡面扩展，隔离桌面与天花板')
    while queue:
        index = queue.popleft()
        y, x = divmod(index, cols)
        for neighbor, join in [(index-1, x > 0 and right[y, x-1]),
                               (index+1, x+1 < cols and right[y, x]),
                               (index-cols, y > 0 and down[y-1, x]),
                               (index+cols, y+1 < rows and down[y, x])]:
            if join and not accepted[neighbor]:
                accepted[neighbor] = True
                queue.append(neighbor)
        visited += 1
        if visited % 4096 == 0:
            check()
    accepted = accepted.reshape(counts.shape)
    if options.ceiling_z is not None:
        # A global crop must never hide an overhang within robot clearance on
        # the high part of a ramp. Include cell corners, not only its centre.
        top = planes[:, :, 0]+step/2*(np.abs(planes[:, :, 1])+np.abs(planes[:, :, 2]))
        required_ceiling = float(top[accepted].max())+options.max_obstacle_height
        if options.ceiling_z+1e-6 < required_ceiling:
            raise ValueError(f'天花板 Z 上限未留足最高坡面净空；至少需 {required_ceiling:.3f} m，'
                             '请提高上限或关闭二维天花板过滤')
    # Borrow a neighbouring accepted plane for obstacle heights, but this never
    # supplies free evidence outside the accepted ground component.
    reference = planes.copy()
    reference[~accepted] = np.nan
    for oy, ox in [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)]:
        sy, sx = slice(max(0, oy), rows+min(0, oy)), slice(max(0, ox), cols+min(0, ox))
        ty, tx = slice(max(0, -oy), rows+min(0, -oy)), slice(max(0, -ox), cols+min(0, -ox))
        use = ~np.isfinite(reference[ty, tx, 0]) & accepted[sy, sx]
        borrowed = planes[sy, sx].copy()
        borrowed[:, :, 0] -= step*(ox*borrowed[:, :, 1]+oy*borrowed[:, :, 2])
        reference[ty, tx][use] = borrowed[use]
    steep = planar & (planes[:, :, 3] > options.max_slope_deg+1e-4)
    blocked |= np.repeat(np.repeat(steep, scale, axis=0), scale, axis=1)[:height, :width]
    stats = {'ground_cells': int(accepted.sum()), 'effective_terrain_cell': step,
             'ground_height_min': float(np.min(planes[:, :, 0][accepted])),
             'ground_height_max': float(np.max(planes[:, :, 0][accepted])),
             'steep_terrain_cells': int(steep.sum()),
             'step_terrain_cells': int(rough.sum()),
             'disconnected_terrain_cells': int((walkable & ~accepted).sum()),
             'ground_seed_map': [float(origin[0]+(seed % cols+.5)*step),
                                 float(origin[1]+(seed//cols+.5)*step), float(planes[seed//cols, seed % cols, 0])],
             'max_slope_deg': options.max_slope_deg, 'ceiling_z_2d': options.ceiling_z}
    return reference, accepted, blocked, scale, stats
