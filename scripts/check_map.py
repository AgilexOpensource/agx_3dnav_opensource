#!/usr/bin/env python3
"""二维栅格地图与三维先验点云的几何一致性检查。

重建场地后，导航用 map.yaml（Nav2 规划），重定位用 map.pcd（全局
重定位找位置坐标）。两者必须来自同一次建图，否则机器人会"在旧图里定位、在新图里规划"，
表现为定位看起来正常但路径总是绕着不存在的墙走。

本脚本不需要 ROS，只读文件，可在建图保存后立刻运行：

    python3 scripts/check_map.py \
        --map ~/.ros/agx_3dnav_bringup/maps/map.yaml \
        --pcd ~/.ros/agx_3dnav_bringup/maps/map.pcd

退出码：0 = 通过（可能有警告），1 = 明显不一致。
"""

import argparse
import math
import os
import re
import struct
import sys

UNKNOWN_GRAY = 205
# 墙线比对只用离地面这段高度的点：排除地面本身与天花板。
WALL_HEIGHT_BAND = (0.2, 1.2)


def read_pcd_xyz(path):
    """返回 [(x, y, z), ...]；支持 ascii 与 binary（不支持 binary_compressed）。"""
    with open(path, 'rb') as handle:
        header = {}
        while True:
            line = handle.readline()
            if not line:
                raise ValueError(f'{path}: 文件在 DATA 行之前结束，不是合法 PCD')
            text = line.decode('ascii', 'replace').strip()
            if not text or text.startswith('#'):
                continue
            key, _, value = text.partition(' ')
            header[key.upper()] = value.strip()
            if key.upper() == 'DATA':
                break
        payload = handle.read()

    fields = header['FIELDS'].split()
    sizes = [int(v) for v in header['SIZE'].split()]
    types = header['TYPE'].split()
    counts = [int(v) for v in header.get('COUNT', ' '.join(['1'] * len(fields))).split()]
    if len(counts) != len(fields):
        counts = [1] * len(fields)

    for axis in ('x', 'y', 'z'):
        if axis not in fields:
            raise ValueError(f'{path}: 缺少 {axis} 字段')

    offsets, cursor = {}, 0
    for name, size, count in zip(fields, sizes, counts):
        offsets[name] = cursor
        cursor += size * count
    stride = cursor
    point_count = int(header.get('POINTS', str(len(payload) // max(stride, 1))))
    data = header['DATA'].lower()

    if data == 'ascii':
        columns = [offsets[axis] // 4 for axis in ('x', 'y', 'z')]
        points = []
        step = sum(counts)
        values = payload.split()
        for index in range(point_count):
            row = values[index * step:(index + 1) * step]
            if len(row) < step:
                break
            points.append(tuple(float(row[c]) for c in columns))
        return points
    if data == 'binary':
        codes = {('F', 4): 'f', ('F', 8): 'd'}
        readers = []
        for axis in ('x', 'y', 'z'):
            index = fields.index(axis)
            code = codes.get((types[index], sizes[index]))
            if code is None:
                raise ValueError(f'{path}: {axis} 字段类型 {types[index]}{sizes[index]} 不支持')
            readers.append((offsets[axis], struct.Struct('<' + code).unpack_from))
        points = []
        for index in range(point_count):
            base = index * stride
            if base + stride > len(payload):
                break
            points.append(tuple(read(payload, base + offset)[0] for offset, read in readers))
        return points
    raise ValueError(f'{path}: DATA {data} 暂不支持（binary_compressed 需先转 binary）')


def read_pgm(path):
    """返回 (width, height, bytes)；只支持 P5/P2 8-bit。"""
    with open(path, 'rb') as handle:
        raw = handle.read()
    tokens, position = [], 0
    while len(tokens) < 4 and position < len(raw):
        if raw[position:position + 1] == b'#':
            position = raw.find(b'\n', position) + 1
            continue
        if raw[position:position + 1].isspace():
            position += 1
            continue
        match = re.match(rb'\S+', raw[position:])
        tokens.append(match.group())
        position += len(match.group())
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError(f'{path}: 只支持 8-bit PGM')
    if magic == b'P5':
        body = raw[position + 1:position + 1 + width * height]
    elif magic == b'P2':
        body = bytes(int(v) for v in raw[position:].split()[:width * height])
    else:
        raise ValueError(f'{path}: 不支持的 PGM 格式 {magic!r}')
    return width, height, body


def read_map_yaml(path):
    values = {}
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            if ':' not in line or line.lstrip().startswith('#'):
                continue
            key, _, value = line.partition(':')
            values[key.strip()] = value.strip()
    resolution = float(values['resolution'])
    origin = [float(v) for v in values['origin'].strip('[] ').split(',')[:3]]
    image = values['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    return {
        'resolution': resolution,
        'origin': origin,
        'image_path': image,
        'occupied_thresh': float(values.get('occupied_thresh', 0.65)),
        'negate': int(values.get('negate', 0)),
    }


def map_cells(map_info):
    """返回 (known_world_points_bbox, occupied_count, known_count, occupied_bbox)。"""
    width, height, body = read_pgm(map_info['image_path'])
    resolution = map_info['resolution']
    origin_x, origin_y = map_info['origin'][0], map_info['origin'][1]
    negate = map_info['negate']

    min_x = min_y = float('inf')
    max_x = max_y = float('-inf')
    occ_min_x = occ_min_y = float('inf')
    occ_max_x = occ_max_y = float('-inf')
    occupied = known = 0

    for row in range(height):
        base = row * width
        world_y = origin_y + (height - row) * resolution
        for col in range(width):
            gray = body[base + col]
            if gray == UNKNOWN_GRAY:
                continue
            known += 1
            occupancy = (255 - gray) / 255.0
            if negate:
                occupancy = 1.0 - occupancy
            is_occupied = occupancy > map_info['occupied_thresh']
            if is_occupied:
                occupied += 1
            world_x = origin_x + col * resolution
            if world_x < min_x:
                min_x = world_x
            if world_x > max_x:
                max_x = world_x
            if world_y < min_y:
                min_y = world_y
            if world_y > max_y:
                max_y = world_y
            if is_occupied:
                occ_min_x = min(occ_min_x, world_x)
                occ_max_x = max(occ_max_x, world_x)
                occ_min_y = min(occ_min_y, world_y)
                occ_max_y = max(occ_max_y, world_y)

    if known == 0:
        return None, 0, 0, None
    occupied_bbox = None if occupied == 0 else (occ_min_x, occ_min_y, occ_max_x, occ_max_y)
    return (min_x, min_y, max_x, max_y), occupied, known, occupied_bbox


def pcd_bounds(points):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]
    return (min(xs), min(ys), max(xs), max(ys)), (min(zs), max(zs))


def inside_fraction(points, bbox):
    min_x, min_y, max_x, max_y = bbox
    if not points:
        return 0.0
    hits = sum(1 for x, y, _ in points if min_x <= x <= max_x and min_y <= y <= max_y)
    return hits / len(points)


def floor_samples(points, cell=1.0):
    """每个 cell 取最低处的一层点（3% 分位附近聚集 ≥10 个点），返回 [(x, y, z), ...]。"""
    cells = {}
    for x, y, z in points:
        cells.setdefault((math.floor(x / cell), math.floor(y / cell)), []).append((x, y, z))
    samples = []
    for members in cells.values():
        if len(members) < 20:
            continue
        zs = sorted(p[2] for p in members)
        low = zs[int(0.03 * (len(zs) - 1))]
        floor_pts = [p for p in members if abs(p[2] - low) < 0.08]
        if len(floor_pts) < 10:
            continue
        n = len(floor_pts)
        samples.append((sum(p[0] for p in floor_pts) / n, sum(p[1] for p in floor_pts) / n, low))
    return samples


def flat_floor_height(points, default=-0.2):
    """水平地面的高度：各格最低层里偏低的那一簇的中位数；看不到地面时返回 default。

    没扫到地面的格（只有墙、货架）最低层会偏高，所以取低位簇而不是全体中位数。
    """
    lows = sorted(z for _, _, z in floor_samples(points))
    if not lows:
        return default
    base = lows[len(lows) // 10]
    cluster = [z for z in lows if abs(z - base) < 0.1]
    return cluster[len(cluster) // 2]


def fit_floor(points, cell=1.0):
    """拟合地面平面 z = a*x + b*y + c，返回 (a, b, c, 倾角°, 参与的地面格数) 或 None。

    用 floor_samples 的每格最低层，再做两轮剔除离群格的最小二乘。地面点少、
    很多格只看到墙或货架底部时结果可能明显偏斜，调用方要和水平地面对比后再采信。
    """
    samples = floor_samples(points, cell)
    if len(samples) < 6:
        return None

    def solve(rows):
        # 3x3 法方程，克拉默法则
        sxx = sum(x * x for x, _, _ in rows); sxy = sum(x * y for x, y, _ in rows)
        syy = sum(y * y for _, y, _ in rows); sx = sum(x for x, _, _ in rows)
        sy = sum(y for _, y, _ in rows); n = len(rows)
        sxz = sum(x * z for x, _, z in rows); syz = sum(y * z for _, y, z in rows)
        sz = sum(z for _, _, z in rows)
        m = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]]
        rhs = [sxz, syz, sz]

        def det(a):
            return (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
                    - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                    + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
        d = det(m)
        if abs(d) < 1e-9:
            return None
        out = []
        for col in range(3):
            mc = [row[:] for row in m]
            for r in range(3):
                mc[r][col] = rhs[r]
            out.append(det(mc) / d)
        return out

    rows = samples
    coef = solve(rows)
    for _ in range(2):
        if coef is None:
            return None
        residuals = sorted(abs(z - (coef[0] * x + coef[1] * y + coef[2])) for x, y, z in rows)
        limit = max(0.05, 2.5 * residuals[len(residuals) // 2])
        kept = [(x, y, z) for x, y, z in rows
                if abs(z - (coef[0] * x + coef[1] * y + coef[2])) < limit]
        if len(kept) < 6:
            break
        rows = kept
        coef = solve(rows)
    if coef is None:
        return None
    tilt = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
    return coef[0], coef[1], coef[2], tilt, len(rows)


def wall_coverage(map_info, points, tolerance, floor):
    """二维墙格中，tolerance 米内有三维点的比例；返回 (比例, 墙格数, 参与比较的点数)。

    比的是"二维地图上的墙在三维点云里有没有对应结构"，而不是点云范围：
    雷达隔着门窗看到的远处点不会扣分，两张图错开 / 来自不同次建图才会。
    只用离地 WALL_HEIGHT_BAND 内的点；地面按 floor 平面算，地图整体倾斜也不影响。
    """
    width, height, body = read_pgm(map_info['image_path'])
    resolution = map_info['resolution']
    origin_x, origin_y = map_info['origin'][0], map_info['origin'][1]

    hit = set()
    used = 0
    a, b, c = floor
    for x, y, z in points:
        above_floor = z - (a * x + b * y + c)
        if not WALL_HEIGHT_BAND[0] < above_floor < WALL_HEIGHT_BAND[1]:
            continue
        used += 1
        hit.add((math.floor((x - origin_x) / resolution),
                 math.floor((y - origin_y) / resolution)))

    radius = max(1, int(round(tolerance / resolution)))
    disk = [(dc, dr) for dc in range(-radius, radius + 1)
            for dr in range(-radius, radius + 1) if dc * dc + dr * dr <= radius * radius]

    walls = covered = 0
    for row in range(height):
        base = row * width
        cell_row = height - 1 - row
        for col in range(width):
            gray = body[base + col]
            if gray == UNKNOWN_GRAY:
                continue
            occupancy = (255 - gray) / 255.0
            if map_info['negate']:
                occupancy = 1.0 - occupancy
            if occupancy <= map_info['occupied_thresh']:
                continue
            walls += 1
            if any((col + dc, cell_row + dr) in hit for dc, dr in disk):
                covered += 1
    return (covered / walls if walls else 0.0), walls, used


def crop_pcd(src, dst, bbox, margin):
    """把点云裁剪到 bbox（外扩 margin 米），写出 dst，返回 (保留, 原始)。

    保留原始字段布局与编码方式，只改 WIDTH/POINTS，避免下游解析出差异。
    """
    min_x, min_y, max_x, max_y = bbox
    min_x, min_y = min_x - margin, min_y - margin
    max_x, max_y = max_x + margin, max_y + margin

    with open(src, 'rb') as handle:
        header_lines = []
        header = {}
        while True:
            line = handle.readline()
            if not line:
                raise ValueError(f'{src}: 文件在 DATA 行之前结束，不是合法 PCD')
            text = line.decode('ascii', 'replace').strip()
            header_lines.append(line)
            if not text or text.startswith('#'):
                continue
            key, _, value = text.partition(' ')
            header[key.upper()] = value.strip()
            if key.upper() == 'DATA':
                break
        payload = handle.read()

    fields = header['FIELDS'].split()
    sizes = [int(v) for v in header['SIZE'].split()]
    counts = [int(v) for v in header.get('COUNT', ' '.join(['1'] * len(fields))).split()]
    if len(counts) != len(fields):
        counts = [1] * len(fields)
    offsets, cursor = {}, 0
    for name, size, count in zip(fields, sizes, counts):
        offsets[name] = cursor
        cursor += size * count
    stride = cursor
    point_count = int(header.get('POINTS', str(len(payload) // max(stride, 1))))
    data = header['DATA'].lower()

    x_offset, y_offset = offsets['x'], offsets['y']
    if data == 'ascii':
        step = sum(counts)
        x_column = x_offset // 4
        y_column = y_offset // 4
        kept_lines = []
        for index in range(point_count):
            start = index * step
            row = payload.split()[start:start + step]
            if len(row) < step:
                break
            if min_x <= float(row[x_column]) <= max_x and min_y <= float(row[y_column]) <= max_y:
                kept_lines.append(b' '.join(row))
        body = b'\n'.join(kept_lines) + (b'\n' if kept_lines else b'')
    elif data == 'binary':
        packed = struct.Struct('<f')
        chunks = []
        for index in range(point_count):
            base = index * stride
            if base + stride > len(payload):
                break
            x = packed.unpack_from(payload, base + x_offset)[0]
            y = packed.unpack_from(payload, base + y_offset)[0]
            if min_x <= x <= max_x and min_y <= y <= max_y:
                chunks.append(payload[base:base + stride])
        body = b''.join(chunks)
    else:
        raise ValueError(f'{src}: DATA {data} 暂不支持裁剪')

    kept = len(body) // stride if data == 'binary' else body.count(b'\n')
    out_header = []
    for line in header_lines:
        text = line.decode('ascii', 'replace').strip()
        key = text.partition(' ')[0].upper() if text and not text.startswith('#') else ''
        if key in ('WIDTH', 'POINTS', 'HEIGHT'):
            continue
        out_header.append(line)
        if key == 'COUNT':
            out_header.append(f'WIDTH {kept}\n'.encode())
            out_header.append(b'HEIGHT 1\n')
            out_header.append(f'POINTS {kept}\n'.encode())
    if not any(line.startswith(b'POINTS') for line in out_header):
        out_header.append(f'POINTS {kept}\n'.encode())

    # 目标是软链时写到真实路径，不把软链替换成普通文件。
    target = os.path.realpath(dst)
    temporary = target + '.tmp'
    with open(temporary, 'wb') as handle:
        handle.write(b''.join(out_header))
        handle.write(body)
    os.replace(temporary, target)
    return kept, point_count


def fmt_bbox(bbox):
    if bbox is None:
        return '无'
    min_x, min_y, max_x, max_y = bbox
    return (f'x [{min_x:+.2f}, {max_x:+.2f}] '
            f'y [{min_y:+.2f}, {max_y:+.2f}] '
            f'({max_x - min_x:.1f} x {max_y - min_y:.1f} m)')


def main():
    parser = argparse.ArgumentParser(description='检查二维地图与三维先验点云是否配套')
    parser.add_argument('--map', required=True, help='*.yaml 路径')
    parser.add_argument('--pcd', required=True, help='*.pcd 路径')
    # 0.35 m ≈ FAST-LIO 地图体素 0.3 m + 半个栅格。0.15 m 只用来提示两张图之间的漂移，
    # 大场地里配套的地图这一项也可能明显偏低。
    parser.add_argument('--wall-coverage-min', type=float, default=0.95,
                        help='二维墙格在 --wall-tolerance 内有三维点的最小比例（默认 0.95）')
    parser.add_argument('--wall-tolerance', type=float, default=0.35,
                        help='墙格与三维点的匹配距离，米（默认 0.35）')
    parser.add_argument('--wall-drift-tolerance', type=float, default=0.15,
                        help='低于 --wall-coverage-min 时提示漂移的距离，米（默认 0.15）')
    parser.add_argument('--pcd-inside-min', type=float, default=0.90,
                        help='点云落在栅格已知区域内的比例低于该值时给出警告（默认 0.90）')
    parser.add_argument('--crop-out', metavar='PATH',
                        help='先把点云裁剪到地图已知区域（外扩 --crop-margin）再检查，结果写 PATH')
    parser.add_argument('--crop-margin', type=float, default=1.0,
                        help='--crop-out 的外扩距离，米（默认 1.0）')
    args = parser.parse_args()

    problems, warnings = [], []

    try:
        map_info = read_map_yaml(args.map)
        known_bbox, occupied, known, occupied_bbox = map_cells(map_info)
        pcd_path = args.pcd
        cropped = None
        if args.crop_out and known_bbox:
            cropped = crop_pcd(args.pcd, args.crop_out, known_bbox, args.crop_margin)
            pcd_path = args.crop_out
        points = read_pcd_xyz(pcd_path)
    except (OSError, ValueError, KeyError, IndexError) as error:
        print(f'错误：读取文件失败：{error}', file=sys.stderr)
        return 1
    pcd_xy, pcd_z = pcd_bounds(points) if points else (None, None)

    print(f'二维地图 {args.map}')
    print(f'  图像      {os.path.basename(map_info["image_path"])}  '
          f'分辨率 {map_info["resolution"]} m')
    print(f'  已知区域  {fmt_bbox(known_bbox)}')
    print(f'  占据栅格  {occupied} 个（已知 {known} 个）')
    print(f'  障碍包围盒 {fmt_bbox(occupied_bbox)}')
    if cropped:
        kept, total = cropped
        print(f'  裁剪      已知区域外扩 {args.crop_margin} m，'
              f'保留 {kept}/{total} 点，丢弃 {total - kept} 点')
    print(f'三维点云 {pcd_path}')
    print(f'  点数      {len(points)}')
    print(f'  水平范围  {fmt_bbox(pcd_xy)}')
    if pcd_z is not None:
        print(f'  高度范围  z [{pcd_z[0]:+.2f}, {pcd_z[1]:+.2f}]')

    if len(points) == 0:
        problems.append('点云为空：/map_save 没有可写内容，确认建图期间 FAST-LIO 正常起过。')
    if known == 0:
        problems.append('二维地图全是未知区域（205）：slam_toolbox 没收到 /scan，或保存时已停止建图。')
    if occupied == 0 and known:
        problems.append('二维地图没有占据栅格：地图可能是空的，或阈值配置不对。')

    floor = fit_floor(points) if points else None
    # 拟合平面只有在墙线比对上不比水平地面差时才采信：地面格少时拟合会严重偏斜，
    # 拿它划高度带会把整片墙点排除掉，误报"两张图不配套"
    floor_trusted = False
    if points and occupied:
        flat = (0.0, 0.0, flat_floor_height(points))
        coverage, walls, used = wall_coverage(map_info, points, args.wall_tolerance, flat)
        plane = flat
        if floor and floor[3] > 0.1:
            fitted = wall_coverage(map_info, points, args.wall_tolerance, floor[:3])
            if fitted[0] >= coverage - 0.01:
                coverage, walls, used = fitted
                plane = floor[:3]
                floor_trusted = True
        else:
            floor_trusted = floor is not None
        tight, _, _ = wall_coverage(map_info, points, args.wall_drift_tolerance, plane)
    if floor:
        print(f'  地面倾角  {floor[3]:.2f}°（{floor[4]} 个地面格）'
              + ('' if floor_trusted or not (points and occupied)
                 else f'，墙线比对不支持该倾角，按水平地面 z={plane[2]:+.2f} 比对'))
        if floor[3] > 1.0 and (floor_trusted or not (points and occupied)):
            warnings.append(
                f'点云地面整体倾斜 {floor[3]:.1f}°（{floor[4]} 个地面格）：地面本身有坡度、地面格太少，'
                '或建图时世界系没有重力对齐。若是后者请重新建图，否则导航开机朝向与建图时不同，'
                '全局重定位可能失败。')
    if points and occupied:
        print(f'  墙线覆盖  {coverage * 100:.1f}%（{args.wall_tolerance:.2f} m 内）/ '
              f'{tight * 100:.1f}%（{args.wall_drift_tolerance:.2f} m 内），'
              f'{walls} 个墙格，参与比较 {used} 点')
        if coverage < args.wall_coverage_min:
            problems.append(
                f'二维地图上只有 {coverage * 100:.1f}% 的墙在三维点云里找得到（要求 ≥'
                f' {args.wall_coverage_min * 100:.0f}%）：两张图不是同一次建图，或建图期间'
                '定位漂移。重定位会在旧图里定位、Nav2 却按新图规划。')
        elif tight < args.wall_coverage_min:
            warnings.append(
                f'{args.wall_drift_tolerance:.2f} m 内的墙线覆盖只有 {tight * 100:.1f}%：两张图'
                f'配套，但局部相差 {args.wall_drift_tolerance:.2f}~{args.wall_tolerance:.2f} m'
                '（大场地二维 SLAM 与三维 LIO 各自的累积误差）。导航可用；'
                '若某段走廊需要贴边通过，回到起点闭环后重新建图可以减小这个差。')
    if points and known_bbox:
        fraction = inside_fraction(points, known_bbox)
        print(f'  落在已知区域内 {fraction * 100:.1f}%')
        if fraction < args.pcd_inside_min:
            warnings.append(
                f'只有 {fraction * 100:.1f}% 的点云落在二维地图范围内：雷达隔着门窗看到了'
                '地图之外的结构。不影响正确性，但会放大全局搜索范围、拖慢首次定位；'
                'save_map.sh 会自动裁掉这部分。')
    if points and occupied_bbox:
        occupied_inside = inside_fraction(points, occupied_bbox)
        print(f'  落在障碍包围盒内 {occupied_inside * 100:.1f}%')
        if occupied_inside < 0.5:
            warnings.append(
                '大半点云在障碍包围盒之外。若场地有大量开阔区（仓库中央、广场），这是正常的；'
                '若场地很窄，说明二维地图明显偏小，检查是否保存到了旧的 map.yaml。')

    if pcd_z is not None and pcd_z[1] - pcd_z[0] > 30.0:
        warnings.append('点云高度跨度超过 30 m，可能混入了远处噪点或建图时定位发散。')
    if pcd_z is not None and pcd_z[0] < -1.0 and not (floor_trusted and floor[3] > 1.0):
        warnings.append('点云最低点在 -1 m 以下，检查 livox_frame 安装高度的外参是否偏高。')

    print()
    for item in warnings:
        print(f'警告：{item}')
    for item in problems:
        print(f'错误：{item}')
    if problems:
        print('\n结论：两张图不配套，先修上面第一条错误再导航。')
        return 1
    if warnings:
        print('\n结论：基本配套，上面的警告按场地实际情况判断。')
        return 0
    print('结论：通过，二维地图与三维先验点云配套。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
