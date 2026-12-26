"""Fit differential-drive odometry to measured axle endpoints in each start frame."""
import json
import math
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]/'logs/panel-calibration'
TRACK = .329  # STM32 Diff_Car uses this spacing to encode angular velocity.
PLAN = {
    'line': ('直线 2 m', 0, 0),
    'left': ('左弧 90°', 1.2, 90),
    'right': ('右弧 90°', 1.2, -90),
    'check': ('复核 · 左弧 60°', 1.5, 60),
}


def route(step):
    _, radius, angle = PLAN[step]
    if not angle:
        return [[i/20, 0.] for i in range(41)]
    return [[radius*math.sin(t), math.copysign(radius*(1-math.cos(t)), angle)]
            for t in np.linspace(0, math.radians(abs(angle)), 41)]


def wheels(poses):
    x, y, heading = np.asarray(poses).T[:3]
    yaw = np.unwrap(heading)
    mid = (yaw[1:]+yaw[:-1])/2
    distance = np.diff(x)*np.cos(mid) + np.diff(y)*np.sin(mid)
    turn = np.diff(yaw)*TRACK/2
    return distance-turn, distance+turn


def endpoint(pair, params):
    left, right = pair
    kl, kr, track = params
    dl, dr = kl*left, kr*right
    delta = (dr-dl)/track
    mid = np.cumsum(delta)-delta/2
    xy = np.array([np.cos(mid), np.sin(mid)]) @ ((dl+dr)/2)
    return xy, float(delta.sum())


def identify(rows):
    pairs = {k: wheels(row['poses']) for k, row in rows.items() if 'xy' in row}
    fit = ('line', 'left', 'right')
    if not all(k in pairs for k in fit):
        return {}
    def residual(p):
        values = []
        for k in fit:
            xy, yaw = endpoint(pairs[k], p)
            values.extend(xy-rows[k]['xy'])
            if 'yaw_deg' in rows[k]:
                # Rotation displaces each end of the nominal axle by this chord length.
                values.append(TRACK*math.sin((yaw-math.radians(rows[k]['yaw_deg']))/2))
        return np.array(values)

    p = np.array([1., 1., TRACK])
    for _ in range(12):
        r = residual(p)
        jac = np.column_stack([(residual(p+h)-r)/1e-6 for h in np.eye(3)*1e-6])
        update, _, rank, _ = np.linalg.lstsq(jac, -r, rcond=None)
        p += update
        if rank < 3 or not np.all(p > 0):
            return dict(warning='数据无法辨识，请核对里程计、单位和左右方向。')
        if np.linalg.norm(update) < 1e-8:
            break
    else:
        return dict(warning='拟合未收敛，请复测起终点。')
    errors, yaw_errors = {}, {}
    for k, pair in pairs.items():
        xy, yaw = endpoint(pair, p)
        errors[k] = float(np.linalg.norm(xy-rows[k]['xy']))
        if 'yaw_deg' in rows[k]:
            yaw_errors[k] = abs(math.remainder(math.degrees(yaw)-rows[k]['yaw_deg'], 360))
    rms = math.sqrt(sum(errors[k]**2 for k in fit)/len(fit))
    return dict(params=p.tolist(), errors=errors, yaw_errors_deg=yaw_errors, rms=rms)


def folder(car, ip, batch):
    if type(batch) is not int or not 1 <= batch <= 9999:
        raise ValueError('组号范围 1–9999')
    return ROOT/f'{car}-{ip}'/str(batch)


def write_row(directory, row):
    path = directory/(row['id']+'.json')
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(row, allow_nan=False))
    tmp.replace(path)


def record(c, poses):
    car = c['car']
    directory = folder(car, c['ips'][car], c['batch'])
    directory.mkdir(parents=True, exist_ok=True)
    write_row(directory, dict(id=str(time.time_ns()), step=c['step'], poses=poses))


def report(directory, data):
    rows = {}
    for path in sorted(directory.glob('*.json'), reverse=True):
        row = json.loads(path.read_text())
        rows.setdefault(row['step'], row)
        if len(rows) == len(PLAN):
            break
    if 'xy' in data:
        step, xy = data['step'], data['xy']
        if step not in rows or data['id'] != rows[step]['id']:
            raise ValueError('本轮记录已更新，请刷新')
        if (not isinstance(xy, list) or len(xy) != 2 or
                any(type(v) not in (float, int) or not abs(v) <= 5 for v in xy) or xy[0] <= 0):
            raise ValueError('请以米填写前进距离和横向偏移，范围 ±5 m，ΔX 应为正')
        if step != 'line' and xy[1]*PLAN[step][2] <= 0:
            raise ValueError('请核对 ΔY 方向，左为正、右为负')
        row = rows[step]
        yaw = data.get('yaw_deg', row.get('yaw_deg'))
        if yaw is None:
            row.pop('yaw_deg', None)
        elif type(yaw) not in (float, int) or not -180 <= yaw <= 180:
            raise ValueError('实测航向变化请填 −180° 至 180°，或留空')
        elif step != 'line' and yaw*PLAN[step][2] <= 0:
            raise ValueError('请核对航向变化，左转为正、右转为负')
        else:
            row['yaw_deg'] = yaw
        row['xy'] = xy
        write_row(directory, row)
    result = identify(rows)
    for row in rows.values():
        poses = np.asarray(row.pop('poses'))
        pair = wheels(poses)
        xy, yaw = endpoint(pair, (1, 1, TRACK))
        row.update(odom=xy.tolist(), odom_yaw_deg=math.degrees(yaw))
        if poses.shape[1] == 4:
            moving = np.flatnonzero((pair[0] != 0) | (pair[1] != 0))
            if moving.size:
                row['duration_s'] = float(poses[moving[-1]+1, 3]-poses[moving[0], 3])
    return dict(rows=rows, result=result)
