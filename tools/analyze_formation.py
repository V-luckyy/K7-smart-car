"""Analyse odom_car{1,2,3}.csv on a common clock; see logs/README.md."""
import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT/'ROS2_src/K7_ros2/src'
sys.path[:0] = [str(SRC/'k7_tasks'), str(SRC/'k7_control')]
from k7_control.core import project, stanley_projection
from k7_tasks.formation import LeaderTrail, PathWindow, slot_points, time_sample
from k7_tasks.ref_path import INITIAL_FORMATION, SHAPES, target_slots

CARS = tuple(INITIAL_FORMATION)
COLORS = ('#2467ad', '#c05c14', '#268060')


def read_odom(path, legacy_origin):
    with path.open() as f:
        reader = csv.DictReader(f)
        legacy = 'stamp' not in reader.fieldnames
        if legacy and legacy_origin is None:
            raise ValueError(f'{path.name}: independent relative t; provide --origins for all cars')
        key = 't' if legacy else 'stamp'
        data = np.array([[float(row[k]) for k in (key, 'x', 'y', 'yaw')]
                         for row in reader])
    if len(data) < 2 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f'{path.name}: need finite poses and increasing sample times')
    if legacy:
        data[:, 0] += legacy_origin
    return data


def analyze(directory, shape=None, origins=None, start=None, layout='triangle', control_point=0.25, world=False):
    meta_file = directory/'mission.json'
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
    layout = meta.get('layout', layout)
    if world:
        samples = np.genfromtxt(directory/'world.csv', delimiter=',', names=True, ndmin=1)
        src = [np.column_stack([samples[key] for key in ('stamp', f'x{i}', f'y{i}', f'yaw{i}')])
               for i in range(1, 4)]
        if len(samples) < 2 or not all(np.isfinite(a).all() for a in src) or np.any(np.diff(samples['stamp']) <= 0):
            raise ValueError('world.csv: need finite poses and increasing timestamps')
    else:
        src = [read_odom(directory/f'odom_{car}.csv', origins[i] if origins else None)
               for i, car in enumerate(CARS)]
    ref_file = directory/'reference_car1.csv'
    timed = False
    if ref_file.exists():
        with ref_file.open() as f:
            rows = list(csv.DictReader(f))
        ref = np.array([(float(r['x']), float(r['y'])) for r in rows])
        start = float(rows[0]['start_stamp'])
        timed = 't' in rows[0]
    elif start is not None and shape:
        ref = np.asarray(SHAPES[shape]())
    else:
        raise ValueError('need reference_car1.csv, or original shape and --start-stamp for legacy data')
    if len(ref)<2 or not np.isfinite(ref).all() or not np.any(np.linalg.norm(np.diff(ref, axis=0), axis=1) >= 1e-6):
        raise ValueError('invalid recorded reference')
    first, last = max(start, *(a[0,0] for a in src)), min(a[-1,0] for a in src)
    ts = src[0][:,0]
    t = ts[(ts>=first) & (ts<=last)]
    if timed and first == start and len(t) and t[0] > start:
        t = np.r_[start,t]  # Record the epoch itself when every pose stream brackets it.
    if len(t)<2:
        raise ValueError('no common mission interval')
    actual = []
    init_slots = meta.get('initial_slots', INITIAL_FORMATION)
    for car, a in zip(CARS, src):
        # Launch convention: parallel odom axes, each car at its own column origin.
        g, l = (0., 0.) if world else init_slots[car]
        actual.append(np.column_stack([np.interp(t,a[:,0],a[:,1])-g,
                                       np.interp(t,a[:,0],a[:,2])+l,
                                       np.interp(t,a[:,0],np.unwrap(a[:,3]))]))
    slots = meta['slots'] if 'slots' in meta else target_slots(layout)
    elapsed = t-start
    prefix = 'world_' if world else ''
    source = 'Gazebo world' if world else 'wheel odometry'
    data = dict(stamp=t, elapsed_s=elapsed)
    if timed:
        times, arc, heading, speed = (np.array([float(r[k]) for r in rows]) for k in ('t','s','yaw','speed'))
        if (not np.isfinite([times,arc,heading,speed]).all() or np.any(np.diff(times)<=0)
                or np.any(np.diff(arc)<=0) or np.any(speed<0)):
            raise ValueError('invalid timed reference: expected increasing time and arc, and finite knots')
        trajectory = [time_sample(times, speed, arc, sec) for sec in elapsed]
        planned_s = np.array([sample[2] for sample in trajectory])
        planned_xy = np.array([ref[i] + f*(ref[i+1]-ref[i]) for i,f,_,_ in trajectory])
        planned_yaw = np.interp(planned_s, arc, np.unwrap(heading))
        # Both arrays are [car, common timestamp, fleet x/y in metres], at the axle midpoint.
        fixed = meta.get('target_policy') == 'fixed_leader_offset'
        if fixed:
            desired = np.array([planned_xy] + [
                [LeaderTrail.slot(p[:2], p[2], *slots[car]) for p in actual[0]] for car in CARS[1:]])
        else:
            # Replay earlier timed runs using the offset policy recorded in those experiments.
            desired = np.array([slot_points(planned_xy, planned_s, planned_yaw, INITIAL_FORMATION[car][0],
                                            slots[car], meta['transition_m']) for car in CARS])
        measured = np.array(actual)[:,:,:2]
        errors = np.linalg.norm(measured-desired, axis=2)
        data.update((car+'_error_m', e) for car,e in zip(CARS,errors))
        for car, target, axle in zip(CARS, desired, measured):
            for label, xy in [('target',target), ('actual',axle)]:
                data[car+'_'+label+'_x_m'], data[car+'_'+label+'_y_m'] = xy.T
        peak_car, peak_k = np.unravel_index(np.argmax(errors), errors.shape)
        peak_cm = 100*errors[peak_car,peak_k]
        peak_label = f'{CARS[peak_car]}: {peak_cm:.1f} cm at {elapsed[peak_k]:.2f} s'
    else:
        # An untimed path cannot supply a scheduled position; preserve the legacy report.
        reference = ref.tolist()
        if not np.isfinite(control_point) or control_point <= 0:
            raise ValueError('control_point must match the positive controller offset (metres)')
        cursor = PathWindow(reference) if 'cruise_speed' in meta else None
        projections, axle_distance = [], []
        for pose in actual[0]:
            window = cursor.locate(pose[:2])[0] if cursor else slice(None)
            local_path = reference[window]
            projections.append(stanley_projection(local_path, pose, control_point))
            axle_distance.append(project(local_path, *pose[:2])[0])
        target_xy = np.array([point for _,point in projections])
        signed_cte = np.array([metrics[1] for metrics,_ in projections])
        errors = [np.linalg.norm(actual[0][:,:2] - target_xy, axis=1)]
        for i, car in enumerate(CARS[1:], 1):
            target = np.array([LeaderTrail.slot((x, y), yaw, *slots[car]) for x,y,yaw in actual[0]])
            errors.append(np.linalg.norm(actual[i][:,:2] - target, axis=1))
        data.update((car+'_error_m', e) for car,e in zip(CARS,errors))
        data.update(car1_target_x_m=target_xy[:,0], car1_target_y_m=target_xy[:,1],
                    car1_control_point_distance_m=[metrics[0] for metrics,_ in projections],
                    car1_signed_cte_m=signed_cte, car1_axle_path_distance_m=axle_distance)
    np.savetxt(directory/(prefix+'formation_errors.csv'), np.column_stack(list(data.values())),
               delimiter=',', header=','.join(data), comments='')
    fig = plt.figure(figsize=(11,7), constrained_layout=True)
    grid = fig.add_gridspec(3, 4, width_ratios=(1.75, 1.75, 1, 1))
    ax = fig.add_subplot(grid[:, :2])
    for car, poses, color in zip(CARS, actual, COLORS):
        ax.plot(*poses[:,:2].T, color=color, lw=2.2 if timed else 1.6, label=car)
    if timed:
        for target, color in zip(desired, COLORS):
            ax.plot(*target.T, '--', lw=1.15, color='white')
            ax.plot(*target.T, '--', lw=.65, color=color)
        ax.plot([], [], '--', color='#303744', label='Target')
        a, b = measured[peak_car,peak_k], desired[peak_car,peak_k]
        ax.plot(*np.stack([a,b]).T, color='#762451', lw=2.4, zorder=7)
        ax.scatter(*a, color='#762451', s=24, zorder=8)
        ax.scatter(*b, color='#762451', marker='x', s=44, zorder=8)
        ax.annotate(peak_label, xy=(a+b)/2, xytext=(.03,-.12), textcoords='axes fraction',
                    color='#762451', arrowprops=dict(arrowstyle='->', color='#762451'),
                    bbox=dict(fc='white',ec='none',alpha=.9))
    else:
        ax.plot(*ref.T, '--', lw=1.1, color='#303744', label='Leader reference')
    snapshots = [np.argmin(abs(t-time)) for time in np.linspace(t[0], t[-1], 6)]
    radius = max(np.max(np.linalg.norm(p[k,:2]-actual[0][k,:2]))
                 for k in snapshots for p in actual) + .28
    for j,k in enumerate(snapshots):
        poses = np.array([car[k] for car in actual])
        x, y = poses[0,:2]
        polygon = poses[[0,1,2,0],:2]
        ax.plot(*polygon.T, color='#465464', lw=1, alpha=.8)
        ax.scatter(*poses[:,:2].T, c=COLORS, s=19, zorder=4)
        ax.annotate(str(j+1), (x,y), xytext=((-12,-16) if j==5 else (6,6)),
                    textcoords='offset points', weight='bold', zorder=5,
                    bbox=dict(boxstyle='round,pad=.12', fc='white', ec='none', alpha=.9))
        panel = fig.add_subplot(grid[j//2, 2+j%2])
        if timed and fixed:
            target = desired[:, k]
            panel.plot(*target[[0,1,2,0]].T, '--', color='#8895a3', lw=1.0)
            panel.scatter(*target.T, c=COLORS, marker='x', s=38, zorder=4)
        panel.plot(*polygon.T, color='#64748b', lw=1.2)
        panel.scatter(*poses[:,:2].T, c=COLORS, s=35, zorder=3)
        panel.quiver(*poses[:,:2].T, np.cos(poses[:,2]), np.sin(poses[:,2]), color=COLORS,
                     angles='xy', scale_units='xy', scale=3.8, width=.018, zorder=4)
        panel.set(xlim=(x-radius,x+radius), ylim=(y-radius,y+radius), aspect='equal',
                  xticks=[], yticks=[], title=f'{j+1}   {elapsed[k]:.1f} s')
        panel.set_facecolor('#f5f7fa')
    ax.set(xlabel='Fleet x (m)', ylabel='Fleet y (m)', aspect='equal',
           title='Trajectories and measured formations')
    ax.grid(alpha=.2); ax.legend(ncol=2)
    fig.suptitle({'triangle':'Column to triangle', 'column':'Column formation', 'ring':'Column to ring'}[layout] + ' · ' + source)
    fig.savefig(directory/(prefix+'formation_trajectory.png'), dpi=160); plt.close(fig)
    if timed:
        fig, ax = plt.subplots(figsize=(10,4), constrained_layout=True)
        ax.scatter(elapsed[peak_k], peak_cm, color=COLORS[peak_car], zorder=4)
        ax.annotate(peak_label, (elapsed[peak_k],peak_cm), xytext=(0,8),
                    textcoords='offset points', ha=('right' if peak_k > len(t)//2 else 'left'))
        ax.margins(y=.18)
        ax.set_xlabel('Seconds since schedule start')
    else:
        fig, (ax, lateral_ax) = plt.subplots(2, 1, figsize=(10,6.4), sharex=True,
                                            gridspec_kw={'height_ratios': (2,1)}, constrained_layout=True)
    for car,e,c in zip(CARS,errors,COLORS):
        ax.plot(elapsed,100*e,lw=1.4,color=c,label=car)
        print(f'{car}: RMS {100*np.sqrt(np.mean(e**2)):.2f} cm, max {100*e.max():.2f} cm')
    ax.set(ylabel='Distance (cm)',
           title=(f'{source}: axle to current target, all cars' if timed else
                  f'{source}: leader axle to Stanley target, followers to final slots'),ylim=(0,None))
    ax.grid(alpha=.2); ax.legend(ncol=3)
    if not timed:
        lateral_ax.axhline(0, color='#667085', lw=.8)
        lateral_ax.plot(elapsed, 100*signed_cte, color=COLORS[0])
        lateral_ax.set(xlabel='Seconds since first leader reference', ylabel='Signed error (cm)',
                       title='Leader steering: lateral correction at the forward control point')
        lateral_ax.grid(alpha=.2)
    fig.savefig(directory/(prefix+'formation_error.png'),dpi=160); plt.close(fig)

    if timed:
        planned_v = [sample[3] for sample in trajectory]
        fig, ax = plt.subplots(figsize=(9,3.8), constrained_layout=True)
        ax.plot(elapsed, planned_v, 'k--', label='Leader plan')
        for car, poses, color in zip(CARS,actual,COLORS):
            measured = np.hypot(np.gradient(poses[:,0],t),np.gradient(poses[:,1],t))
            ax.plot(elapsed, measured, color=color, alpha=.8, label=car)
        ax.set(xlabel='Seconds since schedule start', ylabel='Axle speed (m/s)', title=source)
        ax.legend(ncol=4); ax.grid(alpha=.2)
        fig.savefig(directory/(prefix+'speed_plan.png'), dpi=160); plt.close(fig)

    summary = directory/(prefix+'formation_summary.csv')
    if timed:
        with summary.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['car', 'interval', 'rms_m', 'p95_m', 'max_m', 'peak_elapsed_s', 'end_m'])
            intervals = [('full', np.ones(len(t), dtype=bool))]
            if not fixed:
                intervals.append(('formed', planned_s >= meta['transition_m']))
            for interval, mask in intervals:
                if mask.any():
                    for car, e in zip(CARS, errors):
                        values = e[mask]
                        w.writerow([car, interval, np.sqrt(np.mean(values**2)), np.percentile(values,95),
                                    values.max(), elapsed[mask][values.argmax()], values[-1]])
    else:
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(actual[0][:,:2], axis=0), axis=1))]
        formed = arc >= meta.get('transition_m', 0.)
        if formed.any():
            with summary.open('w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['metric', 'rms_m', 'p95_m', 'end_m'])
                metrics = dict(leader_abs_cte=np.abs(signed_cte), leader_axle_to_path=np.asarray(axle_distance),
                               car2_slot=errors[1], car3_slot=errors[2])
                for name, values in metrics.items():
                    w.writerow([name, np.sqrt(np.mean(values[formed]**2)),
                                np.percentile(values[formed], 95), values[-1]])


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('shape',nargs='?',choices=SHAPES)
    p.add_argument('--origins',nargs=3,type=float,help='clock stamps of first rows of legacy CSVs')
    p.add_argument('--start-stamp',type=float,help='legacy path start, in the same clock')
    p.add_argument('--layout',choices=['column','triangle','ring'],default='triangle')
    p.add_argument('--control-point', type=float, default=.25, help='controller_node.control_point in metres')
    p.add_argument('--world', action='store_true', help='use synchronous Gazebo model poses from world.csv')
    a=p.parse_args()
    analyze(a.directory,a.shape,a.origins,a.start_stamp,a.layout,a.control_point,a.world)
