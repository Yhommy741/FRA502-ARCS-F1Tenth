#!/usr/bin/env python3
"""Compare recorded runs: tracking error to the global path, velocity tracking, lap time, planner rate.

Usage (from ARCSF1Tenth_ws, after sourcing /opt/ros/jazzy and install/setup.bash):
  python3 analysis/analyze_runs.py yhom_run1 non_run1 [--track lab2_track]
Reads bags from ARCSF1Tenth_ws/bags/, writes plots + summary.txt next to this script (analysis/).

Car pose in the map frame = TF map->odom (AMCL) composed with odom->base_footprint (EKF, /tf).
Reference = the track's cartographer_map_centerline.csv (the same path frenet_node publishes as
global_trajectory). Error d = signed lateral distance to it (+ = left).
"""
import argparse
import glob
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
# LaTeX-style text without a LaTeX install: Computer Modern fonts + matplotlib mathtext ($...$)
plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                     'axes.formatter.use_mathtext': True, 'axes.unicode_minus': False,
                     'font.size': 11, 'axes.titlesize': 11, 'figure.titlesize': 13, 'legend.fontsize': 9})
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.join(os.path.dirname(HERE), 'ARCSF1Tenth_ws')
BAGS = os.path.join(WS, 'bags')
NS = '/arcsf1tenth'
# Planner output topics per controller: (topic, label)
PLANNER_TOPICS = {
    'yhom': [(f'{NS}/frenet/local_trajectory', 'Local planner (Frenet)'),
             (f'{NS}/frenet/trajectory', 'Behaviour state machine'),
             (f'{NS}/drive', 'Pure Pursuit controller')],
    'non': [(f'{NS}/rrt/trajectory', 'Behaviour state machine'),
            (f'{NS}/rrt/goal', 'RRT planning requests'),
            (f'{NS}/drive', 'Pure Pursuit controller')],
}
MODE_TOPIC = {'yhom': f'{NS}/frenet/mode', 'non': f'{NS}/rrt/state'}
# Detected obstacles (map frame): yhom = circles (ObstacleArray), non = lidar points (PointCloud2)
OBSTACLE_TOPIC = {'yhom': f'{NS}/obstacles', 'non': f'{NS}/rrt/obstacle_points'}
NAME = {'yhom': 'Optimal Trajectory in Frenet Frame', 'non': 'Kinodynamic RRT'}   # plot labels


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(name):
    kind = name.split('_')[0]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(BAGS, name), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    planner_topics = [t for t, _ in PLANNER_TOPICS[kind]]
    D = {'kind': kind, 'name': name, 'map_odom': [], 'odom_base': [], 'speed': [], 'cmd': [],
         'mode': [], 'obstacles': [], 'rates': {t: [] for t in planner_topics}}
    while r.has_next():
        topic, data, t_rec = r.read_next()
        if topic not in types:
            continue
        if topic == '/tf':
            for tr in deserialize_message(data, types[topic]).transforms:
                key = {('arcsf1tenth/map', 'arcsf1tenth/odom'): 'map_odom',
                       ('arcsf1tenth/odom', 'arcsf1tenth/base_footprint'): 'odom_base'}.get(
                    (tr.header.frame_id, tr.child_frame_id))
                if key:
                    tl = tr.transform.translation
                    D[key].append((stamp(tr.header), tl.x, tl.y, yaw_of(tr.transform.rotation)))
            continue
        if topic == f'{NS}/odometry/estimated':
            m = deserialize_message(data, types[topic])
            D['speed'].append((stamp(m.header), m.twist.twist.linear.x))
        elif topic == f'{NS}/drive':
            m = deserialize_message(data, types[topic])
            D['cmd'].append((stamp(m.header), m.drive.speed))
        elif topic == OBSTACLE_TOPIC[kind]:
            m = deserialize_message(data, types[topic])
            if kind == 'yhom':
                xy = np.array([(o.x, o.y, o.radius) for o in m.obstacles]).reshape(-1, 3)
            else:
                xy = point_cloud2.read_points_numpy(m, field_names=('x', 'y')).astype(float)
            D['obstacles'].append((t_rec * 1e-9, xy))
        elif topic == MODE_TOPIC[kind]:
            D['mode'].append((t_rec * 1e-9, deserialize_message(data, types[topic]).data))
        if topic in D['rates']:
            # receive time: some nodes reuse an input's header stamp (frenet/trajectory)
            D['rates'][topic].append(t_rec * 1e-9)
    for k in ('map_odom', 'odom_base', 'speed', 'cmd'):
        D[k] = np.array(sorted(D[k]))
    return D


def load_ref(track):
    files = glob.glob(os.path.join(WS, 'src', 'arcsf1tenth_tracks', '*', track, 'maps', 'real',
                                   'cartographer_map_centerline.csv'))
    a = np.loadtxt(files[0], delimiter=';', comments='#')
    return {'s': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'v': a[:, 5],
            'L': a[-1, 0] + np.hypot(a[0, 1] - a[-1, 1], a[0, 2] - a[-1, 2])}


def map_pose(D):
    """Car pose in the map frame at each odom->base stamp (map->odom held from the latest AMCL update)."""
    ob, mo = D['odom_base'], D['map_odom']
    i = np.clip(np.searchsorted(mo[:, 0], ob[:, 0], side='right') - 1, 0, len(mo) - 1)
    tx, ty, th = mo[i, 1], mo[i, 2], mo[i, 3]
    x = tx + np.cos(th) * ob[:, 1] - np.sin(th) * ob[:, 2]
    y = ty + np.sin(th) * ob[:, 1] + np.cos(th) * ob[:, 2]
    return ob[:, 0], x, y


def project(ref, x, y):
    """Signed lateral error d (+ left) and arc length s of each point on the closed reference polyline."""
    px, py = ref['x'], ref['y']
    qx, qy = np.roll(px, -1), np.roll(py, -1)
    sx, sy = qx - px, qy - py
    seg_len2 = sx ** 2 + sy ** 2
    seg_len = np.sqrt(seg_len2)
    s0 = np.concatenate([[0.0], np.cumsum(seg_len)[:-1]])
    dx, dy = x[:, None] - px[None], y[:, None] - py[None]
    u = np.clip((dx * sx + dy * sy) / seg_len2, 0, 1)
    ex, ey = dx - u * sx, dy - u * sy
    dist = np.hypot(ex, ey)
    k = np.argmin(dist, axis=1)
    r = np.arange(len(x))
    cross = sx[k] * dy[r, k] - sy[k] * dx[r, k]
    d = np.sign(cross) * dist[r, k]
    s = s0[k] + u[r, k] * seg_len[k]
    return s, d, k


def laps(t, s, L, moving):
    """Times at which the car crosses s=0 (start/finish) going forward."""
    ds = np.diff(s)
    idx = np.where((ds < -0.5 * L) & moving[1:])[0] + 1
    return t[idx]


def mode_at(D, t):
    if not D['mode']:
        return np.array(['GLOBAL'] * len(t))
    mt = np.array([m[0] for m in D['mode']])
    mv = np.array([m[1] for m in D['mode']])
    i = np.searchsorted(mt, t, side='right') - 1
    return np.where(i >= 0, mv[np.clip(i, 0, None)], 'GLOBAL')


def analyze(D, ref):
    t, x, y = map_pose(D)
    s, d, k = project(ref, x, y)
    spd = np.interp(t, D['speed'][:, 0], D['speed'][:, 1])
    moving = spd > 0.2
    # Driving window: first to last measured speed > 0.1 m/s (drive may be recorded late: discovery delay)
    cmd = D['cmd']
    mv = D['speed'][D['speed'][:, 1] > 0.1, 0]
    t0, t1 = mv[0], mv[-1]
    win = (t >= t0) & (t <= t1)
    mode = mode_at(D, t)
    cross = laps(t, s, ref['L'], moving)
    lap_times = np.diff(cross)

    # Velocity tracking: commanded vs measured (measured interpolated to command stamps)
    ct = cmd[(cmd[:, 0] >= t0) & (cmd[:, 0] <= t1)]
    meas_at_cmd = np.interp(ct[:, 0], D['speed'][:, 0], D['speed'][:, 1])
    v_err = ct[:, 1] - meas_at_cmd

    rates = {}
    for topic, label in PLANNER_TOPICS[D['kind']]:
        ts = np.array(sorted(D['rates'][topic]))
        ts_w = ts[(ts >= t0) & (ts <= t1)]
        keep = np.concatenate([[True], np.diff(ts_w) > 5e-3]) if len(ts_w) else np.array([], bool)
        ts_w = ts_w[keep]          # rrt/goal: several markers per plan arrive in one burst
        dt = np.diff(ts_w)
        span = ts_w[-1] - ts_w[0] if len(ts_w) > 1 else 0.0   # topic may be recorded late (discovery)
        rates[label] = {'n': len(ts_w), 'mean_hz': (len(ts_w) - 1) / span if span else 0.0,
                        'median_hz': 1 / np.median(dt) if len(dt) else 0.0,
                        'p95_period_ms': np.percentile(dt, 95) * 1e3 if len(dt) else np.nan,
                        'max_period_ms': dt.max() * 1e3 if len(dt) else np.nan,
                        'times': ts_w, 'dt': dt}
    glob_mask = win & (mode == 'GLOBAL')
    obs = [o[1] for o in D['obstacles'] if t0 <= o[0] <= t1]
    return {'t': t - t0, 'x': x, 'y': y, 's': s, 'd': d, 'spd': spd, 'win': win, 'mode': mode,
            'glob': glob_mask, 'cross': cross - t0, 'lap_times': lap_times, 't0': t0, 't1': t1,
            'cmd_t': ct[:, 0] - t0, 'cmd_v': ct[:, 1], 'meas_at_cmd': meas_at_cmd, 'v_err': v_err,
            'ref_v': np.interp(s, ref['s'], ref['v']), 'rates': rates,
            'kind': D['kind'], 'obstacles': static_obstacles(D['kind'], obs)}


def static_obstacles(kind, frames, min_frac=0.05):
    """Obstacles seen in at least min_frac of the frames of the run (drops one-off false detections).
    yhom (circles): clusters of circle centres -> (x, y, r) rows; non (lidar points): 5 cm cells -> (x, y) rows."""
    if kind == 'yhom':
        clusters = []          # [centres, radii, frame ids]
        for f, circles in enumerate(frames):
            for x, y, r in circles:
                for c in clusters:
                    if np.hypot(*(np.median(c[0], axis=0) - (x, y))) < 0.4:
                        c[0].append((x, y)); c[1].append(r); c[2].add(f)
                        break
                else:
                    clusters.append([[(x, y)], [r], {f}])
        out = []
        for centres, radii, fs in clusters:
            if len(fs) >= min_frac * len(frames):
                cen = np.median(centres, axis=0)
                # radius covering the typical detection (centre offset + its radius)
                out.append((*cen, np.median(np.hypot(*(np.array(centres) - cen).T) + radii)))
        return np.array(out).reshape(-1, 3)
    frames = [f for f in frames if len(f)]
    hits = {}
    for f in frames:
        for cell in set(map(tuple, np.round(f / 0.05).astype(int))):
            hits[cell] = hits.get(cell, 0) + 1
    keep = [c for c, n in hits.items() if n >= min_frac * len(frames)]
    return np.array(keep, float).reshape(-1, 2) * 0.05


def stats(a):
    a = np.asarray(a)
    return f'RMS {np.sqrt(np.mean(a ** 2)):.3f}  mean|.| {np.mean(np.abs(a)):.3f}  ' \
           f'p95|.| {np.percentile(np.abs(a), 95):.3f}  max|.| {np.max(np.abs(a)):.3f}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--track', default='lab2_track')
    args = ap.parse_args()
    out = HERE
    ref = load_ref(args.track)
    R = {}
    lines = [f'Reference: {args.track} centerline, length {ref["L"]:.2f} m\n']
    for name in args.runs:
        D = read_bag(name)
        A = analyze(D, ref)
        R[name] = A
        w, g = A['win'], A['glob']
        lines += [f'=== {name} ({D["kind"]})  driving window {A["t1"] - A["t0"]:.1f} s',
                  f'  lateral error d [m], whole run : {stats(A["d"][w])}',
                  f'  lateral error d [m], GLOBAL only ({100 * g.sum() / w.sum():.0f}% of time): {stats(A["d"][g])}',
                  f'  modes seen: {sorted(set(A["mode"][w]))}',
                  f'  speed: mean measured {A["spd"][w].mean():.2f} m/s, max {A["spd"][w].max():.2f} m/s',
                  f'  velocity error cmd-measured [m/s]: {stats(A["v_err"])}  bias {A["v_err"].mean():+.3f}',
                  f'  start/finish crossings at t = {np.round(A["cross"], 2).tolist()} s',
                  f'  lap times [s]: {np.round(A["lap_times"], 2).tolist()}'
                  + (f'  best {A["lap_times"].min():.2f}  mean {A["lap_times"].mean():.2f}' if len(A['lap_times']) else '')]
        for label, rt in A['rates'].items():
            lines.append(f'  {label:26s} n={rt["n"]:5d}  mean {rt["mean_hz"]:6.2f} Hz  median {rt["median_hz"]:6.2f} Hz'
                         f'  p95 period {rt["p95_period_ms"]:7.1f} ms  max gap {rt["max_period_ms"]:7.1f} ms')
        lines.append('')
    txt = '\n'.join(lines)
    print(txt)
    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write(txt)

    colors = ['tab:blue', 'tab:orange', 'tab:green', 'tab:red']
    kinds = [A['kind'] for A in R.values()]
    run_label = {n: NAME[A['kind']] if kinds.count(A['kind']) == 1 else f'{NAME[A["kind"]]} ({n})'
                 for n, A in R.items()}
    panel = '(a) (b) (c) (d) (e) (f)'.split()
    # 1. Path in map, animated (all runs start together at t=0, real time)
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.plot(np.append(ref['x'], ref['x'][0]), np.append(ref['y'], ref['y'][0]), 'k--', lw=1.5, label='Reference path (centreline)')
    trails, dots = [], []
    obs_xy = [np.zeros((0, 2))]
    th = np.linspace(0, 2 * np.pi, 50)
    for c, (n, A) in zip(colors, R.items()):
        trails.append(ax.plot([], [], color=c, lw=1.2, label=run_label[n])[0])
        dots.append(ax.plot([], [], 'o', color=c, ms=8)[0])
        ob = A['obstacles']
        if A['kind'] == 'yhom':     # static circles
            for k, (x, y, r) in enumerate(ob):
                ax.fill(x + r * np.cos(th), y + r * np.sin(th), color=c, alpha=.3,
                        label=f'Detected obstacles ({run_label[n]})' if k == 0 else None)
            obs_xy += [ob[:, :2] + ob[:, 2:] * sgn for sgn in (1, -1)]
        else:                       # static lidar points
            ax.plot(ob[:, 0], ob[:, 1], '.', color=c, ms=3, alpha=.6, label=f'Detected obstacles ({run_label[n]})')
            obs_xy.append(ob)
    obs_xy = np.vstack(obs_xy)
    allx = np.concatenate([ref['x'], obs_xy[:, 0]] + [A['x'][A['win']] for A in R.values()])
    ally = np.concatenate([ref['y'], obs_xy[:, 1]] + [A['y'][A['win']] for A in R.values()])
    ax.set_xlim(allx.min() - 0.3, allx.max() + 0.3); ax.set_ylim(ally.min() - 0.3, ally.max() + 0.3)
    ax.set_aspect('equal'); ax.set_xlabel(r'$x$ [m]'); ax.set_ylabel(r'$y$ [m]'); ax.legend(loc='center'); ax.grid(alpha=.3)
    # info box: one text per column (mathtext has no tabular)
    cols = [(0.15, 'left', 'Planner'), (0.54, 'center', 'Lap'), (0.63, 'center', 'Mode'),
            (0.74, 'center', r'$v$ [$\mathrm{m\,s^{-1}}$]')]
    ax.add_patch(plt.Rectangle((0.13, 0.575), 0.67, 0.145, transform=ax.transAxes, color='white', alpha=.85, zorder=2))
    clock = ax.text(0.465, 0.71, '', transform=ax.transAxes, ha='center', va='top', fontsize=10, zorder=3)
    info = [ax.text(x, 0.67, '', transform=ax.transAxes, ha=ha, va='top', fontsize=9, zorder=3) for x, ha, _ in cols]
    fps = 10
    frames = np.arange(0, max(A['t'][A['win']][-1] for A in R.values()), 1 / fps)

    def draw(tf):
        rows = [[h for _, _, h in cols]]
        for trail, dot, (n, A) in zip(trails, dots, R.items()):
            m = A['win'] & (A['t'] <= tf)
            trail.set_data(A['x'][m], A['y'][m])
            i = np.flatnonzero(m)[-1]
            dot.set_data([A['x'][i]], [A['y'][i]])
            lap = max(np.sum(A['cross'] <= tf), 1)
            rows.append([run_label[n], f'${lap}$', A['mode'][i], f'${A["spd"][i]:.2f}$'])
        clock.set_text(f'$t = {tf:.1f}$ s')
        for k, txt in enumerate(info):
            txt.set_text('\n'.join(r[k] for r in rows))
        return trails + dots + [clock] + info

    ax.set_title('Vehicle Trajectories and Detected Obstacles in the Map Frame')
    fig.tight_layout()
    FuncAnimation(fig, draw, frames=frames, blit=True).save(
        os.path.join(out, 'path.gif'), writer=PillowWriter(fps=fps), dpi=80)

    # 2. Lateral error over time
    fig, axs = plt.subplots(len(R), 1, figsize=(11, 3.2 * len(R)), sharex=True, squeeze=False)
    for ax, c, (n, A) in zip(axs[:, 0], colors, R.items()):
        w = A['win']
        ax.plot(A['t'][w], A['d'][w], color=c, lw=1, label=r'Lateral error $e_y$')
        avoid = w & (A['mode'] != 'GLOBAL')
        ax.fill_between(A['t'][w], -1, 1, where=avoid[w], color='grey', alpha=.2,
                        label='Avoidance active (AVOID / BLOCKED)')
        for k, tc in enumerate(A['cross']):
            ax.axvline(tc, color='k', ls=':', lw=.8, label='Start/finish line crossing' if k == 0 else None)
        ax.axhline(0, color='k', lw=.6)
        ax.set_ylim(-max(.6, np.abs(A['d'][w]).max() * 1.1), max(.6, np.abs(A['d'][w]).max() * 1.1))
        ax.set_ylabel(r'$e_y$ [m]')
        ax.set_title(f'{panel[list(R).index(n)]} {run_label[n]}: '
                     rf'$e_{{y,\mathrm{{RMS}}}} = {np.sqrt(np.mean(A["d"][w] ** 2)):.3f}$ m, '
                     rf'$\max|e_y| = {np.abs(A["d"][w]).max():.3f}$ m')
        ax.legend(loc='upper right'); ax.grid(alpha=.3)
    axs[-1, 0].set_xlabel(r'Time $t$ [s]')
    fig.suptitle('Lateral Deviation from the Reference Path')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'tracking_error.png'), dpi=130)

    # 3. Velocity tracking
    fig, axs = plt.subplots(len(R), 1, figsize=(11, 3.2 * len(R)), sharex=True, squeeze=False)
    for ax, c, (n, A) in zip(axs[:, 0], colors, R.items()):
        w = A['win']
        ax.plot(A['cmd_t'], A['cmd_v'], 'k', lw=1, label=r'Commanded $v_{\mathrm{cmd}}$')
        ax.plot(A['t'][w], A['spd'][w], color=c, lw=1.2, label=r'Measured $v$ (EKF)')
        ax.plot(A['t'][w], A['ref_v'][w], color='grey', ls='--', lw=1, label=r'Reference profile $v_{\mathrm{ref}}(s)$')
        ax.set_ylabel(r'$v$ [$\mathrm{m\,s^{-1}}$]')
        ax.set_title(f'{panel[list(R).index(n)]} {run_label[n]}: '
                     rf'$\mathrm{{RMSE}}(v_{{\mathrm{{cmd}}}} - v) = {np.sqrt(np.mean(A["v_err"] ** 2)):.3f}\ \mathrm{{m\,s^{{-1}}}}$, '
                     rf'bias $= {A["v_err"].mean():+.3f}\ \mathrm{{m\,s^{{-1}}}}$')
        ax.legend(loc='lower right'); ax.grid(alpha=.3)
    axs[-1, 0].set_xlabel(r'Time $t$ [s]')
    fig.suptitle('Longitudinal Velocity Tracking')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'velocity_tracking.png'), dpi=130)

    # 4. Lap times
    fig, ax = plt.subplots(figsize=(7, 4))
    width = 0.8 / len(R)
    for j, (c, (n, A)) in enumerate(zip(colors, R.items())):
        lt = A['lap_times']
        b = ax.bar(np.arange(len(lt)) + j * width, lt, width, color=c, label=run_label[n])
        ax.bar_label(b, labels=[f'${x:.2f}$' for x in lt], fontsize=9)
    n_laps = max(len(A['lap_times']) for A in R.values())
    ax.set_xticks(np.arange(n_laps) + width * (len(R) - 1) / 2, [f'Lap {i + 1}' for i in range(n_laps)])
    ax.set_ylim(0, 1.2 * max(A['lap_times'].max() for A in R.values()))
    ax.set_ylabel(r'Lap time $T_{\mathrm{lap}}$ [s]'); ax.legend(loc='upper center', ncol=len(R)); ax.grid(alpha=.3, axis='y')
    ax.set_title('Lap Time Comparison')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'lap_times.png'), dpi=130)

    # 5. Planner rate over time
    fig, axs = plt.subplots(len(R), 1, figsize=(11, 3.2 * len(R)), squeeze=False)
    for ax, (n, A) in zip(axs[:, 0], R.items()):
        for c, (label, rt) in zip(colors, A['rates'].items()):
            if len(rt['dt']):
                ax.plot(rt['times'][1:] - A['t0'], 1 / rt['dt'], '.', ms=2.5, color=c,
                        label=rf'{label} ($\tilde f = {rt["median_hz"]:.1f}$ Hz)')
        ax.set_yscale('log'); ax.set_ylabel(r'$f = 1/\Delta t$ [Hz]')
        ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1, 2, 5)))
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f'${v:g}$'))
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.set_title(f'{panel[list(R).index(n)]} {run_label[n]}')
        ax.legend(loc='lower right', markerscale=3); ax.grid(alpha=.3, which='both')
    axs[-1, 0].set_xlabel(r'Time $t$ [s]')
    fig.suptitle(r'Planner and Controller Update Rates ($\tilde f$: median)')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'planner_rate.png'), dpi=130)
    print(f'Plots + summary in {out}')


if __name__ == '__main__':
    main()
