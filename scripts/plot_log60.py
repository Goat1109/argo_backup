#!/usr/bin/env python3
"""Interactive plots of the saved log_60 analysis; no ULog/ROS/FC access needed.

Run plot_log60.sh to provision plotting libraries outside the system Python.
Qt/Tk windows are used when available; otherwise Matplotlib's local WebAgg UI
provides the same pan/zoom/save toolbar in a browser. --save-only needs no GUI.
"""
import argparse
import csv
import importlib.util
import json
import math
import os
from pathlib import Path
import sys


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[1] / 'analysis' / 'log_60'
    parser.add_argument('--data-dir', type=Path, default=default,
                        help='Saved analysis directory (default: analysis/log_60)')
    parser.add_argument('--output-dir', type=Path, help='PNG directory (default: DATA_DIR/plots)')
    parser.add_argument('--save-only', action='store_true', help='Save PNGs without opening plots')
    parser.add_argument('--browser', action='store_true', help='Use the browser plot UI instead of Qt/Tk')
    parser.add_argument('--no-browser', action='store_true', help='Print the browser URL without opening it')
    parser.add_argument('--port', type=int, default=8989, help='Local browser UI port (default: 8989)')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('--port must be between 1 and 65535')
    return args


def load_analysis(folder, np):
    needed = ['summary.json', 'tracking_samples.csv', 'health_samples.csv']
    missing = [str(folder / name) for name in needed if not (folder / name).is_file()]
    if missing:
        raise ValueError('Missing saved analysis files:\n' + '\n'.join(missing))
    summary = json.loads((folder / 'summary.json').read_text())
    with (folder / 'tracking_samples.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('tracking_samples.csv contains no samples')
    numeric = ('time_s', 'nav_state', 'target_n_m', 'target_e_m', 'target_d_m',
               'actual_n_m', 'actual_e_m', 'actual_d_m', 'xy_error_m', '3d_error_m',
               'height_error_m', 'yaw_error_deg', 'actual_horizontal_speed_m_s')
    samples = {key: np.array([float(row[key]) for row in rows]) for key in numeric}
    if not np.all(np.isfinite(samples['time_s'])) or np.any(np.diff(samples['time_s']) <= 0):
        raise ValueError('Tracking timestamps must be finite and strictly increasing')
    health = {}
    with (folder / 'health_samples.csv').open(newline='') as stream:
        for row in csv.DictReader(stream):
            health.setdefault(row['series'], []).append((float(row['time_s']), float(row['value'])))
    health = {key: np.asarray(value) for key, value in health.items()}
    for key in ('ev_measurement_age_ms', 'battery_voltage_v', 'nav_state'):
        if key not in health or not len(health[key]):
            raise ValueError(f'Health samples missing: {key}')
    return summary, samples, health


def choose_backend(args):
    if args.save_only:
        return 'Agg'
    if args.browser or args.no_browser:
        return 'WebAgg'
    if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY') or sys.platform in ('win32', 'darwin'):
        if any(importlib.util.find_spec(name) for name in ('PyQt6', 'PySide6', 'PyQt5', 'PySide2')):
            return 'QtAgg'
        if importlib.util.find_spec('tkinter'):
            return 'TkAgg'
    return 'WebAgg'


def path_error(actual, reference, mission, np):
    """Signed actual-minus-nearest-path error [m], with Z positive Up.

    Time and trajectory progress are deliberately not used. A point anywhere
    on the ideal path has zero geometric error, even when it trails a setpoint.
    """
    if mission['kind'] == 'circle':
        geometry = mission['geometry']
        center = np.asarray(geometry['center_ned_xy_m'])
        radial = actual[:, :2]-center
        norm = np.linalg.norm(radial, axis=1)
        direction = np.zeros_like(radial)
        direction[:, 0] = 1.
        np.divide(radial, norm[:, None], out=direction, where=norm[:, None] > 1e-12)
        nearest = np.empty_like(actual)
        nearest[:, :2] = center + geometry['radius_m']*direction
        nearest[:, 2] = mission['start_target_ned_m'][2]
    else:
        # Project onto the accepted reference segments, including endpoints.
        # Repeated targets during holds/turns do not create extra path segments.
        beginnings, edges = reference[:-1], np.diff(reference, axis=0)
        squared = np.sum(edges*edges, axis=1)
        valid = squared > 1e-16
        beginnings, edges, squared = beginnings[valid], edges[valid], squared[valid]
        if not len(edges):
            raise ValueError('No reference path segments')
        delta = actual[:, None, :]-beginnings[None, :, :]
        fraction = np.clip(np.sum(delta*edges[None, :, :], axis=2)/squared, 0., 1.)
        projected = beginnings[None, :, :] + fraction[:, :, None]*edges[None, :, :]
        distances = np.sum((actual[:, None, :]-projected)**2, axis=2)
        nearest = projected[np.arange(len(actual)), np.argmin(distances, axis=1)]
    error = actual-nearest
    error[:, 2] *= -1
    return error


def make_figures(summary, data, health, plt, np):
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.grid': True, 'grid.alpha': .2})
    actual_color, target_color = '#087f8c', '#dd7b12'
    t = data['time_s']
    missions, intervals = summary['missions'], summary['offboard_intervals']
    if not missions or not intervals:
        raise ValueError('No saved Offboard missions to display')
    target = np.column_stack([data[f'target_{axis}_m'] for axis in ('n', 'e', 'd')])
    actual = np.column_stack([data[f'actual_{axis}_m'] for axis in ('n', 'e', 'd')])
    columns = 2 if len(missions) > 1 else 1
    rows = math.ceil(len(missions) / columns)
    fig_path, axes = plt.subplots(rows, columns, figsize=(12, 5.1 * rows), squeeze=False,
                                 num='log_60 - Target and actual paths', constrained_layout=True)
    for ax, mission in zip(axes.flat, missions):
        start, end = mission['start_s'], mission['end_s']
        mask = (t >= start - .5) & (t < end + 4)
        origin = np.asarray(mission['start_target_ned_m'])
        sp, pos = target[mask] - origin, actual[mask] - origin
        ax.plot(sp[:, 1], sp[:, 0], color=target_color, ls='--', lw=2, label='Target')
        ax.plot(pos[:, 1], pos[:, 0], color=actual_color, lw=1.3, label='Actual')
        ax.scatter([0], [0], marker='x', color='#a52323', s=50, label='Start')
        ax.set_aspect('equal', 'box')
        ax.set_xlabel('Y [m]')
        ax.set_ylabel('X [m]')
        ax.set_title(f"{mission['name']} | {start:.1f}-{end:.1f}s\n"
                     f"P95 {mission['geometric_deviation_m']['p95'] * 100:.1f} cm")
        ax.legend(fontsize=8)
    for ax in list(axes.flat)[len(missions):]:
        ax.set_visible(False)
    fig_path.suptitle('XY')

    fig_xyz = plt.figure(figsize=(13, 4.6 * len(missions)),
                         num='log_60 - XYZ', layout='constrained')
    grid = fig_xyz.add_gridspec(len(missions), 2, width_ratios=(1, 1.3))
    for row, mission in enumerate(missions):
        start, end = mission['start_s'], mission['end_s']
        mask = (t >= start) & (t < end)
        origin = np.asarray(mission['start_target_ned_m'])
        sp, pos = target[mask] - origin, actual[mask] - origin
        # Display X/Y in the FC local frame and Z positive Up (NED Down negated).
        sp_up, pos_up = sp.copy(), pos.copy()
        sp_up[:, 2] *= -1
        pos_up[:, 2] *= -1
        ax = fig_xyz.add_subplot(grid[row, 0], projection='3d')
        ax.plot(*sp_up.T, color=target_color, ls='--', lw=2, label='Target')
        ax.plot(*pos_up.T, color=actual_color, lw=1, label='Actual')
        ax.scatter([0], [0], [0], color='#a52323', marker='x', s=30)
        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')
        ax.set_zlabel('Z [m]')
        # Equal numeric ranges AND a cubic axes box make one metre equally long
        # on X/Y/Z; matching just the box aspect would exaggerate vertical error.
        points = np.vstack((sp_up, pos_up))
        lower, upper = np.min(points, axis=0), np.max(points, axis=0)
        span = max(.1, float(np.max(upper-lower))) * 1.1
        center = (lower+upper)/2
        for setter, mid in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), center):
            setter(mid-span/2, mid+span/2)
        ax.set_box_aspect((1, 1, 1))
        ax.set_title(mission['name'])
        ax.legend(fontsize=8, loc='upper left')

        errors = path_error(actual[mask], target[mask], mission, np)*100
        error_grid = grid[row, 1].subgridspec(3, 1, hspace=.08)
        shared = None
        for component, (label, color) in enumerate(zip(('X', 'Y', 'Z'), ('#337ab7', '#dd7b12', '#087f8c'))):
            err_ax = fig_xyz.add_subplot(error_grid[component, 0], sharex=shared)
            if shared is None:
                shared = err_ax
            values = errors[:, component]
            p95 = float(np.quantile(np.abs(values), .95))
            err_ax.plot(t[mask]-start, values, color=color, lw=.9)
            err_ax.axhline(0, color='gray', lw=.6)
            for bound in (-p95, p95):
                err_ax.axhline(bound, color=color, ls='--', lw=.7, alpha=.45)
            err_ax.text(.98, .9, f'P95 {p95:.1f} cm', transform=err_ax.transAxes,
                        ha='right', va='top', fontsize=9,
                        bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=2))
            err_ax.set_ylabel(f'{label} [cm]')
            err_ax.set_xlim(0, end-start)
            if component == 0:
                err_ax.set_title('Path error')
            if component == 2:
                err_ax.set_xlabel('Time [s]')
            else:
                err_ax.tick_params(labelbottom=False)
    fig_xyz.suptitle('XYZ · Equal scale')

    fig_tracking, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True,
                                     num='log_60 - Tracking errors and speed', constrained_layout=True)
    for interval in intervals:
        mask = (t >= interval['start_s']) & (t < interval['end_s'])
        for ax, values in zip(axes, (data['xy_error_m'], data['height_error_m'] * 100,
                                    data['actual_horizontal_speed_m_s'], data['yaw_error_deg'])):
            ax.plot(t[mask], values[mask], color=actual_color, lw=1)
    axes[0].axhline(.5, color=target_color, ls='--', label='Lead 0.5m')
    axes[0].axhline(1., color='red', ls=':', label='Limit 1.0m')
    axes[0].set_ylabel('XY error [m]')
    axes[0].legend(loc='upper right', fontsize=8)
    axes[0].set_ylim(bottom=-.03, top=max(1.08, float(np.nanmax(data['xy_error_m'])) * 1.15))
    axes[1].set_ylabel('Height error [cm]')
    axes[1].axhline(0, color='gray', lw=.6)
    axes[2].set_ylabel('Speed [m/s]')
    expected = .5 * summary['relevant_parameters']['MPC_XY_P']
    axes[2].axhline(expected, color=target_color, ls='--', label=f'{expected:.3f}m/s')
    axes[2].legend(fontsize=8)
    axes[3].set_ylabel('Yaw error [°]')
    axes[3].set_xlabel('Time [s]')
    for ax in axes:
        for mission in missions:
            ax.axvspan(mission['start_s'], mission['end_s'], alpha=.07,
                       color='tab:blue' if mission['kind'] == 'square' else 'tab:orange')
        ax.set_xlim(max(0., intervals[0]['start_s'] - 5), intervals[-1]['end_s'] + 5)
    for mission in missions:
        axes[0].text((mission['start_s'] + mission['end_s']) / 2, .78, mission['name'], ha='center', fontsize=8)
    fig_tracking.suptitle('Time tracking')

    fig_health, axes = plt.subplots(3, 1, figsize=(14, 8), sharex=True,
                                   num='log_60 - EV age, battery and flight mode', constrained_layout=True)
    for ax, key in zip(axes, ('ev_measurement_age_ms', 'battery_voltage_v', 'nav_state')):
        values = health[key]
        if key == 'nav_state':
            ax.step(values[:, 0], values[:, 1], where='post', color=actual_color)
        else:
            ax.plot(values[:, 0], values[:, 1], color=actual_color, lw=.8)
        for interval in intervals:
            ax.axvspan(interval['start_s'], interval['end_s'], alpha=.07, color='tab:blue')
    axes[0].axhline(250, color='red', ls='--', label='Limit 250ms')
    axes[0].set_ylabel('EV age [ms]')
    axes[0].legend()
    axes[1].set_ylabel('Battery [V]')
    axes[2].set_ylabel('Mode')
    axes[2].set_yticks([2, 14], ['Position', 'Offboard'])
    axes[2].set_xlabel('Time [s]')
    fig_health.suptitle('Status')
    return {'paths': fig_path, 'paths_3d_height': fig_xyz, 'tracking': fig_tracking, 'health': fig_health}


def main():
    args = arguments()
    try:
        import numpy as np
        import matplotlib
        backend = choose_backend(args)
        matplotlib.use(backend)
        if backend == 'WebAgg':
            matplotlib.rcParams.update({'webagg.address': '127.0.0.1', 'webagg.port': args.port,
                                        'webagg.port_retries': 1,
                                        'webagg.open_in_browser': not args.no_browser and bool(
                                            os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY') or
                                            sys.platform in ('win32', 'darwin'))})
        import matplotlib.pyplot as plt
        summary, samples, health = load_analysis(args.data_dir, np)
        figures = make_figures(summary, samples, health, plt, np)
        output = args.output_dir or args.data_dir / 'plots'
        output.mkdir(parents=True, exist_ok=True)
        for name, fig in figures.items():
            fig.savefig(output / f'{name}.png', dpi=150)
        print(f'[INFO] Saved {len(figures)} plots: {output.resolve()}', flush=True)
        print('[INFO] Offline log viewer only; no ROS or FC connection.', flush=True)
        if args.save_only:
            plt.close('all')
        else:
            print(f'[INFO] Backend: {backend}. Pan / Zoom / Home / Save are available on the plot toolbar.', flush=True)
            if backend == 'WebAgg':
                print(f'[INFO] Plot URL: http://127.0.0.1:{args.port}  (Ctrl+C to exit)', flush=True)
            plt.show()
        return 0
    except KeyboardInterrupt:
        return 0
    except (ImportError, ValueError, KeyError, OSError) as error:
        print(f'[ERROR] {error}', file=sys.stderr)
        print('Run scripts/plot_log60.sh; use --browser if desktop GUI libraries are unavailable.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
