#!/usr/bin/env python3
"""Plot simulation CSV logs in four independent figures."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file', type=Path)
    parser.add_argument('--timestep-ms', type=float, default=1.0,
                        help='FMU integration timestep in ms (default: 1.0)')
    args = parser.parse_args()
    if not np.isfinite(args.timestep_ms) or args.timestep_ms <= 0:
        parser.error('--timestep-ms must be positive and finite')
    with args.csv_file.open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or 't [s]' not in reader.fieldnames:
            parser.error('CSV must contain t [s]')
        columns = {name: [] for name in reader.fieldnames}
        for row in reader:
            for name in columns:
                value = row.get(name)
                columns[name].append(float(value) if value and value.strip() else np.nan)
    data = {name: np.asarray(values) for name, values in columns.items()}
    t = data['t [s]']
    if not t.size:
        parser.error('CSV contains no samples')

    def figure(title, n):
        fig, axes = plt.subplots(n, 1, sharex=True, squeeze=False,
                                 num=title, figsize=(11, max(3.5, 2.2*n)),
                                 layout='constrained')
        fig.suptitle(title)
        axes = axes[:, 0]
        axes[-1].set_xlabel('Time [s]')
        return axes

    def plot(ax, signals, ylabel, degrees=False):
        for key, label, style_index in signals:
            if key not in data:
                continue
            values = np.rad2deg(data[key]) if degrees else data[key]
            ax.plot(t, values, label=label, color=f'C{style_index}', linewidth=1.1)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        if ax.lines:
            ax.legend(loc='best')
        else:
            ax.text(0.5, 0.5, 'No logged signals', transform=ax.transAxes,
                    ha='center', va='center')

    def single(ax, key, label, ylabel, degrees=False):
        plot(ax, [(key, label, 0)], ylabel, degrees)

    ax = figure('TAT', 1)
    single(ax[0], 'tat [ms]', 'TAT', 'TAT [ms]')

    ax[0].axhline(args.timestep_ms, color='C1', linestyle='--',
                  label=f'Timestep ({args.timestep_ms:g} ms)')
    ax[0].legend(loc='best')

    ax = figure('Driver Inputs & Tracking Errors', 4)
    plot(ax[0], [('throttle [1]', 'Throttle', 0), ('brake [1]', 'Brake', 1)], 'Command [1]')
    single(ax[1], 'delta_sw [rad]', 'Steering wheel', 'Steering [deg]', True)

    single(ax[2], 'ey [m]', 'Lateral error', 'ey [m]')
    single(ax[3], 'epsi [rad]', 'Heading error', 'epsi [deg]', True)

    if 'vx [m/s]' in data and 'vy [m/s]' in data:
        vx, vy = data['vx [m/s]'], data['vy [m/s]']
        beta = np.arctan2(vy, vx)
        beta[np.hypot(vx, vy) < 1e-3] = np.nan
        data['beta [rad]'] = beta
    ax = figure('Vehicle State', 4)
    single(ax[0], 'vx [m/s]', 'vx', 'vx [m/s]')
    single(ax[1], 'beta [rad]', 'beta', 'beta [deg]', True)
    single(ax[2], 'r [rad/s]', 'r', 'r [rad/s]')
    plot(ax[3], [('ax [m/s²]', 'ax', 0), ('ay [m/s²]', 'ay', 1)], 'Acceleration [m/s²]')

    wheels = ('fl', 'fr', 'rl', 'rr')
    def wheel_signals(name, unit):
        return [(f'{name}_{wheel} [{unit}]', wheel.upper(), i)
                for i, wheel in enumerate(wheels)]

    fig, ax = plt.subplots(3, 2, sharex=True, num='Tire Dynamics',
                           figsize=(14, 8), layout='constrained')
    fig.suptitle('Tire Dynamics')
    plot(ax[0, 0], wheel_signals('alpha', 'rad'), 'alpha [deg]', True)
    plot(ax[1, 0], wheel_signals('kappa', '1'), 'kappa [1]')
    plot(ax[2, 0], wheel_signals('omega', 'rad/s'), 'omega [rad/s]')
    for axis, name in zip(ax[:, 1], ('Fx', 'Fy', 'Fz')):
        plot(axis, wheel_signals(name, 'N'), f'{name} [N]')
    for axis in ax[-1, :]:
        axis.set_xlabel('Time [s]')
    plt.show()


if __name__ == '__main__':
    main()
