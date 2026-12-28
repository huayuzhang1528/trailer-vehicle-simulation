#!/usr/bin/env python3
"""Plot the path saved by p_controller_subscriber.py."""
import argparse
import csv
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

GOAL = (20.0, 20.0)
PATH_COLOR = '#2a78d6'
REFERENCE_COLOR = '#52514e'
TEXT_COLOR = '#0b0b0b'
GRID_COLOR = '#e4e3df'
SURFACE_COLOR = '#fcfcfb'


def read_path(filename):
    with open(filename, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f'{filename} has no pose data')
    return ([float(r['x']) for r in rows], [float(r['y']) for r in rows])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', default='pose_log.csv')
    parser.add_argument('--output', default='pose_plot.png')
    args = parser.parse_args()

    x, y = read_path(args.input)
    stop_error = math.hypot(GOAL[0] - x[-1], GOAL[1] - y[-1])
    print(f'{len(x)} poses. Start ({x[0]:.2f}, {y[0]:.2f}), '
          f'stop ({x[-1]:.2f}, {y[-1]:.2f}), {stop_error:.2f} m from the goal.')

    fig, ax = plt.subplots(figsize=(6, 6), facecolor=SURFACE_COLOR)
    ax.set_facecolor(SURFACE_COLOR)
    ax.plot([0, GOAL[0]], [0, GOAL[1]], color=REFERENCE_COLOR, linewidth=1.5,
            linestyle='--', label='Straight line to the goal', zorder=2)
    ax.plot(x, y, color=PATH_COLOR, linewidth=2, label='Vehicle path', zorder=3)
    ax.plot(x[0], y[0], 'o', color=PATH_COLOR, markersize=8,
            markeredgecolor=SURFACE_COLOR, markeredgewidth=2, zorder=4)
    ax.plot(GOAL[0], GOAL[1], 'o', markerfacecolor='none', markersize=12,
            markeredgecolor=TEXT_COLOR, markeredgewidth=1.5, zorder=4)
    ax.annotate(f'Start ({round(x[0], 1) + 0.0}, {round(y[0], 1) + 0.0})', (x[0], y[0]), xytext=(10, -14),
                textcoords='offset points', color=TEXT_COLOR)
    ax.annotate(f'Goal (20, 20)\nstopped {stop_error:.2f} m away', GOAL,
                xytext=(-12, 6), textcoords='offset points', ha='right',
                va='bottom', color=TEXT_COLOR)

    ax.set_title('Vehicle pose under the P-controller', color=TEXT_COLOR)
    ax.set_xlabel('x (m)', color=TEXT_COLOR)
    ax.set_ylabel('y (m)', color=TEXT_COLOR)
    ax.set_aspect('equal')
    ax.set_xlim(-2, 22)
    ax.set_ylim(-2, 22)
    ax.grid(color=GRID_COLOR, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    ax.legend(loc='upper left', frameon=False)
    fig.tight_layout()
    fig.savefig(args.output, dpi=200)
    print(f'Saved {args.output}')


if __name__ == '__main__':
    main()
