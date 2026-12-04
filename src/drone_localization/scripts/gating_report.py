#!/usr/bin/env python3
"""Gating and consistency statistics of the estimator, on the course sensor model.

Runs the same Localizer as the ROS node (through ekf_replay) over simulated §4
missions and prints a summary and writes four figures:

    nis_distribution.png   NIS of every update type against its chi-square law
    gps_nis_timeline.png   one §3 run: GPS NIS, gate, outage, outliers, error and sigma
    outlier_margin.png     NIS of every injected outlier, and a gate-threshold sweep
    consistency.png        estimation error divided by the filter's own sigma

Usage:
    gating_report.py [--seeds 42 73 ...] [--out DIR] [key=value ...]

Two scenarios per seed and heading mode (fixed heading / facing each leg), with
60 s on the ground first:
    nominal   the plain two-lap mission
    section3  outlier mid-lap 1; GPS off 15 s in lap 2 with an outlier requested
              during the outage (it lands on the first fix after recovery);
              VO off 3 s afterwards
"""

import argparse
import os

import numpy as np

from drone_localization_tools import replay, sim

SECTION3_EVENTS = [(185.0, 'gps_outlier'), (203.0, 'gps_off'), (210.0, 'gps_outlier'),
                   (218.0, 'gps_on'), (225.0, 'vo_off'), (228.0, 'vo_on')]
GATE_3DOF = 16.27     # chi2(3) at 99.9 %
GATE_3DOF_9999 = 21.11  # chi2(3) at 99.99 %
SENSORS = [('GPS', 'GPS position', 3), ('VO', 'VO body velocity', 3),
           ('VOyaw', 'VO-yaw bias', 1), ('ZARU', 'zero-rate (ground)', 1),
           ('ZUPT', 'zero-velocity (ground)', 3)]

# Reference palette (dataviz skill), light mode.
INK, QUIET, GRID = '#191919', '#666666', '#e5e5e5'
BLUE, ORANGE, AQUA, RED = '#257de0', '#f47230', '#00b894', '#ec4647'


def chi2_pdf(x, k):
    from math import gamma
    return x ** (k / 2 - 1) * np.exp(-x / 2) / (2 ** (k / 2) * gamma(k / 2))


def run_all(seeds, overrides):
    runs = []
    for yaw_follow in (False, True):
        truth = sim.truth_trajectory(sim.mission_profile(yaw_follow=yaw_follow, ground_s=60.0))
        for seed in seeds:
            for scenario, events in (('nominal', ()), ('section3', SECTION3_EVENTS)):
                data, hidden = sim.simulate(truth, seed=seed, events=events)
                est, log, updates = replay.run_with_updates(data, overrides=overrides)
                runs.append(dict(seed=seed, yaw_follow=yaw_follow, scenario=scenario,
                                 data=data, hidden=hidden, est=est, log=log, updates=updates))
    return runs


def outlier_times(run):
    """Stamps of the corrupted GPS samples: the first fix at or after each request."""
    if run['scenario'] != 'section3':
        return np.array([])
    gps_t = run['data']['gps'][:, 0]
    return np.array([gps_t[gps_t >= t][0] for t, action in SECTION3_EVENTS
                     if action == 'gps_outlier'])


def split_gps(run):
    """GPS update rows (t, nis, dof, accepted), split into (good fixes, outliers)."""
    gps = run['updates']['GPS']
    is_outlier = np.zeros(len(gps), bool)
    for t in outlier_times(run):
        is_outlier |= np.abs(gps[:, 0] - t) < 0.011
    return gps[~is_outlier], gps[is_outlier]


def style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(QUIET)
    ax.tick_params(colors=QUIET, labelcolor=INK)


def plot_nis_distribution(runs, path):
    """Histogram of log10(NIS) per update type against the chi-square law.

    A log axis shows both the GPS (close to the law) and the deliberately
    conservative updates (far below it) in the same layout.
    """
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 5, figsize=(16, 4.0), sharey=True)
    rows = []
    for ax, (key, label, dof) in zip(axes, SENSORS):
        if key == 'GPS':
            nis = np.concatenate([split_gps(r)[0][:, 1] for r in runs])
        else:
            nis = np.concatenate([r['updates'][key][:, 1] for r in runs if key in r['updates']])
        gate = GATE_3DOF if dof == 3 else 10.83
        log_nis = np.log10(np.clip(nis, 1e-4, None))
        ax.hist(np.clip(log_nis, -4, 2), bins=60, range=(-4, 2), density=True, color=BLUE,
                edgecolor='white', linewidth=0.4)
        # Density of log10(NIS) when NIS ~ chi2(dof): f(x) * x * ln 10.
        u = np.linspace(-4, 2, 400)
        x = 10.0 ** u
        ax.plot(u, chi2_pdf(x, dof) * x * np.log(10.0), color=INK, lw=1.5)
        ax.axvline(np.log10(gate), color=RED, lw=1.5, ls='--')
        ax.text(np.log10(gate) - 0.08, 1.33, f'gate {gate}', color=INK, fontsize=8.5,
                ha='right')
        ax.set_title(f'{label}  ({dof} DOF)\nmean NIS {nis.mean():.2f}, consistent = {dof}',
                     fontsize=10, color=INK)
        ax.set_xticks([-4, -3, -2, -1, 0, 1, 2])
        ax.set_xticklabels(['1e-4', '', '0.01', '', '1', '', '100'])
        ax.set_xlabel('NIS (log)')
        ax.set_ylim(0, 1.45)
        style(ax)
        rows.append((label, dof, len(nis), nis.mean(), 100 * np.mean(nis > gate)))
    axes[0].set_ylabel('density of log10(NIS)')
    axes[0].text(-3.8, 1.1, 'bars: filter\nline: chi-square law', fontsize=8.5, color=QUIET)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return rows


def plot_timeline(run, path):
    import matplotlib.pyplot as plt
    good, outl = split_gps(run)
    t0 = run['est'][0, 0]
    s = replay.score(run['est'], run['data']['truth'])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 7.2), sharex=True,
                                 gridspec_kw={'height_ratios': [3, 2]})
    for ax in (a1, a2):
        ax.axvspan(203 - t0, 218 - t0, color=GRID, alpha=0.7, lw=0)
        ax.axvspan(225 - t0, 228 - t0, color=GRID, alpha=0.4, lw=0)
    acc = good[good[:, 3] == 1]
    rej_good = good[good[:, 3] == 0]
    a1.scatter(acc[:, 0] - t0, acc[:, 1], s=9, color=BLUE, label='accepted fix', zorder=3)
    if len(rej_good):
        a1.scatter(rej_good[:, 0] - t0, rej_good[:, 1], s=30, marker='s', facecolor='none',
                   edgecolor=ORANGE, label='good fix rejected (expected 0.1 %)', zorder=4)
    a1.scatter(outl[:, 0] - t0, outl[:, 1], s=60, marker='X', color=RED,
               label='injected outlier (rejected)', zorder=5)
    for t, nis in outl[:, :2]:
        a1.annotate(f'NIS {nis:.0f}', (t - t0, nis), xytext=(6, 4), textcoords='offset points',
                    fontsize=8.5, color=INK)
    a1.axhline(GATE_3DOF, color=RED, ls='--', lw=1.2)
    a1.text(1, GATE_3DOF * 1.15, 'gate 16.27 = chi2(3) at 99.9 %', fontsize=8.5, color=INK)
    a1.set_yscale('log')
    a1.set_ylabel('GPS NIS (log)')
    a1.text(203 - t0 + 0.5, a1.get_ylim()[1] * 0.5, 'GPS off 15 s', fontsize=9, color=INK)
    a1.text(225 - t0 + 0.2, a1.get_ylim()[1] * 0.5, 'VO off', fontsize=9, color=INK)
    a1.legend(loc='upper center', bbox_to_anchor=(0.5, -0.04), ncol=3, fontsize=8.5,
              frameon=False)
    a1.set_title(f"§3 scenario, seed {run['seed']}: every GPS update and the gate",
                 fontsize=11, color=INK, loc='left')
    est = run['est'][run['est'][:, 0] >= s['t'][0]]
    tt = s['t'] - t0
    err = np.linalg.norm(s['e_pos'][:, :2], axis=1)
    sig = np.sqrt(est[:, 9] ** 2 + est[:, 10] ** 2)
    a2.plot(tt, err, color=BLUE, lw=1.2, label='horizontal error (vs truth)')
    a2.plot(tt, 2 * sig, color=INK, lw=1.2, ls='--', label='filter 2σ (horizontal)')
    a2.set_ylabel('[m]')
    a2.set_xlabel('time since initialisation [s]')
    a2.legend(loc='upper left', fontsize=8.5, frameon=False)
    for ax in (a1, a2):
        style(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_outlier_margin(runs, path):
    import matplotlib.pyplot as plt
    mid, after, good = [], [], []
    for r in runs:
        g, o = split_gps(r)
        good.append(g[:, 1])
        for t, nis in o[:, :2]:
            (after if 217.9 <= t <= 219.5 else mid).append(nis)
    good = np.concatenate(good)
    outliers = np.array(mid + after)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 4.2))
    rng = np.random.default_rng(0)
    a1.scatter(mid, rng.uniform(0.75, 1.25, len(mid)), s=22, color=BLUE, label='mid-flight')
    a1.scatter(after, rng.uniform(-0.25, 0.25, len(after)), s=22, color=ORANGE,
               label='first fix after the 15 s outage')
    for gate, text, y in ((GATE_3DOF, 'chosen gate 16.27 (99.9 %)', 1.6),
                          (GATE_3DOF_9999, '21.11 (99.99 %)', -0.45)):
        a1.axvline(gate, color=RED if gate == GATE_3DOF else QUIET, ls='--', lw=1.2)
        a1.text(gate * 1.03, y, text, fontsize=8.5, color=INK)
    a1.set_xscale('log')
    a1.set_xlim(14, 250)
    a1.set_yticks([0, 1])
    a1.set_yticklabels(['after outage', 'mid-flight'])
    a1.set_ylim(-0.6, 1.85)
    a1.set_xlabel('NIS of the injected outlier (log)')
    a1.set_title(f'{len(outliers)} injected outliers (5–8 m): smallest NIS '
                 f'{outliers.min():.1f}', fontsize=11, color=INK, loc='left')
    style(a1)

    thresholds = np.geomspace(5, 60, 200)
    false_rej = [100 * np.mean(good > g) for g in thresholds]
    missed = [100 * np.mean(outliers <= g) for g in thresholds]
    a2.plot(thresholds, false_rej, color=BLUE, lw=2, label='good fixes rejected')
    a2.plot(thresholds, missed, color=ORANGE, lw=2, label='outliers accepted')
    a2.axvline(GATE_3DOF, color=RED, ls='--', lw=1.2)
    a2.text(GATE_3DOF * 1.03, 55, 'chosen\n16.27', fontsize=8.5, color=INK)
    a2.set_xscale('log')
    a2.set_xlabel('gate threshold on NIS (log)')
    a2.set_ylabel('[% of updates]')
    a2.set_ylim(0, 100)
    a2.legend(loc='center right', fontsize=8.5, frameon=False)
    a2.set_title('Gate sweep: both error rates against the threshold', fontsize=11,
                 color=INK, loc='left')
    style(a2)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return dict(n=len(outliers), rejected=int(np.sum(outliers > GATE_3DOF)),
                min=outliers.min(), p5=np.percentile(outliers, 5),
                median=np.median(outliers), good=len(good),
                false_rate=100 * np.mean(good > GATE_3DOF))


def plot_consistency(runs, path):
    import matplotlib.pyplot as plt
    norm = {k: [] for k in ('x', 'y', 'z', 'yaw')}
    for r in runs:
        s = replay.score(r['est'], r['data']['truth'], skip_s=60.0)
        est = r['est'][r['est'][:, 0] >= s['t'][0]]
        for i, k in enumerate('xyz'):
            norm[k].append(s['e_pos'][:, i] / est[:, 9 + i])
        norm['yaw'].append(s['e_yaw'] / est[:, 15])
    fig, axes = plt.subplots(1, 4, figsize=(15, 3.4), sharey=True)
    x = np.linspace(-4, 4, 200)
    within = {}
    for ax, (k, values) in zip(axes, norm.items()):
        v = np.concatenate(values)
        within[k] = np.mean(np.abs(v) < 2)
        ax.hist(np.clip(v, -4, 4), bins=60, range=(-4, 4), density=True, color=BLUE,
                edgecolor='white', linewidth=0.5)
        ax.plot(x, np.exp(-x ** 2 / 2) / np.sqrt(2 * np.pi), color=INK, lw=1.5)
        for b in (-2, 2):
            ax.axvline(b, color=QUIET, ls='--', lw=1)
        ax.set_title(f'{k}: {100 * within[k]:.1f} % within 2σ (ideal 95.4 %)', fontsize=10,
                     color=INK)
        ax.set_xlabel(f'error / σ  ({k})')
        style(ax)
    axes[0].set_ylabel('density')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return within


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seeds', type=int, nargs='+', default=[42, 73, 7, 11, 123, 5, 99, 2024])
    p.add_argument('--out', default='gating_report')
    p.add_argument('overrides', nargs='*', help='filter parameters as key=value')
    args = p.parse_args()
    import matplotlib
    matplotlib.use('Agg')

    os.makedirs(args.out, exist_ok=True)
    overrides = dict(o.split('=', 1) for o in args.overrides)
    runs = run_all(args.seeds, overrides)
    print(f'{len(runs)} replays ({len(args.seeds)} seeds x 2 heading modes x 2 scenarios)\n')

    rows = plot_nis_distribution(runs, os.path.join(args.out, 'nis_distribution.png'))
    print('| update | DOF | updates | mean NIS | rejected [%] |')
    print('|---|---:|---:|---:|---:|')
    for label, dof, n, mean, rej in rows:
        print(f'| {label} | {dof} | {n} | {mean:.2f} | {rej:.2f} |')

    m = plot_outlier_margin(runs, os.path.join(args.out, 'outlier_margin.png'))
    print(f"\noutliers rejected: {m['rejected']}/{m['n']}, NIS min {m['min']:.1f}, "
          f"5th percentile {m['p5']:.1f}, "
          f"median {m['median']:.0f}; good fixes {m['good']}, "
          f"falsely rejected {m['false_rate']:.2f} %")
    rejected = sum(int((r['updates']['GPS'][:, 3] == 0).sum()) for r in runs)
    inflations = sum(r['log'].count('consecutive GPS rejections') for r in runs)
    print(f'all GPS rejections: {rejected}; covariance inflations: {inflations}')

    within = plot_consistency(runs, os.path.join(args.out, 'consistency.png'))
    print('within 2 sigma (after the 60 s ground phase): ' +
          ', '.join(f'{k} {100 * v:.1f} %' for k, v in within.items()))

    example = next(r for r in runs if r['scenario'] == 'section3' and r['yaw_follow'])
    plot_timeline(example, os.path.join(args.out, 'gps_nis_timeline.png'))
    print(f'\nfigures in {args.out}/')


if __name__ == '__main__':
    main()
