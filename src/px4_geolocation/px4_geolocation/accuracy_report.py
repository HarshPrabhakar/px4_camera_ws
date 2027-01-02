"""Aggregate observed errors. Missing measurements never become zero errors."""
import csv
from pathlib import Path
import numpy as np

METRICS = ('dx_m dy_m dz_m horizontal_m error3d_m geodesic_m height_m raw_depth_m '
           'axial_m pose_m attitude_deg truth_skew_ms native_skew_ms').split()


def stats(values):
    x = np.abs(np.asarray(values, dtype=float))
    return len(x), x.mean(), np.sqrt(np.mean(x*x)), *np.percentile(x, [50, 95, 100])


def identity_changes(items):
    """All observed changes including reacquisition after a long gap."""
    last, changes = {}, 0
    for row in items:
        entity = row['entity']
        if entity:
            changes += int(entity in last and last[entity] != row['track_id'])
            last[entity] = row['track_id']
    return changes


def report(folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    folder = Path(folder)
    with (folder/'measurements.csv').open() as f:
        rows = list(csv.DictReader(f))
    groups = {'overall': rows}
    for row in rows:
        groups.setdefault(row['scenario'], []).append(row)
        groups.setdefault('people' if row['label'] == 'person' else 'vehicles', []).append(row)
    with (folder/'summary.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['group', 'metric', 'n', 'mae', 'rmse', 'median_abs', 'p95_abs', 'max_abs'])
        for group, items in groups.items():
            frames = list({r['stamp_ns']: r for r in items}.values())
            for metric in METRICS:
                source = frames if metric in METRICS[-4:] else items
                values = [float(r[metric]) for r in source if r[metric]]
                if values:
                    writer.writerow([group, metric, *stats(values)])
    with (folder/'coverage.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['group', 'detections', 'matched', 'scored', 'invalid_fraction', 'switches_within_1s', 'all_id_changes'])
        for group, items in groups.items():
            writer.writerow([group, len(items), sum(bool(r['entity']) for r in items),
                             sum(bool(r['error3d_m']) for r in items),
                             sum(r['valid']=='0' for r in items)/len(items),
                             sum(r['id_switch']=='1' for r in items), identity_changes(items)])
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), layout='constrained')
    for group, color in [('people', '#087e83'), ('vehicles', '#ba4f20')]:
        sample = [r for r in groups.get(group, []) if r['error3d_m']]
        if not sample:
            continue
        errors = np.array([float(r['error3d_m']) for r in sample])
        axes[0].scatter([float(r['range_m']) for r in sample], errors,
                        color=color, alpha=.5, s=14, label=f'{group} (n={len(sample)})')
        axes[1].step(np.sort(errors), np.arange(1, len(errors)+1)*100/len(errors), color=color)
    axes[0].set(xlabel='True surface range (m)', ylabel='3D error (m)', title='Error by range')
    if axes[0].collections:
        axes[0].legend()
    else:
        axes[0].text(.5, .5, 'No valid matched points', ha='center')
    axes[1].set(xlabel='3D error threshold (m)', ylabel='Samples within threshold (%)',
                title='Cumulative distribution', ylim=(0, 101))
    for ax in axes:
        ax.grid(alpha=.2)
        ax.set_axisbelow(True)
    fig.suptitle('Simulated surface localization  /  '+folder.name, fontsize=15)
    fig.savefig(folder/'accuracy.png', dpi=145)
    plt.close(fig)
