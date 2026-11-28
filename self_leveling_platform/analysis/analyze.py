"""Analyze simulated controller telemetry. Run from any directory."""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('csv', nargs='?', type=Path, default=ROOT/'results'/'simulation.csv')
    parser.add_argument('--out', type=Path, default=ROOT/'results')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with args.csv.open(newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError('No telemetry rows found')
    groups = {mode: [r for r in rows if r['mode'] == mode] for mode in ('P', 'PI', 'PID')}
    groups = {mode: rs for mode, rs in groups.items() if rs}
    metrics = []
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, layout='constrained')
    for mode, rs in groups.items():
        data = {key: np.array([float(r[key]) for r in rs]) for key in ('time_s','base_deg','angle_deg','measured_deg','filtered_deg','command_deg')}
        t, angle = data['time_s'], data['angle_deg']
        axes[0].plot(t, angle, label=mode)
        axes[1].plot(t, data['command_deg'], label=mode)
        axes[2].plot(t, data['measured_deg']-angle, alpha=.5, label=f'{mode} raw error') if mode == 'PID' or len(groups)==1 else None
        if mode == 'PID' or len(groups)==1:
            axes[2].plot(t, data['filtered_deg']-angle, label=f'{mode} filtered error')
        for start,end in ((2,6),(6,10),(10,15)):
            mask = (t >= start-1e-5) & (t < end-1e-5)
            if not np.any(mask): continue
            ts, a = t[mask], angle[mask]
            # First sample after which every remaining sample in this segment stays within 1 degree.
            outside = np.flatnonzero(np.abs(a)>1)
            idx = 0 if outside.size==0 else outside[-1]+1
            settling = round(float(ts[idx]-start), 3) if idx < len(ts) else None
            tail = a[ts >= end-1-1e-5]
            metrics.append({'mode':mode,'segment_start_s':start,'segment_end_s':end,
                            'rms_angle_deg':round(float(np.sqrt(np.mean(a*a))),3),
                            'final_1s_mean_abs_deg':round(float(np.mean(np.abs(tail))),3) if len(tail) else None,
                            'settling_to_1deg_s':settling})
    axes[0].plot(t,data['base_deg'], '--', color='gray', label='Base tilt')
    axes[0].axhline(0, color='black', linewidth=.7, label='Target')
    axes[0].set_ylabel('Platform angle (deg)')
    axes[1].set_ylabel('Actuator command (deg)')
    axes[2].set_ylabel('Measurement error (deg)')
    axes[2].set_xlabel('Model time (s)')
    for ax in axes:
        ax.grid(alpha=.25); ax.legend(loc='best', fontsize=8)
    fig.suptitle('Self-leveling platform | synthetic simulation (not hardware data)')
    fig.savefig(args.out/'controller_comparison.png', dpi=160)
    plt.close(fig)
    with (args.out/'metrics.csv').open('w', newline='') as f:
        writer=csv.DictWriter(f, fieldnames=['mode','segment_start_s','segment_end_s','rms_angle_deg','final_1s_mean_abs_deg','settling_to_1deg_s'])
        writer.writeheader(); writer.writerows(metrics)
    for m in metrics: print(m)

if __name__ == '__main__': main()
