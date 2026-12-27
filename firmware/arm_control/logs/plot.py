"""Plot the measured pen paths from the logged runs.

Each *_run*.csv file is one drawing printed by arm_control.ino:
first line '# RESULT,...', then t_s, th1_ref, th1, th2_ref, th2 (rad).
Usage:  python plot.py      -> exp_paths.pdf in this folder
"""
import glob, os
import numpy as np
import matplotlib.pyplot as plt

L1, L2 = 10.0, 7.5                                   # link lengths [cm]
HERE = os.path.dirname(os.path.abspath(__file__))

def dkpm(t1, t2):
    return L1*np.cos(t1) + L2*np.cos(t1+t2), L1*np.sin(t1) + L2*np.sin(t1+t2)

fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.7))
for ax, shape in zip(axs, ['line', 'circle', 'infinity']):
    files = sorted(glob.glob(os.path.join(HERE, f'{shape}_SS_ff_run*.csv')))
    if not files:
        continue
    d = np.loadtxt(files[0], delimiter=',', skiprows=2)
    xr, yr = dkpm(d[:, 1], d[:, 3])
    xm, ym = dkpm(d[:, 2], d[:, 4])
    err = 10*np.hypot(xm-xr, ym-yr)                  # pen error [mm]
    ax.plot(xr, yr, '--', color='#1f5fa5', lw=1.4, label='reference')
    ax.plot(xm, ym, '-', color='#d1495b', lw=1.2, label='measured (encoders)')
    ax.set_aspect('equal'); ax.grid(color='#e6e6e6', lw=.6); ax.set_xlabel('x [cm]')
    ax.set_title(f'{shape}: pen max {err.max():.1f} mm, RMS {np.sqrt((err**2).mean()):.1f} mm', fontsize=8.5)
axs[0].set_ylabel('y [cm]')
h, lb = axs[0].get_legend_handles_labels()
fig.legend(h, lb, loc='lower center', ncol=2, frameon=False)
fig.tight_layout(rect=(0, .07, 1, 1))
fig.savefig(os.path.join(HERE, 'exp_paths.pdf'), bbox_inches='tight')
print('saved exp_paths.pdf')
