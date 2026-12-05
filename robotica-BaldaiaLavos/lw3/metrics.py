"""Labwork 3 - the metrics of Table 3, computed from the raw records of ``measure``.

``measure`` records every run (one CSV row per /joint_states sample, with the
measured pose). This script computes, during ``running``, the metrics of the
handout's Table 3 with the desired point at the SAME instant as the sample:

    er = sqrt((x - cx)^2 + (y - cy)^2) - r     radial error
    ez = z - cz                                height error
    e_theta = angle of R_d^T R                 orientation error (column e_ang)
    es = || p(t) - p_d(t) ||,  p_d(t) = c + r (cos a t, sin a t, 0), a = pi/2
    qdot_i measured                            (columns qd1..qd6)

The circle is taken from the file name (C1, C2, C3, propria, E2_*/E3_* = C1).
It also prints er and ez at the end of every lap (analysis E.1).

    python3 metrics.py lw3/*.csv
"""

import csv
import math
import os
import sys

import numpy as np

ALPHA_DOT = math.pi / 2
CIRCLES = {                                   # config/lw3_circles.yaml + own circle
    'C1': ((0.25, 0.00, 0.20), 0.05),
    'C2': ((0.20, 0.12, 0.25), 0.05),
    'C3': ((0.07, 0.00, 0.25), 0.05),
    'propria': ((0.25, 0.00, 0.25), 0.04),
}


def circle_of(path):
    name = os.path.basename(path)
    for key in ('propria', 'C3', 'C2', 'C1'):
        if name.startswith(key):
            return CIRCLES[key]
    return CIRCLES['C1']                      # E2_* and E3_* run on C1


def metrics(path):
    rows = list(csv.DictReader(open(path)))
    col = lambda k: np.array([float(r[k]) for r in rows])
    (cx, cy, cz), r = circle_of(path)
    t = col('t')
    x, y, z = col('act_x'), col('act_y'), col('act_z')
    er = np.hypot(x - cx, y - cy) - r
    ez = z - cz
    pdx = cx + r * np.cos(ALPHA_DOT * t)
    pdy = cy + r * np.sin(ALPHA_DOT * t)
    es = np.sqrt((x - pdx) ** 2 + (y - pdy) ** 2 + (z - cz) ** 2)
    # t is the time of the measured pose (its own stamp) in records made after
    # measure.py time-stamped the poses; older records used the arrival time.
    laps = []
    lap = 2 * math.pi / ALPHA_DOT
    for k in range(1, int(t.max() / lap + 0.5) + 1):
        i = int(np.argmin(np.abs(t - k * lap)))
        laps.append((er[i], ez[i]))
    return dict(
        n=len(rows), t=t.max(),
        er=np.abs(er).max(), ez=np.abs(ez).max(),
        eth=math.degrees(col('e_ang').max()), es=es.max(),
        qd=col('qd_max').max(), sigma=col('sigma').min(), laps=laps,
        src=sorted(set(r.get('src', 'fk') for r in rows)))


def main(paths):
    print(f"{'run':<22}{'n':>6}{'t[s]':>6}{'|er|':>7}{'|ez|':>7}{'e_th':>7}{'es':>7}"
          f"{'|qd|':>7}{'sig':>7}  (mm, deg, rad/s)")
    for p in paths:
        m = metrics(p)
        print(f"{os.path.basename(p)[:-4]:<22}{m['n']:>6}{m['t']:>6.1f}{m['er'] * 1e3:>7.2f}"
              f"{m['ez'] * 1e3:>7.2f}{m['eth']:>7.3f}{m['es'] * 1e3:>7.2f}{m['qd']:>7.3f}"
              f"{m['sigma']:>7.3f}  {','.join(m['src'])}")
    print('\nE.1 - er/ez (mm) at the end of each lap')
    for p in paths:
        m = metrics(p)
        if len(m['laps']) >= 5:
            print(f"{os.path.basename(p)[:-4]:<22}"
                  + '  '.join(f'{a * 1e3:6.2f}/{b * 1e3:5.2f}' for a, b in m['laps']))


if __name__ == '__main__':
    main(sorted(sys.argv[1:]))
