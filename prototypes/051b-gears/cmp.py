# 기준해와 Simscape CSV 비교: 열마다 max|차| / max|기준| (온도는 max|차| [K]).
import csv, sys, os
ref_dir, sim_dir = sys.argv[1], sys.argv[2]
names = sys.argv[3:] or [f'BL{i}' for i in range(1, 11)]
def load(p):
    rows = list(csv.reader(open(p)))
    return rows[0], [list(map(float, r)) for r in rows[1:]]
for n in names:
    rp = os.path.join(ref_dir, f'gears_backlash_reference_{n}.csv'); sp = os.path.join(sim_dir, f'simscape_gears_backlash_{n}.csv')
    if not (os.path.exists(rp) and os.path.exists(sp)):
        print(n, 'missing'); continue
    h, a = load(rp); _, b = load(sp)
    out = []
    for j in range(1, len(h)):
        d = max(abs(x[j] - y[j]) for x, y in zip(a, b))
        if h[j].startswith('temp'):
            out.append(f'{h[j]} {d:.2e} K')
        else:
            scale = max(abs(x[j]) for x in a) or 1
            out.append(f'{h[j]} {d/scale:.2e} (max {scale:.3g})')
        # first time with relative diff > 1e-6
    first = next((x[0] for x, y in zip(a, b) if any(abs(x[j]-y[j]) > 1e-6*max(1,abs(x[j])) for j in range(1,3))), None)
    print(n, ' | '.join(out), '| first>1e-6 at', first)
