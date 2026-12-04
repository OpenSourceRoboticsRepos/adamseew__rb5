"""Analyse pos_estimator debug.log (x,y,orientation per 100 ms) for convergence to the path y = x + 5."""
import math, sys
rows = [tuple(map(float, l.split(','))) for l in open(sys.argv[1]) if l.count(',') == 2]
if len(rows) < 50:
    print(f"[demo] Part A FAIL: only {len(rows)} pose samples"); sys.exit(1)
d = [(y - x - 5.0) / math.sqrt(2) for x, y, _ in rows]          # signed distance to the line
last = rows[-1]
tail = [abs(v) for v in d[-100:]]                                 # last 10 s
dist_travelled = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(rows, rows[1:]))
for i in range(0, len(rows), max(1, len(rows)//12)):
    x, y, o = rows[i]
    print(f"[demo]   t={i/10:5.1f}s  x={x:7.3f} y={y:7.3f} heading={o:7.2f}  dist_to_path={d[i]:+.3f}")
print(f"[demo] samples={len(rows)} travelled={dist_travelled:.2f} m  initial |d|={abs(d[0]):.3f} m  "
      f"final |d|={abs(d[-1]):.3f} m  max |d| last 10s={max(tail):.3f} m  final heading={last[2]:.1f} deg (path heading 45)")
ok = abs(d[-1]) < 0.5 and max(tail) < 0.5 and abs(d[0]) > 3.0 and dist_travelled > 2.0
print(f"[demo] Part A {'PASS' if ok else 'FAIL'}: robot {'converged to' if ok else 'did not converge to'} the path")
sys.exit(0 if ok else 1)
