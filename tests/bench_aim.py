"""For a grasp bench run: what the arm aimed at (manipulation log) against where the object really was (ground truth)."""
import glob, json, re, sys
d = sys.argv[1]
res = json.load(open(f'{d}/results.json'))
for n, r in enumerate(res):
    logs = glob.glob(f'{d}/case{n:02d}_*_nodes.log')
    m = re.search(r'start T1 PICKUP \((\S+)\) at base_link x=(-?[\d.]+) y=(-?[\d.]+)', open(logs[0]).read()) if logs else None
    t = r.get('stop_true')
    if m and t:
        x, y = float(m.group(2)), float(m.group(3))
        print(f"{r['object']} {r['stage']:<17} {m.group(1):<16} aim ({x:.3f},{y:+.3f}) true ({t[0]:.3f},{t[1]:+.3f}) "
              f"err ahead {x - t[0]:+.3f} left {y - t[1]:+.3f}  size {r.get('seen_size')}")
    else:
        print(r['object'], r['stage'], r.get('reason', ''))
