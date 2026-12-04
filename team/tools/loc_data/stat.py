import sys, numpy as np
rows = [dict(kv.split("=") for kv in l.split("STAT ")[1].split()) for l in open(sys.argv[1]) if "STAT t=" in l]
f = lambda k: np.array([float(r[k]) for r in rows])
tot, it, cv, v = f("total_ms"), f("iters"), f("conv"), f("v")
print(f"scans {len(rows)}: total_ms median {np.median(tot):.1f} p95 {np.percentile(tot,95):.1f} max {tot.max():.0f} | iters p95 {np.percentile(it,95):.0f} | converged {cv.mean()*100:.0f}% | v max {v.max():.1f}")
