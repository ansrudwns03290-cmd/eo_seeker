import sys, numpy as np
path, rate = sys.argv[1], float(sys.argv[2])
raw = open(path,'rb').read()
body = raw[raw.index(b'\n')+1:]
lines = np.frombuffer(body, dtype=np.uint8)
assert len(lines) % 16 == 0
d0 = lines.reshape(-1,16)[:,0] - ord('0')
edges = np.flatnonzero(np.diff(d0.astype(np.int8)) != 0) + 1
iv = np.diff(edges) / rate * 1e3  # ms
print(f"samples={len(d0)} duration={len(d0)/rate:.3f}s edges={len(edges)} intervals={len(iv)}")
print(f"mean={iv.mean():.4f} std={iv.std()*1e3:.2f}us min={iv.min():.4f} max={iv.max():.4f} p1={np.percentile(iv,1):.4f} p99={np.percentile(iv,99):.4f}")
u, c = np.unique(np.round(iv,3), return_counts=True)
for a,b in sorted(zip(c,u), reverse=True)[:12]: print(f"  {b:.3f} ms x{a}")
pairs = iv[:len(iv)//2*2].reshape(-1,2).sum(1)
print(f"full period (2 edges): mean={pairs.mean():.4f} min={pairs.min():.4f} max={pairs.max():.4f}")
out = np.flatnonzero(np.abs(iv - np.median(iv)) > 0.01)
print("outliers idx:", out[:20], "count", len(out))
print("outlier vals:", np.round(iv[out[:20]],3))
big = np.flatnonzero(np.abs(iv - np.median(iv)) > 0.02)
print("big outlier idx:", big[:16], "diffs:", np.diff(big)[:15])
