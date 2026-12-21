import sys, numpy as np
raw=open(sys.argv[1],'rb').read(); a=np.frombuffer(raw[raw.index(b'\n')+1:],dtype=np.uint8).reshape(-1,16)
ed=lambda c: np.flatnonzero(np.diff((a[:,c*2]-48).astype(np.int8))!=0)+1
e0,e1=ed(0).astype(float),ed(1).astype(float)
iv=np.diff(e0); med=np.median(iv)
print(f"median CTRL interval={med:.0f}us")
g={'500':[], '1000':[]}
for j,t in enumerate(e1):
    i=np.searchsorted(e0,t)-1
    excess=iv[i-1]-med; off=t-e0[i]
    g['1000' if off>300 else '500'].append((off,excess))
for k,v in g.items():
    v=np.array(v); print(f"{k}: n={len(v)} LED-CTRL offset mean={v[:,0].mean():.0f}us  CTRL extra delay mean={v[:,1].mean():.1f}us (min {v[:,1].min():.0f}, max {v[:,1].max():.0f})")
mask=np.ones(len(iv),bool)
for t in e1: mask[np.searchsorted(e0,t)-2]=False
o=iv[mask]-med; print(f"normal intervals: excess p1={np.percentile(o,1):.0f} p99={np.percentile(o,99):.0f} max={o.max():.0f}")
