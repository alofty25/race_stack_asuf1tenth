# Correlate bridge-side timing (bridge_timing.csv: entry, decode, publish-done, total; monotonic) with probe receive gaps
import numpy as np, sys
B = np.loadtxt(sys.argv[1], delimiter=','); P = np.load(sys.argv[2])
e = B[:, 0]; dur = B[:, 3]; de = np.diff(e)
print(f'bridge calls {len(e)}, rate {len(e)/(e[-1]-e[0]):.1f} Hz, entry gap p50 {np.median(de)*1000:.1f} ms p99 {np.percentile(de,99)*1000:.0f} ms max {de.max()*1000:.0f} ms')
print(f'bridge handler time p50 {np.median(dur)*1000:.1f} ms p99 {np.percentile(dur,99)*1000:.1f} ms max {dur.max()*1000:.0f} ms | decode p99 {np.percentile(B[:,1],99)*1000:.1f} publish p99 {np.percentile(B[:,2]-B[:,1],99)*1000:.1f}')
print(f'bridge gaps >0.2 s: {(de>0.2).sum()}, >0.3 s: {(de>0.3).sum()}')
g = P['gt']; r = g[:, 0]; dr = np.diff(r); hs = g[:, 2]; dh = np.diff(hs)
print(f'probe GT: receive gaps >0.2 s: {(dr>0.2).sum()}, header-stamp gaps >0.2 s: {(dh>0.2).sum()}, latency (recv wall - stamp) p50 {np.median(g[:,1]-hs)*1000:.1f} ms p99 {np.percentile(g[:,1]-hs,99)*1000:.0f} ms')
for i in np.where(dr > 0.2)[0][:12]:
    t = r[i]; j = np.searchsorted(e, t)
    near = de[max(0, j-3):j+3]
    step = np.hypot(g[i+1,3]-g[i,3], g[i+1,4]-g[i,4])
    print(f'  probe gap at {t-r[0]:6.1f}s {dr[i]:.2f}s (stamp gap {dh[i]:.2f}s, pos step {step:.2f} m) | bridge entry gaps nearby (ms): {np.round(near*1000).astype(int)}, handler max nearby {dur[max(0,j-3):j+3].max()*1000:.0f} ms')
for i in np.where(de > 0.2)[0][:12]:
    print(f'  bridge gap at {e[i]-r[0]:6.1f}s (probe clock) {de[i]:.2f}s, previous handler {dur[i]*1000:.0f} ms')
