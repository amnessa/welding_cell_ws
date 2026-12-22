import pickle,glob,time,numpy as np; from ev import *; from relabel import shortcut
D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; sc=np.concatenate([x["scene"] for x in D]); R=np.concatenate([np.load(f"base{s}.npy") for s in range(3)]); a3={int(r[0]):r[11] for r in R}; tr={int(r[0]):r[4] for r in R}
P={int(i):p for s in range(3) for i,n,p in pickle.load(open(f"base{s}.pkl","rb")) if n.startswith("rrt")}; rng=np.random.default_rng(0)
for n in (50,150,400):
    o={}
    for i,p in P.items():
        cm=cm_of(sc[i]); t=time.perf_counter(); q=shortcut(cm,p,rng,n); o[i]=(tr[i]+(time.perf_counter()-t)*1e3,plen(q),q)
    t=np.array([v[0] for v in o.values()]); l=np.array([v[1] for v in o.values()]); r=np.array([v[1]/a3[i] for i,v in o.items()])
    print(f"RRT-Connect + {n} shortcuts: total ms med {np.median(t):.0f} p95 {np.percentile(t,95):.0f} max {t.max():.0f} | len med {np.median(l):.2f} | ratio to APS 3 s med {np.median(r):.2f} p90 {np.percentile(r,90):.2f}",flush=True)
    if n==150: np.savez("out_RRTC+shortcut.npz",i=list(o),X=np.array([v[2] for v in o.values()],dtype=object),allow=1)
