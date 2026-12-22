import glob,time,numpy as np; from ev import *; from relabel import shortcut
D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; G=lambda k:np.concatenate([x[k] for x in D]).astype(float); q0,q1,sc=G("q0"),G("q1"),G("scene"); idx=np.random.default_rng(0).permutation(len(q0))[:150]; B=np.concatenate([np.load(f"base{k}.npy") for k in range(3)]); a3={int(r[0]):r[11] for r in B}; rng=np.random.default_rng(1); a=[];b=[];l=[];ok=0
for i in idx:
    cm=cm_of(sc[i]); t=time.perf_counter(); o=tc.plan(cm,q0[i],q1[i],planner="rrt_connect",budget_s=5.); t1=time.perf_counter()
    if not o["solved"]: continue
    ok+=1; q=shortcut(cm,np.array(o["path"]),rng,50); t2=time.perf_counter(); a.append((t1-t)*1e3); b.append((t2-t)*1e3); l.append(plen(q)/a3[int(i)])
p=lambda x:f"med {np.median(x):.0f} p95 {np.percentile(x,95):.0f} max {max(x):.0f}"
print("machine idle | RRT-Connect ms",p(a),"| + 50 shortcuts ms",p(b),"| solved",ok,"of 150 | length / APS 3 s med %.2f p90 %.2f"%(np.median(l),np.percentile(l,90)))
