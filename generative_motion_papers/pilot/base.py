"""usage: base.py <nprob> <shard> <nshards>: the cell's planners on the SAME test problems as ev.py"""
import sys,glob,numpy as np; from ev import cm_of,plen,tc,H,W,dense
D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; G=lambda k:np.concatenate([x[k] for x in D]); q0,q1,sc,co,kd=[G(k).astype(float) for k in ("q0","q1","scene","cost","kind")]
idx=np.random.default_rng(0).permutation(len(q0))[:int(sys.argv[1])][int(sys.argv[2])::int(sys.argv[3])]; R=[]; X=[]
for i in idx:
    cm=cm_of(sc[i]); r=[i,kd[i],co[i]]
    for pl,b in (("rrt_connect",5.),("aps",.5),("aps",3.)):
        o=tc.plan(cm,q0[i],q1[i],planner=pl,budget_s=b,num_planners=4,max_budget_s=5. if pl=="aps" else 0.); r+=[o["solved"],o["time_s"]*1e3,o["cost"] if o["solved"] else np.nan]
        p=np.array(o["path"]) if o["solved"] else np.zeros((0,6)); X.append((i,pl+str(b),p))
    R.append(r)
np.save(f"base{sys.argv[2]}.npy",np.array(R,float)); import pickle; pickle.dump(X,open(f"base{sys.argv[2]}.pkl","wb"))
