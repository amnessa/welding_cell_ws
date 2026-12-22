"""usage: ev.py <nprob> <models...>  success / latency / path length on held-out scenes"""
import sys,time,glob,pathlib,numpy as np,torch; from net import *
H=pathlib.Path(__file__).parent; sys.path[:0]=[str(H/"lib")]
import admittance_control._transit_cpp as tc
from admittance_control.collision import CollisionModel
from admittance_control.tool_model import load_tool_model
tool=load_tool_model(); W=np.array([2,2,1.5,1,1,.5]); TZ=-.096
def cm_of(f):
    cx,cy,s,c,L,Wd,h,t,off=[float(v) for v in f]; R=np.array([[c,-s,0],[s,c,0],[0,0,1]]); w=np.array([cx,cy])+(R@np.array([0,off,0]))[:2]
    b=[dict(name="base",type="box",centre=np.array([cx,cy,TZ+t/2]),R=R,half=np.array([L/2,Wd/2,t/2]),group="scene"),dict(name="web",type="box",centre=np.array([*w,TZ+t+h/2]),R=R,half=np.array([L/2,t/2,h/2]),group="scene")]
    return tc.Model(CollisionModel(tool=tool,scene_boxes=b,table_z=TZ,clearance=.005).export_spec())
def dense(p): # every joint <= 0.01 rad between checked samples
    n=np.maximum(1,np.ceil(np.abs(np.diff(p,axis=0)).max(1)/.01)).astype(int); return np.concatenate([p[i]+(p[i+1]-p[i])*(np.arange(k)/k)[:,None] for i,k in enumerate(n)]+[p[-1:]])
plen=lambda p:np.linalg.norm(np.diff(p,axis=0)*W,axis=1).sum()
if __name__=="__main__":
    D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; G=lambda k:np.concatenate([x[k] for x in D]); q0,q1,sc,co,kd=G("q0"),G("q1"),G("scene"),G("cost"),G("kind"); idx=np.random.default_rng(0).permutation(len(q0))[:int(sys.argv[1])]; print("test problems",len(idx),"of",len(q0),"kinds",np.bincount(kd[idx].astype(int)))
    B=np.concatenate([np.load(f"base{k}.npy") for k in range(3)]); a3={int(r[0]):r[11] for r in B}
    for mf in sys.argv[2:]:
        c=torch.load(mf,weights_only=False); net=UNet().cuda().eval(); net.load_state_dict(c["sd"]); st=c["st"]; kind=c["kind"]; torch.set_grad_enabled(False)
        for steps,n in {"flow":[(1,32),(2,32),(5,32),(10,32),(5,1),(5,128)],"diff":[(5,32),(15,32)],"reg":[(1,1)]}[kind]:
            tn,tt,ok,val,ratio,nchk=[],[],[],[],[],[]; save=[]
            for w_,i in enumerate(np.r_[idx[:5],idx]):
                cm=cm_of(sc[i]); f=lambda a:torch.tensor(a[None],device="cuda",dtype=torch.float32); torch.cuda.synchronize(); t0=time.perf_counter()
                cd,ln,line=prep(f(q0[i]),f(q1[i]),f(sc[i]),st); r=sample(net,kind,cd,ln,steps,n)*st["rs"][None,:,None]; X=(line+r).transpose(1,2).cpu().numpy().astype(float); t1=time.perf_counter()
                l=[plen(p) for p in X]; best=None; k=0
                for j in np.argsort(l):
                    k+=1
                    if cm.is_valid_many(dense(X[j])).all(): best=j; break
                t2=time.perf_counter()
                if w_<5: continue
                tn.append((t1-t0)*1e3); tt.append((t2-t0)*1e3); ok.append(best is not None); nchk.append(k); val.append(np.mean([cm.is_valid_many(dense(p)).all() for p in X]) if n<=32 else np.nan)
                if best is not None: ratio.append(l[best]/a3.get(int(i),np.nan)); save.append((i,X[best]))
            print(f"{mf:12s} passes {steps:2d} cand {n:3d} | success {np.mean(ok):.3f} | single-candidate valid {np.nanmean(val):.3f} | net ms med {np.median(tn):.1f} | net+check ms med {np.median(tt):.1f} p95 {np.percentile(tt,95):.1f} max {np.max(tt):.1f} | length / APS 3 s: med {np.nanmedian(ratio):.2f} p90 {np.nanpercentile(ratio,90):.2f} | median candidates checked {np.median(nchk):.0f}",flush=True)
            if (steps,n) in ((5,32),(1,1),(15,32)): np.savez(f"out_{mf[:-3]}_{steps}_{n}.npz",i=[s[0] for s in save],X=np.array([s[1] for s in save]))
