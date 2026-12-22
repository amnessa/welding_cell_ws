"""usage: relabel.py <in.npz> <out.npz> [attempts]  random shortcutting of the labels, every edge checked at 0.01 rad"""
import sys,time,numpy as np; from ev import cm_of,plen,dense,W
def shortcut(cm,p,rng,n):
    p=[*p]
    for _ in range(n):
        A=np.array(p); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(A,axis=0)*W,axis=1))]; a,b=np.sort(rng.uniform(0,s[-1],2))
        i=min(np.searchsorted(s,a,"right")-1,len(p)-2); j=min(np.searchsorted(s,b,"right")-1,len(p)-2)
        if i==j or b-a<.05: continue
        qa=A[i]+(A[i+1]-A[i])*(a-s[i])/(s[i+1]-s[i]+1e-12); qb=A[j]+(A[j+1]-A[j])*(b-s[j])/(s[j+1]-s[j]+1e-12)
        if np.linalg.norm((qb-qa)*W)<b-a-1e-3 and cm.is_valid_many(dense(np.stack([qa,qb]))).all(): p=[*A[:i+1],qa,qb,*A[j+1:]]
    return np.array(p)
def resample(p,n=64):
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0)*W,axis=1))]; u=np.linspace(0,s[-1],n); return np.stack([np.interp(u,s,p[:,d]) for d in range(6)],1)
if __name__=="__main__":
    d=dict(np.load(sys.argv[1])); n=int(sys.argv[3]) if len(sys.argv)>3 else 150; rng=np.random.default_rng(0); t0=time.time(); L0=[];L1=[];keep=0; last=None
    lim=int(sys.argv[4]) if len(sys.argv)>4 else 10**9
    for k in range(min(len(d["path"]),lim)):
        if last is None or d["sid"][k]!=last: cm=cm_of(d["scene"][k]); last=d["sid"][k]
        p=d["path"][k].astype(float); q=resample(shortcut(cm,p,rng,n)); L0.append(plen(p))
        if cm.is_valid_many(dense(q)).all() and plen(q)<plen(p): d["path"][k]=q; keep+=1
        L1.append(plen(d["path"][k].astype(float))); d["cost"][k]=L1[-1]
    np.savez(sys.argv[2],**d); print(sys.argv[1],f"{len(L0)} paths, {(time.time()-t0)/len(L0)*1e3:.0f} ms each, improved {keep/len(L0):.2f}, length med {np.median(L0):.2f} -> {np.median(L1):.2f}")
