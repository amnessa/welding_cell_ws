"""success of best-of-32 on ALL 655 held-out problems (timing not measured here: runs share the machine)"""
import sys,glob,numpy as np,torch; from net import *; from ev import cm_of,dense,plen
D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; G=lambda k:np.concatenate([x[k] for x in D]); q0,q1,sc,kd=[G(k).astype(float) for k in ("q0","q1","scene","kind")]
mf,steps,sh,ns=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]); c=torch.load(mf+".pt",weights_only=False); net=UNet().cuda().eval(); net.load_state_dict(c["sd"]); st=c["st"]; torch.set_grad_enabled(False); r=[]
for i in range(sh,len(q0),ns):
    cm=cm_of(sc[i]); f=lambda a:torch.tensor(a[None],device="cuda",dtype=torch.float32); cd,ln,line=prep(f(q0[i]),f(q1[i]),f(sc[i]),st)
    X=(line+sample(net,c["kind"],cd,ln,steps,32)*st["rs"][None,:,None]).transpose(1,2).cpu().numpy().astype(float); r.append((any(cm.is_valid_many(dense(p)).all() for p in X),kd[i]))
np.save(f"big_{mf}_{steps}_{sh}.npy",np.array(r,float))
