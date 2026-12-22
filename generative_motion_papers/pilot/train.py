"""usage: train.py <flow|diff|reg> <seconds> <out.pt> <npz...>"""
import sys,time,torch,numpy as np,copy; from net import *
kind,T,out,files=sys.argv[1],float(sys.argv[2]),sys.argv[3],sys.argv[4:]; torch.manual_seed(0); d="cuda"; torch.set_float32_matmul_precision("high")
D=[np.load(f) for f in files]; g=lambda k:torch.tensor(np.concatenate([x[k] for x in D if len(x["q0"])]),device=d,dtype=torch.float32)
q0,q1,sc,P=g("q0"),g("q1"),g("scene"),g("path").transpose(1,2)
q0,q1,sc,P=torch.cat([q0,q1]),torch.cat([q1,q0]),torch.cat([sc,sc]),torch.cat([P,P.flip(2)])   # a path is also valid backwards
st=dict(qm=q0.mean(0),qs=q0.std(0),ds=(q1-q0).std(0),sm=sc.mean(0),ss=sc.std(0)); cond,ln,line=prep(q0,q1,sc,st); R=P-line; st["rs"]=R.std((0,2)); R=R/st["rs"][None,:,None]
net=UNet().to(d); ema=copy.deepcopy(net); opt=torch.optim.AdamW(net.parameters(),1e-3,weight_decay=1e-4); B=512; m=torch.ones(64,device=d); m[0]=m[-1]=0; t0=time.time(); k=0; L=0; ab=ABAR.to(d).clamp(1e-4,1); N=len(R)
while time.time()-t0<T:
    f=(time.time()-t0)/T
    for gp in opt.param_groups: gp["lr"]=1e-3*min(1,(k+1)/300)*(0.5*(1+math.cos(math.pi*f))*.98+.02)
    i=torch.randint(0,N,(B,),device=d); x1=R[i]; z=torch.randn_like(x1)
    with torch.autocast(d,dtype=torch.bfloat16):
        if kind=="flow": t=torch.sigmoid(torch.randn(B,device=d)); xt=(1-t)[:,None,None]*z+t[:,None,None]*x1; loss=((net(xt,t,cond[i],ln[i])-(x1-z))**2*m).mean()
        elif kind=="diff": j=torch.randint(0,100,(B,),device=d); a=ab[j][:,None,None]; loss=((net(a.sqrt()*x1+(1-a).sqrt()*z,j/100,cond[i],ln[i])-z)**2*m).mean()
        else: loss=((net(torch.zeros_like(x1),torch.zeros(B,device=d),cond[i],ln[i])-x1)**2*m).mean()
    opt.zero_grad(set_to_none=True); loss.backward(); torch.nn.utils.clip_grad_norm_(net.parameters(),1.); opt.step(); k+=1; L+=loss.item() if k%50==0 else 0
    with torch.no_grad():
        for p,q in zip(ema.parameters(),net.parameters()): p.lerp_(q,1-min(.999,k/(k+50)))
    if k%2000==0: print(kind,k,f"{time.time()-t0:.0f}s loss {L/40:.4f}",flush=True); L=0
torch.save(dict(sd=ema.state_dict(),st=st,kind=kind,steps=k,n=N//2),out); print(kind,"steps",k,"paths",N//2,"epochs %.0f"%(k*B/N),"params %.1fM"%(sum(p.numel() for p in net.parameters())/1e6),"mem %.1f GB"%(torch.cuda.max_memory_allocated()/1e9))
