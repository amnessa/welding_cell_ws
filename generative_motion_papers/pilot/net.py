import torch,torch.nn as nn,torch.nn.functional as F,math
class Res(nn.Module):
    def __init__(s,i,o,c): super().__init__(); s.a=nn.Sequential(nn.Conv1d(i,o,5,padding=2),nn.GroupNorm(8,o),nn.Mish()); s.b=nn.Sequential(nn.Conv1d(o,o,5,padding=2),nn.GroupNorm(8,o),nn.Mish()); s.c=nn.Linear(c,2*o); s.r=nn.Conv1d(i,o,1) if i!=o else nn.Identity()
    def forward(s,x,c): h=s.a(x); g,b=s.c(c)[...,None].chunk(2,1); return s.b(h*(1+g)+b)+s.r(x)
class UNet(nn.Module):
    """in: noisy residual (6) + straight-line joints (6); cond: t, q0, dq, scene(9)"""
    def __init__(s,w=(64,128,256),c=256,nc=21):
        super().__init__(); ch=(12,)+w; s.d=nn.ModuleList(nn.ModuleList([Res(ch[i],ch[i+1],c),Res(ch[i+1],ch[i+1],c)]) for i in range(3)); s.m=nn.ModuleList([Res(w[-1],w[-1],c) for _ in range(2)])
        s.u=nn.ModuleList(nn.ModuleList([Res(2*w[i],w[max(i-1,0)],c),Res(w[max(i-1,0)],w[max(i-1,0)],c)]) for i in (2,1,0)); s.o=nn.Conv1d(w[0],6,1)
        s.t=nn.Sequential(nn.Linear(32+nc,512),nn.Mish(),nn.Linear(512,c),nn.Mish(),nn.Linear(c,c)); s.register_buffer("f",torch.exp(torch.linspace(0,math.log(1000),16)))
    def forward(s,x,t,cond,line):
        e=t[:,None]*s.f; c=s.t(torch.cat([e.sin(),e.cos(),cond],1)); x=torch.cat([x,line],1); sk=[]
        for i,(a,b) in enumerate(s.d): x=b(a(x,c),c); sk.append(x); x=F.avg_pool1d(x,2) if i<2 else x
        for m in s.m: x=m(x,c)
        for a,b in s.u:
            y=sk.pop(); x=F.interpolate(x,size=y.shape[-1]) if x.shape[-1]!=y.shape[-1] else x; x=b(a(torch.cat([x,y],1),c),c)
        return s.o(x)
def prep(q0,q1,scene,st):
    s=torch.linspace(0,1,64,device=q0.device); line=q0[...,None]+(q1-q0)[...,None]*s
    return torch.cat([(q0-st["qm"])/st["qs"],(q1-q0)/st["ds"],(scene-st["sm"])/st["ss"]],1),(line-st["qm"][None,:,None])/st["qs"][None,:,None],line
ABAR=torch.cos((torch.linspace(0,1,101)+.008)/1.008*math.pi/2)**2
@torch.no_grad()
def sample(net,kind,cond,line,steps,n):
    """cond,line of ONE problem -> n residuals (normalised)"""
    c=cond.expand(n,-1); l=line.expand(n,-1,-1); x=torch.randn(n,6,64,device=c.device); m=torch.ones(64,device=c.device); m[0]=m[-1]=0
    if kind=="reg": return net(torch.zeros_like(x[:1]),torch.zeros(1,device=c.device),cond,line)*m
    if kind=="flow":
        for k in range(steps): x=x+net(x,torch.full((n,),k/steps,device=c.device),c,l)/steps
        return x*m
    ab=ABAR.to(c.device).clamp(1e-4,1); ts=torch.linspace(99,0,steps+1).round().long()
    for k in range(steps):
        a,b=ab[ts[k]],ab[ts[k+1]]; e=net(x,torch.full((n,),ts[k].item()/100,device=c.device),c,l); x0=((x-(1-a).sqrt()*e)/a.sqrt()).clamp(-6,6); x=b.sqrt()*x0+(1-b).sqrt()*e if k<steps-1 else x0
    return x*m
