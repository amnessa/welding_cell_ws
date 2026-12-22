"""Pilot dataset: varied T/L-joint scenes on the table; every pair of working poses whose straight joint line is BLOCKED -> APS path.
usage: gen.py <seed> <seconds> <outfile>"""
import sys,time,pathlib,numpy as np
H=pathlib.Path(__file__).parent; sys.path[:0]=[str(H/"lib")]
import admittance_control._transit_cpp as tc
from admittance_control.collision import CollisionModel
from admittance_control.kinematics import ik_solve
from admittance_control.tool_model import load_tool_model
rng=np.random.default_rng(int(sys.argv[1])); tool=load_tool_model(); HOME=np.array([-0.34,-1.44,-1.56,-1.55,1.94,-0.86]); TZ=-0.096; W=np.array([2,2,1.5,1,1,.5])
def scene():
    L,Wd,h=rng.uniform(.15,.3),rng.uniform(.1,.2),rng.uniform(.08,.2); t=rng.uniform(.001,.012); c=np.array([rng.uniform(.4,.65),rng.uniform(-.2,.25)]); y=rng.uniform(-np.pi,np.pi); off=rng.uniform(-.35,.35)*Wd
    R=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]]); w=c+(R@np.array([0,off,0]))[:2]
    b=[dict(name="base",type="box",centre=np.array([*c,TZ+t/2]),R=R,half=np.array([L/2,Wd/2,t/2]),group="scene"),dict(name="web",type="box",centre=np.array([*w,TZ+t+h/2]),R=R,half=np.array([L/2,t/2,h/2]),group="scene")]
    return b,w,R,TZ+t,L,h,np.array([*c,np.sin(y),np.cos(y),L,Wd,h,t,off])
def pose(w,R,zt,L,h,side,view):
    if view: az=rng.uniform(-np.pi,np.pi); el=rng.uniform(np.radians(40),np.radians(80)); r=rng.uniform(.3,.45); tg=np.array([*w,zt+.03]); p=tg+r*np.array([np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)]); z=(tg-p)/r
    else: s=R@np.array([rng.uniform(-.45,.45)*L,0,0]); n=R@np.array([0,side,0]); z=-(n+np.array([0,0,1]))/np.sqrt(2); tip=np.array([*w,zt])+s-.03*z
    x=np.cross(z,rng.normal(size=3)); x/=np.linalg.norm(x); T=np.eye(4); T[:3,:3]=np.stack([x,np.cross(z,x),z],1); T[:3,3]=p if view else tip-T[:3,:3]@tool.tip_tool0
    return T
def clear(cm,a,b):
    n=int(np.ceil(np.abs(b-a).max()/.01))+1; return bool(cm.is_valid_many(a+(b-a)*np.linspace(0,1,n)[:,None]).all())
O={k:[] for k in ("q0","q1","scene","path","kind","cost","t_aps","sid")}; n=dict(sc=0,pairs=0,straight=0,unsolved=0); t0=time.perf_counter(); sid=0
while time.perf_counter()-t0<float(sys.argv[2]):
    b,w,R,zt,L,h,feat=scene(); sid+=1; n["sc"]+=1
    cm=tc.Model(CollisionModel(tool=tool,scene_boxes=b,table_z=TZ,clearance=.005).export_spec()); C=[]
    for side,view,m in ((0,True,4),(1,False,3),(-1,False,3)):
        for _ in range(m):
            for _ in range(4):
                q=ik_solve(pose(w,R,zt,L,h,side,view),HOME+rng.normal(0,.2,6),max_iter=60)
                if q is not None and cm.is_valid(q): C.append((q,0 if view else side)); break
    P=[(i,j) for i in range(len(C)) for j in range(len(C)) if i!=j]; rng.shuffle(P); k=0
    for i,j in P:
        if k>=8: break
        a,g=C[i][0],C[j][0]; g=a+(g-a+np.pi)%(2*np.pi)-np.pi; n["pairs"]+=1
        if not cm.is_valid(g): continue
        if clear(cm,a,g): n["straight"]+=1; continue
        o=tc.plan(cm,a,g,planner="aps",budget_s=.12,num_planners=2,max_budget_s=1.0)
        if not o["solved"]: n["unsolved"]+=1; k+=1; continue
        p=np.asarray(o["path"]); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0)*W,axis=1))]; u=np.linspace(0,s[-1],64)
        O["path"].append(np.stack([np.interp(u,s,p[:,d]) for d in range(6)],1).astype(np.float32)); O["q0"].append(a); O["q1"].append(g); O["scene"].append(feat); O["cost"].append(o["cost"]); O["t_aps"].append(o["time_s"]); O["sid"].append(int(sys.argv[1])*100000+sid)
        O["kind"].append(0 if C[i][1]==0 and C[j][1]==0 else (2 if C[i][1]*C[j][1]!=0 else 1)); k+=1
np.savez(sys.argv[3],**{k:np.array(v,np.float32 if k!="sid" else np.int64) for k,v in O.items()}); print(int(sys.argv[1]),len(O["q0"]),n)
