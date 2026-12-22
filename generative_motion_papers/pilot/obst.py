"""An extra 10 cm box the network is NOT told about, put on the label path of each test problem (start and goal stay free).
How often does one of N candidates still pass, and how often does the cell's APS (0.5 s) find a way?  usage: obst.py <nprob> <model>"""
import sys,glob,numpy as np,torch; from net import *; from ev import plen,dense,tc,W,TZ,tool,CollisionModel
D=[np.load(f) for f in sorted(glob.glob("test?.npz"))]; G=lambda k:np.concatenate([x[k] for x in D]); q0,q1,sc,P=[G(k).astype(float) for k in ("q0","q1","scene","path")]
def boxes(f):
    cx,cy,s,c,L,Wd,h,t,off=[float(v) for v in f]; R=np.array([[c,-s,0],[s,c,0],[0,0,1]]); w=np.array([cx,cy])+(R@np.array([0,off,0]))[:2]
    return [dict(name="base",type="box",centre=np.array([cx,cy,TZ+t/2]),R=R,half=np.array([L/2,Wd/2,t/2]),group="scene"),dict(name="web",type="box",centre=np.array([*w,TZ+t+h/2]),R=R,half=np.array([L/2,t/2,h/2]),group="scene")]
M=lambda b:tc.Model(CollisionModel(tool=tool,scene_boxes=b,table_z=TZ,clearance=.005).export_spec())
c=torch.load(sys.argv[2],weights_only=False); net=UNet().cuda().eval(); net.load_state_dict(c["sd"]); st=c["st"]; torch.set_grad_enabled(False); r={32:[],256:[]}; a=[]
for i in np.random.default_rng(1).permutation(len(q0)):
    if len(a)>=int(sys.argv[1]): break
    b=boxes(sc[i]); cm=M(b); T=cm.frames(P[i][32])[-1]; tip=T[:3,:3]@tool.tip_tool0+T[:3,3]
    m=M(b+[dict(name="extra",type="box",centre=tip,R=np.eye(3),half=np.full(3,.05),group="scene")])
    if not(m.is_valid(q0[i]) and m.is_valid(q1[i])) or m.is_valid_many(dense(P[i])).all(): continue
    f=lambda x:torch.tensor(x[None],device="cuda",dtype=torch.float32); cd,ln,line=prep(f(q0[i]),f(q1[i]),f(sc[i]),st)
    for n in r: X=(line+sample(net,"flow",cd,ln,5,n)*st["rs"][None,:,None]).transpose(1,2).cpu().numpy().astype(float); r[n].append(any(m.is_valid_many(dense(p)).all() for p in X))
    a.append(tc.plan(m,q0[i],q1[i],planner="aps",budget_s=.5,num_planners=4,max_budget_s=3.)["solved"])
print("problems",len(a),{f"flow best of {n}":round(float(np.mean(v)),3) for n,v in r.items()},"APS 0.5-3 s",np.mean(a))
