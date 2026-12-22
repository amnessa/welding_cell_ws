"""motion time (MoveIt TOTG) of every method on the problems ALL methods solved; limits as in tack_marking_node"""
import sys,pickle,glob,subprocess,numpy as np
from ev import plen,W
S={}
for f in glob.glob("base?.pkl"):
    for i,n,p in pickle.load(open(f,"rb")):
        if len(p): S.setdefault({"rrt_connect5.0":"RRT-Connect","aps0.5":"APS 0.5 s","aps3.0":"APS 3 s"}[n],{})[int(i)]=p
for f in glob.glob("out_*.npz"):
    d=np.load(f,allow_pickle=True); S[f[4:-4]]={int(i):np.asarray(x,float) for i,x in zip(d["i"],d["X"])}
common=sorted(set.intersection(*[set(v) for v in S.values()])); print("problems solved by all methods:",len(common))
base=None
for n,v in sorted(S.items()):
    o=[]
    for lim in (("0.3","0.5"),("1.0","1.5")):
        T=[]
        with open("t.txt","w") as g:
            for i in common:
                p=v[i]; p=p[np.linspace(0,len(p)-1,32).round().astype(int)] if len(p)==64 else p; g.write(f"{len(p)}\n"+"\n".join(" ".join(f"{x:.9g}" for x in q) for q in p)+"\n")
        o.append(subprocess.run(["../bench/build/totgbench","t.txt",*lim,"0.02"],capture_output=True,text=True).stdout.strip().split("|"))
    print(f"{n:14s} length med {np.median([plen(v[i]) for i in common]):.2f} | {o[0][1].strip()} |{o[0][2]} (0.3/0.5) |{o[1][2]} (1.0/1.5) |{o[0][0]}")
