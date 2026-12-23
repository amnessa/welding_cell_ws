#!/usr/bin/env python3
"""The clutter figure of the dataset report (notes/figures/weldset_clutter_examples.jpg): per scene, one
rendered view, its labels, and the scene's ten views fused by scripts/fuse_views.py, from that view's camera.

    python scripts/report_clutter_figure.py notes/figures/weldset_clutter_examples.jpg 91265b5a-0003000641 c52aa9d4-0053000171

The view shown is the one with the most clutter objects among those that show the parts and the seam well.
"""
import sys, json, pathlib, numpy as np
from PIL import Image
from scipy.ndimage import grey_dilation, binary_erosion
R=pathlib.Path(__file__).resolve().parents[1]; sys.path[:0]=[str(R/"scripts"),str(R)]
from fuse_views import fuse
def best_view(sd):
    best=None
    for k in range(10):
        v=sd/f"views/{k}"; mc=np.array(Image.open(v/"mask_clutter.png")); mo=np.array(Image.open(v/"mask_object.png")); ms=np.array(Image.open(v/"mask_seam.png"))
        n=len([i for i in np.unique(mc) if i and (mc==i).sum()>1500]); w=((mo>0)&(mo<40)).mean(); sc=n+(8*min(w,.15)/.15)+4*min((ms>0).mean()/.002,1)
        if best is None or sc>best[0]: best=(sc,k,n)
    return best
def panel(sd,k):
    v=sd/f"views/{k}"; g=lambda n: np.array(Image.open(v/n))
    rgb,mo,mc,ms,mt=g("rgb.png")[...,:3],g("mask_object.png"),g("mask_clutter.png"),g("mask_seam.png"),g("mask_tack.png")
    lab=(rgb.mean(-1,keepdims=True)*0.45+70).repeat(3,-1)
    for i,c in ((1,(42,120,214)),(2,(134,182,239))): lab[mo==i]=0.35*lab[mo==i]+0.65*np.array(c)
    ids=[i for i in np.unique(mc) if i]
    for i in ids: lab[mc==i]=0.4*lab[mc==i]+0.6*np.array((235,161,0) if i%2 else (201,133,0)); e=(mc==i)&~binary_erosion(mc==i,iterations=2); lab[e]=(90,60,0)
    d=lambda m,s: grey_dilation(m,size=(s,s)); lab[d(ms,5)>0]=(0,200,60); lab[d(mt,7)>0]=(225,30,30)
    return rgb,lab.clip(0,255).astype(np.uint8),len(ids)
def fused(sd,k,W=1280,H=720):
    f=fuse(sd,rendered=False,voxel_mm=1.0); m=json.loads((sd/f"views/{k}/view.json").read_text()); K,T=np.array(m["K"]),np.array(m["T_world_cam"])
    p=(f["xyz"]-T[:3,3])@T[:3,:3]; ok=p[:,2]>50; p,c,s=p[ok],f["rgb"][ok].copy(),f["seam"][ok]; c[s>0]=(0,200,60)
    u=(p[:,:2]/p[:,2:]*[K[0,0],K[1,1]]+[K[0,2],K[1,2]]).astype(int); img=np.full((H,W,3),255,np.uint8); o=np.argsort(-p[:,2])
    for dx in range(-1,2):
        for dy in range(-1,2):
            x,y=u[o,0]+dx,u[o,1]+dy; q=(x>=0)&(x<W)&(y>=0)&(y<H); img[y[q],x[q]]=c[o][q]
    return img,len(f["xyz"])
if __name__=="__main__":
    rows=[]
    for sid in sys.argv[2:]:
        sd=next((R/"out/train_v1").glob(f"*/{sid}")); sc,k,n=best_view(sd); a,b,nc=panel(sd,k); c,N=fused(sd,k); print(sid,"view",k,"clutter in view",nc,"fused points",N)
        rows.append(np.hstack([a,np.full((720,12,3),255,np.uint8),b,np.full((720,12,3),255,np.uint8),c]))
    im=np.vstack([x for r in rows for x in (r,np.full((12,r.shape[1],3),255,np.uint8))][:-1]); Image.fromarray(im).resize((im.shape[1]//2,im.shape[0]//2),Image.LANCZOS).save(sys.argv[1],quality=88); print(im.shape)
