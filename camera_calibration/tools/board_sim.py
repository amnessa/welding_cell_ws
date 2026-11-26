"""Which board recovers a known camera best? Corner-level simulation: project each board's
inner corners through a camera that differs from the factory one, add pixel noise, calibrate
starting from the factory values, and compare with the truth."""
import numpy as np, cv2
W,H=1280,720
K_fac=np.array([[919.469,0,650.852],[0,918.938,350.620],[0,0,1.]])
K_true=K_fac.copy(); K_true[0,0]*=1.004; K_true[1,1]*=1.004; K_true[0,2]+=4.0; K_true[1,2]-=3.0
D_true=np.array([0.10,-0.22,0,0,0.])
FLAGS=cv2.CALIB_FIX_K3|cv2.CALIB_ZERO_TANGENT_DIST|cv2.CALIB_USE_INTRINSIC_GUESS       # the solver's radial_k1k2 model
def corners(nx,ny,sq): return np.array([[(i+1)*sq,(j+1)*sq,0] for j in range(ny-1) for i in range(nx-1)],np.float32)
def run(nx,ny,sq,n_views,rng,noise=0.15,scale_err=0.0):
    obj=corners(nx,ny,sq); c=np.array([nx*sq/2,ny*sq/2,0])
    O=[];I=[]
    tries=0
    while len(O)<n_views and tries<4000:
        tries+=1
        dist=rng.uniform(0.30,0.60); tilt=np.radians(rng.uniform(20,40)); az=rng.uniform(0,2*np.pi); roll=rng.uniform(0,2*np.pi)
        ax=np.array([np.cos(az),np.sin(az),0])*tilt
        R=cv2.Rodrigues(ax)[0]@cv2.Rodrigues(np.array([0,0,roll]))[0]
        # aim the board centre at a random image position
        u=rng.uniform(0.12*W,0.88*W); v=rng.uniform(0.12*H,0.88*H)
        ray=np.linalg.inv(K_true)@np.array([u,v,1.]); t=ray/np.linalg.norm(ray)*dist-R@c
        p,_=cv2.projectPoints(obj,cv2.Rodrigues(R)[0],t,K_true,D_true); p=p.reshape(-1,2)
        ok=(p[:,0]>8)&(p[:,0]<W-8)&(p[:,1]>8)&(p[:,1]<H-8)
        if ok.sum()<max(6,0.5*len(obj)): continue
        O.append((obj[ok]*(1+scale_err)).astype(np.float32)); I.append((p[ok]+rng.normal(0,noise,(ok.sum(),2))).astype(np.float32))
    rms,K,D,_,_=cv2.calibrateCamera(O,I,(W,H),K_fac.copy(),np.zeros(5),flags=FLAGS)
    return 100*(K[0,0]/K_true[0,0]-1), np.hypot(K[0,2]-K_true[0,2],K[1,2]-K_true[1,2]), D.ravel()[0]-D_true[0], rms
boards=[('4x4, 30 mm (120x120)',4,4,0.030),('7x5, 35 mm (245x175)',7,5,0.035),('6x5, 35 mm (210x175)',6,5,0.035),('6x6, 35 mm (210x210)',6,6,0.035),('6x6, 33 mm (198x198)',6,6,0.033)]
rng=np.random.default_rng(1)
print(f'{"board":24s} corners  focal error %: mean, spread    principal point px    k1 error')
for name,nx,ny,sq in boards:
    r=np.array([run(nx,ny,sq,40,rng) for _ in range(40)])
    print(f'{name:24s} {(nx-1)*(ny-1):5d}    {r[:,0].mean():+.3f}, sd {r[:,0].std():.3f}             {np.median(r[:,1]):.2f}              {np.abs(r[:,2]).mean():.3f}')
