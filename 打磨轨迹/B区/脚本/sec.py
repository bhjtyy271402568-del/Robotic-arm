import numpy as np, json
from scipy.ndimage import gaussian_filter1d
d=np.load('mesh.npz'); V=d['V'];F=d['F']; outer=np.load('outer.npy')
XW=990.0; CX=857.1+45
P=V[F]
def section(z):
    s=P[:,:,2]-z; pts=[]
    m=outer&(np.sign(s).max(1)>0)&(np.sign(s).min(1)<0)
    for tri,ss in zip(P[m],s[m]):
        q=[]
        for i,j in ((0,1),(1,2),(2,0)):
            if ss[i]*ss[j]<0: t=ss[i]/(ss[i]-ss[j]); q.append(tri[i]+t*(tri[j]-tri[i]))
        pts+=q
    p=np.array(pts); p=p[p[:,0]<XW]
    phi=np.arctan2(p[:,1],CX-p[:,0]); o=np.argsort(phi); p=p[o]
    # 去重 + 等弧长重采样
    dd=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1))]
    keep=np.r_[True,np.diff(dd)>0.05]; p=p[keep]; dd=dd[keep]
    L=dd[-1]; s2=np.arange(0,L,0.5)
    xy=np.c_[np.interp(s2,dd,p[:,0]),np.interp(s2,dd,p[:,1])]
    xy=np.c_[gaussian_filter1d(xy[:,0],4),gaussian_filter1d(xy[:,1],4)]
    # 曲率半径（6 mm 弦）
    k=12; a=xy[:-2*k];b=xy[k:-k];c=xy[2*k:]
    ab=np.linalg.norm(b-a,axis=1);bc=np.linalg.norm(c-b,axis=1);ca=np.linalg.norm(a-c,axis=1)
    u=b-a;w=c-a;area=np.abs(u[:,0]*w[:,1]-u[:,1]*w[:,0])/2; R=ab*bc*ca/(4*area+1e-9)
    return L,xy,R,s2[k:-k]
out={}
print(' Z    行长(mm)  最小水平半径(mm)  位置')
for z in range(215,300,10):
    L,xy,R,ss=section(z); i=np.argmin(R)
    print('%d   %6.1f      %5.1f         X=%.0f Y=%.0f'%(z,L,R[i],xy[k:=12][0] if False else xy[i+12,0],xy[i+12,1]))
    out[z]={'L':L,'Rmin':float(R[i])}
json.dump(out,open('sec.json','w'))
