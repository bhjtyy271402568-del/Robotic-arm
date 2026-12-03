import numpy as np, json
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter1d
d=np.load('mesh.npz'); V=d['V'];F=d['F']; f=np.load('fields.npz'); d_low=f['d_low']; d_top=f['d_top']; RF=f['RF']
A_EDGE=5.0; XW=990.0
P=V[RF]; RV=np.unique(RF); tree=cKDTree(V[RV])
def field_at(fld,pts): return fld[RV[tree.query(pts)[1]]]
def chain(segs,tol=0.05):
    segs=[list(map(tuple,np.round(s,4))) for s in segs]; ends={}
    for i,(a,b) in enumerate(segs): ends.setdefault(a,[]).append(i); ends.setdefault(b,[]).append(i)
    used=set(); lines=[]
    for i in range(len(segs)):
        if i in used: continue
        used.add(i); a,b=segs[i]; L=[a,b]
        for side in (0,1):
            while True:
                p=L[-1] if side==0 else L[0]; nxt=[j for j in ends.get(p,[]) if j not in used]
                if not nxt: break
                j=nxt[0]; used.add(j); q=segs[j][1] if segs[j][0]==p else segs[j][0]
                if side==0: L.append(q)
                else: L.insert(0,q)
        lines.append(np.array(L))
    return lines
def zslice(z):
    s=P[:,:,2]-z; m=(s.max(1)>0)&(s.min(1)<0); segs=[]
    for tri,ss in zip(P[m],s[m]):
        q=[]
        for i,j in ((0,1),(1,2),(2,0)):
            if ss[i]*ss[j]<0: t=ss[i]/(ss[i]-ss[j]); q.append(tri[i]+t*(tri[j]-tri[i]))
        if len(q)==2: segs.append(q)
    return segs
def clip_smooth(lines,keepfn,sig=2):
    out=[]
    for L in lines:
        if len(L)<3: continue
        ok=keepfn(L); # 连续保留段
        i=0
        while i<len(L):
            if not ok[i]: i+=1; continue
            j=i
            while j<len(L) and ok[j]: j+=1
            seg=L[i:j]
            if len(seg)>8 and np.linalg.norm(np.diff(seg,axis=0),axis=1).sum()>=30:
                dd=np.r_[0,np.cumsum(np.linalg.norm(np.diff(seg,axis=0),axis=1))]
                if dd[-1]>15:
                    s2=np.arange(0,dd[-1],1.0); sm=np.c_[[gaussian_filter1d(np.interp(s2,dd,seg[:,k]),sig,mode='nearest') for k in range(3)]].T
                    out.append(sm)
            i=j
    return out
levels=[293,288,283,278,273, 263,258,253,248,243,238,233,228,223,218]
rows=[]
for z in levels:
    ls=chain(zslice(z)); ls=clip_smooth(ls,lambda L: (field_at(d_low,L)>=A_EDGE)&(L[:,0]<XW-1))
    for L in ls: rows.append({'z':z,'p':L.tolist()})
# 收边：沿下沿内偏 A_EDGE
segs=[]
fv=d_low[RF]
for tri,v in zip(RF,fv):
    s=v-A_EDGE
    if not np.isfinite(v).all() or s.max()<=0 or s.min()>=0: continue
    q=[]
    for i,j in ((0,1),(1,2),(2,0)):
        if s[i]*s[j]<0: t=s[i]/(s[i]-s[j]); q.append(V[tri[i]]+t*(V[tri[j]]-V[tri[i]]))
    if len(q)==2: segs.append(q)
edge=clip_smooth(chain(segs),lambda L:(field_at(d_top,L)>=A_EDGE)&(L[:,0]<XW-1),sig=6)
ridge=[L for L in clip_smooth(chain(zslice(268.5)),lambda L: L[:,0]<XW-1)]
json.dump({'rows':rows,'edge':[e.tolist() for e in edge],'ridge':[r.tolist() for r in ridge]},open('plan2.json','w'))
tl=lambda L: np.linalg.norm(np.diff(np.array(L),axis=0),axis=1).sum()
print('行（段）数',len(rows),'总长 %.0f mm'%sum(tl(r['p']) for r in rows),' 收边 %.0f mm'%sum(tl(e) for e in edge))
for z in levels:
    ls=[r for r in rows if r['z']==z]; print(z,'段数',len(ls),'长 %s'%[round(tl(r['p'])) for r in ls])
