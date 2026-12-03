import numpy as np, json
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
d=np.load('mesh.npz'); V=d['V'];F=d['F']; outer=np.load('outer.npy')
XW=990.0; A_EDGE=5.0; STEP=6.0
C=V[F].mean(1)
reg=outer&(C[:,2]>211)&(C[:,2]<300)&(C[:,0]<XW+3)
RF=F[reg]
# 区域边界
E=np.sort(np.r_[RF[:,[0,1]],RF[:,[1,2]],RF[:,[2,0]]],axis=1)
u,cnt=np.unique(E,axis=0,return_counts=True); bnd=u[cnt==1]
bv=np.unique(bnd); bp=V[bv]
top=bv[bp[:,2]>288.0]; waist=bv[bp[:,0]>XW-4]; low=np.setdiff1d(bv,np.r_[top,waist])
# 图距离
ii=np.r_[E[:,0],E[:,1]]; jj=np.r_[E[:,1],E[:,0]]; w=np.linalg.norm(V[ii]-V[jj],axis=1)
G=coo_matrix((w,(ii,jj)),shape=(len(V),len(V))).tocsr()
d_top=dijkstra(G,indices=top,min_only=True)*0.95     # 边图距离偏长，按约 5% 修正
d_low=dijkstra(G,indices=low,min_only=True)*0.95
def iso(field,level,mask_fn=None):
    segs=[]
    f=field[RF]
    for tri,fv in zip(RF,f):
        if not np.isfinite(fv).all(): continue
        s=fv-level
        if s.max()<=0 or s.min()>=0: continue
        q=[]
        for i,j in ((0,1),(1,2),(2,0)):
            if s[i]*s[j]<0:
                t=s[i]/(s[i]-s[j]); q.append(V[tri[i]]+t*(V[tri[j]]-V[tri[i]]))
        if len(q)==2: segs.append(q)
    return np.array(segs)
def interp_field(field,pts):
    # 最近顶点近似
    from scipy.spatial import cKDTree
    t=cKDTree(V[np.unique(RF)]); idx=np.unique(RF)[t.query(pts)[1]]; return field[idx]
rows=[]; k=0
while True:
    lv=A_EDGE+k*STEP
    sg=iso(d_top,lv)
    if len(sg)==0: break
    mid=sg.mean(1); keep=interp_field(d_low,mid)>=A_EDGE
    rows.append({'level':lv,'segs':sg[keep].tolist()})
    k+=1
edge=iso(d_low,A_EDGE); mid=edge.mean(1); edge=edge[interp_field(d_top,mid)>=A_EDGE]
# 台阶线（Z≈268）
json.dump({'rows':rows,'edge':edge.tolist()},open('plan.json','w'))
L=sum(np.linalg.norm(np.array(r['segs'])[:,1]-np.array(r['segs'])[:,0],axis=1).sum() for r in rows if r['segs'])
Le=np.linalg.norm(edge[:,1]-edge[:,0],axis=1).sum()
print('行数',sum(1 for r in rows if r['segs']),'行总长 %.0f mm  收边一圈 %.0f mm'%(L,Le))
print('上沿到下沿的最大曲面距离 %.0f mm'%np.nanmax(np.where(np.isfinite(d_top[np.unique(RF)]),d_top[np.unique(RF)],np.nan)))
np.savez('fields.npz',d_top=d_top,d_low=d_low,RF=RF)
