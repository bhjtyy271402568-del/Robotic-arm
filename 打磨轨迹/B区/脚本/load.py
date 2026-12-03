import sys,numpy as np; sys.path.insert(0,'/home/user/Robotic-arm/shoe_tree_re/tools')
from step_check import load_parts,bbox
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
parts=load_parts(sys.argv[1]); print(len(parts),[n for n,_ in parts])
V=[];F=[]
for n,s in parts:
    print(n,[round(v,1) for v in bbox(s)])
    BRepMesh_IncrementalMesh(s,0.15,False,0.2,True)
    ex=TopExp_Explorer(s,TopAbs_FACE)
    while ex.More():
        f=TopoDS.Face(ex.Current()); loc=TopLoc_Location(); tr=BRep_Tool.Triangulation_s(f,loc)
        if tr is not None:
            off=len(V); t=loc.Transformation()
            for k in range(1,tr.NbNodes()+1):
                p=tr.Node(k).Transformed(t); V.append((p.X(),p.Y(),p.Z()))
            rev=f.Orientation()==TopAbs_REVERSED
            for k in range(1,tr.NbTriangles()+1):
                a,b,c=tr.Triangle(k).Get(); F.append((off+a-1,off+(c if rev else b)-1,off+(b if rev else c)-1))
        ex.Next()
V=np.array(V);F=np.array(F)
E=np.c_[V[:,1]+915,160-V[:,0],V[:,2]+157]     # ENCY 坐标
np.savez(sys.argv[2],V=E,F=F)
print('verts',len(E),'tris',len(F)); print('ENCY bbox',E.min(0).round(1),E.max(0).round(1))
