import sys,json,base64,numpy as np; sys.path.insert(0,'/home/user/Robotic-arm/shoe_tree_re/tools')
from step_check import bbox
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape, TopoDS
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
D=sys.argv[1]; meta=json.load(open(D+'_parts.json'))
out=[]
for i,(n,m,g) in enumerate(meta):
    s=TopoDS_Shape(); BRepTools.Read_s(s,f'{D}/{i:03d}.brep',BRep_Builder())
    BRepMesh_IncrementalMesh(s,0.04 if g!='core' else 0.06,False,0.12,True)
    V=[];F=[]
    ex=TopExp_Explorer(s,TopAbs_FACE)
    while ex.More():
        f=TopoDS.Face(ex.Current()); loc=TopLoc_Location(); tr=BRep_Tool.Triangulation_s(f,loc)
        if tr is not None:
            off=len(V); tf=loc.Transformation()
            for k in range(1,tr.NbNodes()+1):
                p=tr.Node(k).Transformed(tf); V.append((p.X(),p.Z(),-p.Y()))   # 显示坐标：X=x', Y=z', Z=-v
            rev=f.Orientation()==TopAbs_REVERSED
            for k in range(1,tr.NbTriangles()+1):
                a,b,c=tr.Triangle(k).Get()
                # 坐标变换 (x,z,-v) 是镜像（行列式 -1），所以绕序取反
                F.append((off+a-1,off+c-1,off+b-1) if not rev else (off+a-1,off+b-1,off+c-1))
        ex.Next()
    V=np.array(V,np.float32); F=np.array(F,np.uint32)
    b=bbox(s)
    out.append({'n':n,'m':m,'g':g,'v':base64.b64encode(V.tobytes()).decode(),'f':base64.b64encode(F.tobytes()).decode(),
                'c':[(b[0]+b[3])/2,(b[2]+b[5])/2,-(b[1]+b[4])/2]})
json.dump(out,open(sys.argv[2],'w'),ensure_ascii=False)
print(len(out), sum(len(o['v']) for o in out)/1e6,'MB')
