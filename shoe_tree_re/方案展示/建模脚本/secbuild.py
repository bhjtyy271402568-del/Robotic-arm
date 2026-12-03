import sys,json,os; sys.path.insert(0,'/home/user/Robotic-arm/shoe_tree_re/tools')
from step_check import bbox
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
src,dst=sys.argv[1],sys.argv[2]; os.makedirs(dst,exist_ok=True)
meta=json.load(open(src+'_parts.json')); out=[]
half=BRepPrimAPI_MakeBox(gp_Pnt(-600,-600,0),1200,1200,600).Shape()
for i,(n,m,g) in enumerate(meta):
    s=TopoDS_Shape(); BRepTools.Read_s(s,f'{src}/{i:03d}.brep',BRep_Builder()); b=bbox(s)
    if b[5]<=0.01: continue
    if b[2]<0: s=BRepAlgoAPI_Common(s,half).Shape()
    p=GProp_GProps(); BRepGProp.VolumeProperties_s(s,p)
    if p.Mass()<1: continue
    BRepTools.Write_s(s,f'{dst}/{len(out):03d}.brep'); out.append((n,m,g))
json.dump(out,open(dst+'_parts.json','w'),ensure_ascii=False); print(len(out))
