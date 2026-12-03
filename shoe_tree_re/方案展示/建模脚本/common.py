import sys, math; sys.path.insert(0,'/home/user/Robotic-arm/shoe_tree_re/tools')
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.gp import gp_Trsf, gp_Ax1, gp_Pnt, gp_Dir, gp_Vec
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
D='/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/pres/brep'
P0=(3.658,53.808); TH=math.atan2(0.105,0.995)
def T():
    r=gp_Trsf(); r.SetRotation(gp_Ax1(gp_Pnt(P0[0],P0[1],0),gp_Dir(0,0,1)),TH)
    t=gp_Trsf(); t.SetTranslation(gp_Vec(-P0[0],-P0[1],0)); return t.Multiplied(r)
def load():
    names=open(D+'/names.txt').read().split('\n'); out=[]
    tr=T()
    for i,n in enumerate(names):
        s=TopoDS_Shape(); BRepTools.Read_s(s,f'{D}/{i:02d}.brep',BRep_Builder())
        out.append((n,BRepBuilderAPI_Transform(s,tr,True).Shape()))
    return out
