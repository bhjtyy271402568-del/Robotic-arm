# 鞋撑 + 延长段 + 驱动：鞋撑（含外套筒螺纹、内轴、新拨杆）整体抬高 L，中间加光管/光轴延长段
import sys,json,math,os,shutil; sys.path.insert(0,'/home/user/Robotic-arm/shoe_tree_re/tools')
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.gp import gp_Trsf,gp_Vec,gp_Pnt,gp_Ax1,gp_Dir,gp_Ax2
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
S='/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/'
P=S+'pres/'; L=80.0; SC=0.74
def rd(p):
    s=TopoDS_Shape(); BRepTools.Read_s(s,p,BRep_Builder()); return s
def tr(s,t): return BRepBuilderAPI_Transform(s,t,True).Shape()
up=gp_Trsf(); up.SetTranslation(gp_Vec(0,-L,0))
def cylv(r,v0,v1): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0,v0,0),gp_Dir(0,1,0)),r,v1-v0).Shape()
out=[]
for n,m,g in [tuple(x) for x in json.load(open(P+'m2_parts.json'))]:
    pass
meta=json.load(open(P+'m2_parts.json'))
for i,(n,m,g) in enumerate(meta):
    if g!='core' or n.startswith('31_'): continue
    s=rd(f'{P}m2/{i:03d}.brep')
    if n.startswith('13_'): pass
    out.append((n,tr(s,up),m,'core'))
# 新拨杆：缩放 SC → 绕 v 方向转到 x'-v 平面（x2→-x'，y2→-v）→ 竖边贴外套筒（x'=-8.7），在原拨板高度
lv=rd(S+'lever/lever.brep')
t1=gp_Trsf(); t1.SetScale(gp_Pnt(0,0,0),SC)
t2=gp_Trsf(); t2.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(0,0,1)),math.pi)
t3=gp_Trsf(); t3.SetTranslation(gp_Vec(-8.7,54.0-L,-2.5))
lv=tr(tr(tr(lv,t1),t2),t3)
out.append(('拨杆（新外形）',lv,'lever','core'))
# 延长段
out.append(('延长段·外管（接外套筒）',BRepAlgoAPI_Cut(cylv(7.45,87.2-L,88.5),cylv(4.05,80-L,95)).Shape(),'sleeve','ext'))
out.append(('延长段·内轴（接内轴）',cylv(3.5,89.0-L,118.5),'shaft','ext'))
meta=json.load(open(P+'d3_parts.json'))
for i,(n,m,g) in enumerate(meta):
    if m=='ghost' or n.startswith('内轴延长段'): continue
    out.append((n,rd(f'{P}d3/{i:03d}.brep'),m,g))
D=sys.argv[1]; shutil.rmtree(D,ignore_errors=True); os.makedirs(D)
for i,(n,s,m,g) in enumerate(out): BRepTools.Write_s(s,f'{D}/{i:03d}.brep')
json.dump([(n,m,g) for n,s,m,g in out],open(D+'_parts.json','w'),ensure_ascii=False); print(len(out))
