# 电动撑楦夹具 · 展示用精细模型（轴向坐标：x' 横, v 沿传动轴向下, z' 侧向）
import sys, math, json; sys.path.insert(0,'/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/pres')
from common import *
from step_check import bbox
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2
Y=gp_Dir(0,1,0)
def box(x0,x1,v0,v1,z0,z1): return BRepPrimAPI_MakeBox(gp_Pnt(x0,v0,z0),x1-x0,v1-v0,z1-z0).Shape()
def cylv(x,z,r,v0,v1): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,v0,z),Y),r,v1-v0).Shape()
def cyl(p,d,r,h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p),gp_Dir(*d)),r,h).Shape()
def F(*a):
    s=a[0]
    for b in a[1:]: s=BRepAlgoAPI_Fuse(s,b).Shape()
    return s
def C(s,*a):
    for b in a: s=BRepAlgoAPI_Cut(s,b).Shape()
    return s
def fillet(s,r,sel=lambda e:True):
    try:
        mk=BRepFilletAPI_MakeFillet(s); ex=TopExp_Explorer(s,TopAbs_EDGE); n=0
        while ex.More():
            e=TopoDS.Edge(ex.Current())
            if sel(e): mk.Add(r,e); n+=1
            ex.Next()
        mk.Build(); return mk.Shape() if mk.IsDone() else s
    except Exception as ex: print('fillet fail',ex); return s
def prism_xz(pts,v0,v1):   # 平面 (x',z') 多边形沿 v 拉伸
    pg=BRepBuilderAPI_MakePolygon()
    for x,z in pts: pg.Add(gp_Pnt(x,v0,z))
    pg.Close(); f=BRepBuilderAPI_MakeFace(pg.Wire()).Face()
    return BRepPrimAPI_MakePrism(f,gp_Vec(0,v1-v0,0)).Shape()
def move(s,dx=0,dv=0,dz=0):
    t=gp_Trsf(); t.SetTranslation(gp_Vec(dx,dv,dz)); return BRepBuilderAPI_Transform(s,t,True).Shape()
def rotv(s,ang,cx=0,cz=0):
    t=gp_Trsf(); t.SetRotation(gp_Ax1(gp_Pnt(cx,0,cz),Y),ang); return BRepBuilderAPI_Transform(s,t,True).Shape()

def gear_pts(m,z,cx,cz,rot=0):
    a0=math.radians(20); rp=m*z/2; rb=rp*math.cos(a0); ra=rp+m; rf=rp-1.25*m
    inv=lambda a: math.tan(a)-a
    psi=lambda r: math.pi/(2*z)+inv(a0)-inv(math.acos(min(1,rb/max(r,rb))))
    rs=[max(rf,rb)+(ra-max(rf,rb))*i/6 for i in range(7)]
    pts=[]
    for i in range(z):
        ph=2*math.pi*i/z+rot
        fl=[(rf,ph-psi(rb))]+[(r,ph-psi(r)) for r in rs]
        fr=[(r,ph+psi(r)) for r in reversed(rs)]+[(rf,ph+psi(rb))]
        for r,a in fl+fr: pts.append((cx+r*math.cos(a),cz+r*math.sin(a)))
        a1=ph+psi(rb); a2=ph+2*math.pi/z-psi(rb)
        for k in range(1,3): a=a1+(a2-a1)*k/3; pts.append((cx+rf*math.cos(a),cz+rf*math.sin(a)))
    return pts


P=dict(load())
parts=[]
def add(n,s,mat,grp): parts.append((n,s,mat,grp))
keep={'101L':'shell','101R':'shell','21R':'red','22_':'red','301_':'sleeve','13_':'shaft','12_':'part','14_':'part','15_':'shaft','16_':'part','31_':'part','22P':'shaft'}
for n,s in P.items():
    mat=next((v for k,v in keep.items() if n.startswith(k)),None)
    if not mat: continue
    if n.startswith('13_'): s=BRepAlgoAPI_Common(s,box(-30,30,-60,89,-30,30)).Shape()
    add(n,s,mat,'core')
t=gp_Trsf(); t.SetMirror(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)))
add('21L',BRepBuilderAPI_Transform(P['21R_右瓣双导筋'],t,True).Shape(),'red','core')
ZA=40.5; PL0,PL1=92.0,98.0
add('内轴延长',cylv(0,0,3.5,88.5,118),'shaft','new')
add('大齿轮',C(prism_xz(gear_pts(1.5,32,0,0),81.5,87.5),cylv(0,0,7.47,79,90)),'new','new')       # 示意：m1.5 32T（看得清齿）
add('小齿轮',C(prism_xz(gear_pts(1.5,22,0,ZA*1.0+0,math.pi/22),81.5,87.5),cylv(0,ZA,3,80,92)),'new','new')
add('安装板',C(box(-42,42,PL0,PL1,-40,74),cylv(0,0,8,PL0-1,PL1+1),cylv(0,ZA,6.5,PL0-1,PL1+1)),'plate','new')
cl=box(-11,40,63,76,-24,24)
cut=F(P['101L_导架左让位'],P['101R_导架右让位'],P['F2_机壳上固定螺钉_136'],P['301_后跟传动螺纹套_136'])
cl=C(cl,cut,box(-30,-11,60,80,-30,30))
add('夹壳支架',F(cl,box(24,40,63,PL0,-14,14)),'new','new')
# 电机 A：倒装，轴朝上
add('电机A',F(cylv(0,ZA+7,18.5,PL1,PL1+26),cylv(0,ZA+7,17.5,PL1+26,PL1+62)),'motor','new')
add('电机A轴',cylv(0,ZA,3,83,PL1),'shaft','new')
# 电机 B：同轴
MB=144.0
add('联轴器',cylv(0,0,10,110,136),'new','new')
add('电机B轴',cylv(0,0,3,136,MB),'shaft','new')
add('电机支架',F(box(-30,30,MB-6,MB,-37,30),box(-30,-24,PL1,MB-6,-37,30),box(24,30,PL1,MB-6,-37,30)),'plate','new')
add('电机B',F(cylv(0,-7,18.5,MB,MB+26),cylv(0,-7,17.5,MB+26,MB+62)),'motor','new')
json.dump([(n,m,g) for n,_,m,g in parts],open(sys.argv[1]+'_parts.json','w'),ensure_ascii=False)
import pickle
from OCP.BRepTools import BRepTools
import os; os.makedirs(sys.argv[1],exist_ok=True)
for i,(n,s,m,g) in enumerate(parts): BRepTools.Write_s(s,f'{sys.argv[1]}/{i:03d}.brep')
print(len(parts),'parts')
