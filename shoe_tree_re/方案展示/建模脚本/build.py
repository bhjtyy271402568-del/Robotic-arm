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
parts=[]   # (名称, shape, 材质, 组)
def add(n,s,mat,grp): parts.append((n,s,mat,grp))
# ---------- 原鞋撑机芯（不改） ----------
matmap={'101L':'shell','101R':'shell','21R':'red','22_':'red','301_':'sleeve','13_':'chrome','12_':'pom','14_':'pom','15_':'steel','16_':'dark','17_':'steel',
        '19_':'steel','20_':'dark','11_':'dark','22P':'steel','23_':'steel','31_':'dark','32_':'steel','33_':'dark','34_':'dark'}
for n,s in P.items():
    if n.startswith('301K'): continue      # 旋钮 → 换成大齿轮
    mat=next((v for k,v in matmap.items() if n.startswith(k)),'steel')
    if n.startswith('13_'):                # 心形柄去掉，只留内轴
        s=BRepAlgoAPI_Common(s,box(-30,30,-60,89,-30,30)).Shape()
    add(n,s,mat,'core')
t=gp_Trsf(); t.SetMirror(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)))
add('21L_左瓣双导筋（镜像）',BRepBuilderAPI_Transform(P['21R_右瓣双导筋'],t,True).Shape(),'red','core')

# ---------- 电驱部分 ----------
ZA=40.0                      # 电机 A 轴心侧向偏置 = 齿轮中心距 (48+32)/2·m1
PL0,PL1=92.0,98.0            # 顶板
FB=222.0                     # 底座底面
# 内轴延长段
add('内轴延长段',cylv(0,0,3.53,88.5,118),'chrome','drive')
# 大齿轮 48T m1（代替旋钮，卡在外套筒尾部）
g=prism_xz(gear_pts(1,48,0,0),81.5,87.5)
g=C(g,*[cylv(14.5*math.cos(a),14.5*math.sin(a),4.2,80,90) for a in [i*math.pi/2+math.pi/4 for i in range(4)]])
g=C(F(g,cylv(0,0,10,80.5,88.5)),cylv(0,0,7.47,79,90))
g=C(g,cyl((0,84.5,0),(1,0,0),1.5,12))   # 顶丝孔
add('大齿轮 48T（代替旋钮）',g,'brass','drive')
# 小齿轮 32T
p=prism_xz(gear_pts(1,32,0,ZA,math.pi/32),81.5,87.5)
p=C(F(p,cylv(0,ZA,6.5,81.5,91)),cylv(0,ZA,3.0,80,92))
add('小齿轮 32T',p,'steel2','drive')
# 顶板（带圆角）
top=box(-42,42,PL0,PL1,-40,74)
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Line
def vert(e):
    c=BRepAdaptor_Curve(e)
    return c.GetType()==GeomAbs_Line and abs(c.Line().Direction().Y())>0.99
top=fillet(top,8,vert)
top=C(top,cylv(0,0,8,PL0-1,PL1+1),cylv(0,ZA,6.5,PL0-1,PL1+1))
for x in (-34,34):
    for z in (-32,66): top=C(top,cylv(x,z,2.75,PL0-1,PL1+1),cylv(x,z,4.6,PL0-1,PL0+3.2))
for z in (ZA+7+15.5*math.sin(a) for a in (math.pi/6,)): pass
add('安装板（6 mm 铝板）',top,'alu','base')
# 法兰轴承（内轴穿顶板处）
fl=prism_xz([(-20,-5),(-6,-9),(6,-9),(20,-5),(20,5),(6,9),(-6,9),(-20,5)],88.6,92)
fl=F(fl,cylv(0,0,8.5,87.2,92))
fl=C(fl,cylv(0,0,3.6,80,95),cylv(-14,0,2,80,95),cylv(14,0,2,80,95))
add('法兰轴承',fl,'zinc','drive')
for x in (-14,14): add('M4 螺钉',F(cylv(x,0,3.5,85.8,88.6),cylv(x,0,2,88.6,100)),'black','drive')
# 夹壳支架：立柱 + 两半卡箍（内形按黑壳外形挖出）
post=box(24,40,63,PL0,-14,14)
post=fillet(post,2)
cl=box(-11,40,63,76,-24,24)
cut=F(P['101L_导架左让位'],P['101R_导架右让位'],P['F2_机壳上固定螺钉_136'],P['301_后跟传动螺纹套_136'])
cl=C(cl,cut,box(-30,-11,60,80,-30,30))
clA=BRepAlgoAPI_Common(cl,box(-12,41,62,77,-25,-0.3)).Shape()
clB=BRepAlgoAPI_Common(cl,box(-12,41,62,77,0.3,25)).Shape()
for v in (66.5,72.5):
    h=cyl((20.5,v,-30),(0,0,1),1.7,60); clA=C(clA,h); clB=C(clB,h)
add('夹壳支架·立柱',F(post,clA),'anod','drive'); add('夹壳支架·压块',clB,'anod','drive')
for v in (66.5,72.5): add('M3 内六角螺钉',F(cyl((20.5,v,24),(0,0,1),2.8,3),cyl((20.5,v,-22),(0,0,1),1.5,46)),'black','drive')
# 立柱固定到顶板的螺钉（从下面拧）—省略
# ---------- 减速电机 JGB37-520 ----------
def gearmotor(sx,sz,face_v,ox,oz,tag):
    # sx,sz 输出轴位置；(ox,oz) 机体中心相对输出轴偏移；face_v 机体顶面；轴向下为 +v
    cx,cz=sx+ox,sz+oz; out=[]
    gb=C(cylv(cx,cz,18.5,face_v,face_v+26), *[cylv(cx+15.5*math.cos(a),cz+15.5*math.sin(a),1.4,face_v-1,face_v+6) for a in [i*math.pi/3 for i in range(6)]])
    gb=fillet(gb,0.8,lambda e: True) if False else gb
    out.append((f'电机 {tag}·减速箱',F(gb,cylv(sx,sz,6,face_v-4,face_v)),'alu2'))
    out.append((f'电机 {tag}·电机壳',F(cylv(cx,cz,17.6,face_v+26,face_v+57),cylv(cx,cz,16.5,face_v+57,face_v+59)),'can'))
    out.append((f'电机 {tag}·后盖',cylv(cx,cz,16,face_v+59,face_v+63),'black'))
    pcb=C(cylv(cx,cz,17.5,face_v+64,face_v+65.6),cylv(cx,cz,2,face_v+63,face_v+67))
    out.append((f'电机 {tag}·编码器板',pcb,'pcb'))
    out.append((f'电机 {tag}·磁环',cylv(cx,cz,5,face_v+65.6,face_v+68),'black'))
    out.append((f'电机 {tag}·霍尔/接插件',F(box(cx+8,cx+16,face_v+65.6,face_v+71,cz-5,cz+5),box(cx-12,cx-8,face_v+65.6,face_v+67.5,cz-3,cz+3)),'white'))
    sh=C(cylv(sx,sz,3,face_v-15,face_v-4),box(sx+2.5,sx+4,face_v-14,face_v-3,sz-4,sz+4))
    out.append((f'电机 {tag}·输出轴',sh,'steel'))
    return out
# 电机 A：倒装在顶板下，轴向上穿过顶板接小齿轮
for n,s,m in gearmotor(0,ZA,PL1,0,7,'A'):
    if '输出轴' in n: s=C(cylv(0,ZA,3,83,PL1),box(2.5,4,83,PL1,ZA-4,ZA+4))
    if '减速箱' in n: s=cylv(0,ZA+7,18.5,PL1,PL1+26); s=F(s,cylv(0,ZA,6,PL1-0.01,PL1+0.01)) if False else s
    add(n,s,m,'motorA')
# 电机 B：同轴，吊在电机板下
MB=144.0
mbp=C(box(-30,30,MB-6,MB,-37,30),cylv(0,0,6.5,MB-7,MB+1))
for x in (-24,24):
    for z in (-31,24): mbp=C(mbp,cylv(x,z,2.6,MB-7,MB+1))
add('电机安装板',fillet(mbp,1.0),'anod','motorB')
for x in (-24,24):
    for z in (-31,24): add('立柱 M5×40',cylv(x,z,4,PL1,MB-6),'alu2','motorB')
for n,s,m in gearmotor(0,0,MB,0,-7,'B'): add(n,s,m,'motorB')
# 梅花联轴器
cp=[]
h1=cylv(0,0,10,110,121); h2=cylv(0,0,10,125,136)
jaw=lambda v0,v1,a0: prism_xz([(0,0)]+[(10*math.cos(a0+k*math.pi/3/6),10*math.sin(a0+k*math.pi/3/6)) for k in range(7)],v0,v1)
j1=F(*[jaw(121,125,i*2*math.pi/3) for i in range(3)]); j2=F(*[jaw(121,125,i*2*math.pi/3+math.pi/3) for i in range(3)])
add('联轴器·上半',C(F(h1,j1),cylv(0,0,3.55,105,127),cyl((0,115.5,0),(1,0,0),1.4,12)),'alu','drive')
add('联轴器·下半',C(F(h2,j2),cylv(0,0,3.05,119,140),cyl((0,130.5,0),(1,0,0),1.4,12)),'alu','motorB')
add('联轴器·弹性体',C(cylv(0,0,6.5,121,125),cylv(0,0,3.6,120,126)),'urethane','drive')
json.dump([(n,m,g) for n,_,m,g in parts],open(sys.argv[1]+'_parts.json','w'),ensure_ascii=False)
import pickle
from OCP.BRepTools import BRepTools
import os; os.makedirs(sys.argv[1],exist_ok=True)
for i,(n,s,m,g) in enumerate(parts): BRepTools.Write_s(s,f'{sys.argv[1]}/{i:03d}.brep')
print(len(parts),'parts')
