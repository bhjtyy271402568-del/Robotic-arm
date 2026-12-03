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


from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
def circ(e): return BRepAdaptor_Curve(e).GetType()==GeomAbs_Circle
def circ_r(rmin):
    def f(e):
        c=BRepAdaptor_Curve(e); return c.GetType()==GeomAbs_Circle and c.Circle().Radius()>=rmin
    return f
def vline(e):
    c=BRepAdaptor_Curve(e); return c.GetType()==GeomAbs_Line and abs(c.Line().Direction().Y())>0.99
parts=[]
def add(n,s,mat,grp='drive'): parts.append((n,s,mat,grp))
def ring(x,z,ro,ri,v0,v1): return C(cylv(x,z,ro,v0,v1),cylv(x,z,ri,v0-1,v1+1))
def dshaft(x,z,r,v0,v1,flat,fv0,fv1,ang=0):
    s=cylv(x,z,r,v0,v1)
    b=box(x+r-flat,x+r+2,fv0,fv1,z-r-1,z+r+1)
    return C(s,rotv(b,ang,x,z) if ang else b)
def socket_cap(p,d,dk,k,L,axis):  # 内六角圆柱头螺钉（轴向 v 方向，向 +v 拧入）
    x,v,z=p
    head=fillet(cylv(x,z,dk/2,v-k,v),0.3,circ)
    hexp=[(x+dk*0.22*math.cos(a),z+dk*0.22*math.sin(a)) for a in [i*math.pi/3 for i in range(6)]]
    head=C(head,prism_xz(hexp,v-k-0.1,v-k+k*0.6))
    return F(head,cylv(x,z,d/2,v,v+L))

# ================= JGB37-520 减速电机（按常见规格图重画） =================
# 前板 Ø37×3，6×M3 孔（PCD31），输出轴 Ø6 D 形、伸出 15，轴套凸台 Ø12×4，输出轴偏心 7
# 减速箱总长 L=24；电机 Ø35.5×31；尾部霍尔编码器（磁环 + 电路板 + XH2.54 6P 插座）
def jgb37(sx,sz,face,tag,ang=0.0):
    # sx,sz: 输出轴位置；face: 前板外表面（输出轴朝 -v）；ang: 偏心方向（rad，从 +x' 起量）
    cx,cz=sx+7*math.cos(ang),sz+7*math.sin(ang); out=[]
    fp=cylv(cx,cz,18.5,face,face+3)
    for i in range(6):
        a=ang+math.pi/6+i*math.pi/3; fp=C(fp,cylv(cx+15.5*math.cos(a),cz+15.5*math.sin(a),1.25,face-1,face+2.5))
    fp=fillet(fp,0.6,circ_r(18))
    out.append(('前板',F(fp,fillet(cylv(sx,sz,6,face-4,face+0.5),0.4,circ_r(5.9))),'alu'))
    hs=cylv(cx,cz,18.5,face+3,face+22)
    hs=C(hs,ring(cx,cz,19,18.1,face+12.3,face+12.9))           # 分模缝
    out.append(('减速箱壳',hs,'alu'))
    rp=fillet(cylv(cx,cz,18.5,face+22,face+24),0.5,circ_r(18))
    for a in (ang+math.pi/2,ang-math.pi/2):                      # 两颗连接螺钉
        rp=F(rp,fillet(cylv(cx+16*math.cos(a),cz+16*math.sin(a),2.1,face+24,face+25.6),0.3,circ))
    out.append(('减速箱后板',rp,'alu2'))
    can=fillet(cylv(cx,cz,17.75,face+24,face+55),1.2,circ_r(17))
    can=C(can,*[cylv(cx+12*math.cos(a),cz+12*math.sin(a),1.3,face+53,face+56) for a in [ang+i*math.pi/2+math.pi/4 for i in range(4)]])
    out.append(('电机壳',can,'can'))
    out.append(('标签',ring(cx,cz,17.85,17.6,face+31,face+47),'label'))
    ec=fillet(cylv(cx,cz,15.5,face+55,face+57.5),0.6,circ_r(15))
    out.append(('尾盖',ec,'black'))
    for a in (ang+math.pi/2+0.35,ang-math.pi/2-0.35):
        out.append(('端子',box(-1.5,1.5,face+57.5,face+60.5,-0.3,0.3) if False else rotv(box(cx+10-1.5,cx+10+1.5,face+57.5,face+60.6,cz-0.25,cz+0.25),a-0,cx,cz),'brass'))
    for a in (ang+math.pi/4*3,ang-math.pi/4*3):
        out.append(('PCB 铜柱',cylv(cx+13*math.cos(a),cz+13*math.sin(a),1.6,face+57.5,face+60.5),'brass'))
    pcb=C(cylv(cx,cz,17.5,face+60.5,face+62.1),cylv(cx,cz,2.2,face+60,face+63))
    pcb=F(pcb,box(cx-6,cx+6,face+60.5,face+62.1,cz+14,cz+21))   # 插座耳
    pcb=rotv(pcb,ang-0,cx,cz) if False else pcb
    out.append(('编码器板',pcb,'pcb'))
    for a in (0.0,math.pi/2):
        out.append(('霍尔元件',box(cx+7.5*math.cos(a)-1.5,cx+7.5*math.cos(a)+1.5,face+62.1,face+63.5,cz+7.5*math.sin(a)-2,cz+7.5*math.sin(a)+2),'black'))
    out.append(('磁环',ring(cx,cz,6.5,1.5,face+64.2,face+67.2),'black'))
    out.append(('电机尾轴',cylv(cx,cz,1.0,face+62,face+67.5),'steel'))
    con=box(cx-7.5,cx+7.5,face+62.1,face+69,cz+14.3,cz+20)
    con=C(con,box(cx-6.8,cx+6.8,face+63,face+69.5,cz+15.2,cz+19.4))
    out.append(('XH2.54 6P 插座',con,'white'))
    for k in range(6): out.append(('插针',box(cx-6.25+k*2.5-0.32,cx-6.25+k*2.5+0.32,face+62,face+67.5,cz+17-0.32,cz+17+0.32),'brass'))
    sh=dshaft(sx,sz,3,face-19,face-4,0.5,face-19.1,face-6,ang)
    out.append(('输出轴 Ø6 D 形',fillet(sh,0.3,circ),'steel'))
    return [(f'电机 {tag}·{n}',s,m) for n,s,m in out]


# ================= 36 mm 行星减速电机（输出轴居中，常见规格示意） =================
# 前板 Ø36×3，4×M3（PCD28），定位凸台 Ø22×2，输出轴 Ø8 D 形伸出 21；减速箱长 30；555 电机 Ø36×57
def planet36(sx,sz,face,tag):
    out=[]
    fp=cylv(sx,sz,18,face,face+3)
    for i in range(4):
        a=math.pi/4+i*math.pi/2; fp=C(fp,cylv(sx+14*math.cos(a),sz+14*math.sin(a),1.25,face-1,face+2.5))
    fp=fillet(fp,0.6,circ_r(17.5))
    out.append(('前板',F(fp,fillet(cylv(sx,sz,11,face-2,face+0.5),0.4,circ_r(10.9))),'alu'))
    gb=cylv(sx,sz,18,face+3,face+33)
    for v in (face+13,face+23): gb=C(gb,ring(sx,sz,18.5,17.6,v,v+0.6))
    out.append(('减速箱',gb,'alu2'))
    can=fillet(cylv(sx,sz,17.9,face+33,face+90),1.0,circ_r(17.5))
    out.append(('电机壳',can,'can'))
    ec=fillet(cylv(sx,sz,16,face+90,face+94),0.8,circ_r(15.5))
    ec=C(ec,*[cylv(sx+9*math.cos(a),sz+9*math.sin(a),1.6,face+92,face+95) for a in [i*math.pi/3 for i in range(6)]])
    out.append(('尾盖',ec,'black'))
    for a in (0,math.pi):
        out.append(('端子',box(sx+11*math.cos(a)-1.5,sx+11*math.cos(a)+1.5,face+94,face+98,sz-0.3,sz+0.3),'brass'))
    sh=dshaft(sx,sz,4,face-23,face-2,0.5,face-23.1,face-6)
    out.append(('输出轴 Ø8 D 形',fillet(sh,0.3,circ),'steel'))
    return [(f'电机 {tag}·{n}',s,m) for n,s,m in out]

# ================= 梅花联轴器 D20×L30 夹紧型 =================
def jaw_coupling(v0,bore1,bore2):
    out=[]; R=10.0
    def hub(vb0,vb1,vj0,vj1,bore,jaw_angles,name,flip):
        h=cylv(0,0,R,vb0,vb1)
        for a0 in jaw_angles:
            pts=[(5.0*math.cos(a0+t),5.0*math.sin(a0+t)) for t in [(-25+50*k/8)*math.pi/180 for k in range(9)]]
            pts+=[(R*math.cos(a0+t),R*math.sin(a0+t)) for t in [(25-50*k/8)*math.pi/180 for k in range(9)]]
            h=F(h,prism_xz(pts,vj0,vj1))
        h=fillet(h,0.5,circ_r(9.9))
        h=C(h,cylv(0,0,bore,vb0-1,vb1+1))
        sl=(vb0,vb1) if not flip else (vb0,vb1)
        h=C(h,box(-0.5,0.5,vb0-0.1,vb1+0.1,0,R+1))                     # 开口
        vc=(vb0+vb1)/2
        h=C(h,cyl((-R-1,vc,5.8),(1,0,0),1.35,2*R+2),cyl((-R-1,vc,5.8),(1,0,0),2.4,R-1+0.2))   # 夹紧螺钉孔 + 沉孔
        out.append((name,h,'alu'))
        scr=F(cyl((-R+1.0-2.5,vc,5.8),(1,0,0),2.2,2.5),cyl((-R+1.0,vc,5.8),(1,0,0),1.25,11))
        hexp=[(0,0)]
        out.append((name+'·M2.5 夹紧螺钉',scr,'black'))
    J1=[0,math.pi]; J2=[math.pi/2,3*math.pi/2]
    hub(v0,v0+11,v0+11,v0+18,bore1,J1,'联轴器·上半（孔 Ø7）',False)
    hub(v0+19,v0+30,v0+12,v0+19,bore2,J2,'联轴器·下半（孔 Ø8）',True)
    sp=ring(0,0,5.4,3.8,v0+11.5,v0+18.5)
    for a0 in [math.pi/4+i*math.pi/2 for i in range(4)]:
        pts=[(5.2*math.cos(a0+t),5.2*math.sin(a0+t)) for t in [(-19+38*k/8)*math.pi/180 for k in range(9)]]
        pts+=[(9.6*math.cos(a0+t),9.6*math.sin(a0+t)) for t in [(19-38*k/8)*math.pi/180 for k in range(9)]]
        sp=F(sp,prism_xz(pts,v0+11.5,v0+18.5))
    out.append(('联轴器·弹性体',fillet(sp,0.4,lambda e: True),'urethane'))
    return out

# ================= 布置 =================
ZA=40.0; PL0,PL1=92.0,98.0
# 原机芯接口（只画一小段，半透明）
add('外套筒尾部（原件）',C(F(cylv(0,0,8.65,62,80),cylv(0,0,7.45,80,87.2)),cylv(0,0,4.05,60,90)),'ghost','ghost')
add('内轴（原件）',cylv(0,0,3.53,60,88.5),'ghost','ghost')
add('内轴延长段',fillet(cylv(0,0,3.5,88.5,118.5),0.3,circ),'steel')
# 齿轮
def gear(m,z,cx,cz,rot,v0,v1,hubr,hubv,bore,dflat=False,holes=0,hr=0,rr=0,name=''):
    g=prism_xz(gear_pts(m,z,cx,cz,rot),v0,v1)
    if holes: g=C(g,*[cylv(cx+rr*math.cos(a),cz+rr*math.sin(a),hr,v0-1,v1+1) for a in [i*2*math.pi/holes+math.pi/holes for i in range(holes)]])
    g=F(g,fillet(cylv(cx,cz,hubr,hubv[0],hubv[1]),0.5,circ_r(hubr-0.1)))
    b=cylv(cx,cz,bore,v0-10,v1+10)
    g=C(g,b)
    if dflat: g=F(g,box(cx+bore-0.5,cx+bore,v0-1,hubv[1],cz-2.5,cz+2.5)) if False else g
    vc=(hubv[0]+hubv[1])/2 if hubv[1]>v1 else (v0+v1)/2
    g=C(g,cyl((cx,vc,cz),(0,0,-1) if cz<=0 else (0,0,1),1.25,hubr+2) if False else cyl((cx,vc,cz),(1,0,0),1.25,hubr+2))
    return g
add('大齿轮 m1 48T',gear(1,48,0,0,0,81.5,87.5,11,(80.5,88.5),7.47,holes=4,hr=4.2,rr=15.5),'steel2')
add('大齿轮·M3 顶丝',cyl((8.5,84.5,0),(1,0,0),1.5,2.5),'black')
add('小齿轮 m1 32T',gear(1,32,0,ZA,math.pi/32,81.5,87.5,8,(81.5,100.0),4.0),'steel2')
add('小齿轮·M3 顶丝',cyl((6.5,95,ZA),(1,0,0),1.5,2.5),'black')
# 安装板
top=box(-42,42,PL0,PL1,-40,74); top=fillet(top,6,vline)
top=C(top,cylv(0,0,8,PL0-1,PL1+1),cylv(0,ZA,6.6,PL0-1,PL1+1))
cA=(0,ZA+7)
for i in (0,3):
    a=math.pi/2+math.pi/6+i*math.pi/3; top=C(top,cylv(cA[0]+15.5*math.cos(a),cA[1]+15.5*math.sin(a),1.7,PL0-1,PL1+1),cylv(cA[0]+15.5*math.cos(a),cA[1]+15.5*math.sin(a),3.1,PL0-1,PL0+3))
for x in (-34,34):
    for z in (-32,66): top=C(top,cylv(x,z,2.75,PL0-1,PL1+1))
for x in (-24,24):
    for z in (-30,24): top=C(top,cylv(x,z,1.7,PL0-1,PL1+1),cylv(x,z,3.1,PL0-1,PL0+3))
add('安装板 6 mm',top,'plate')
for i in (0,3):
    a=math.pi/2+math.pi/6+i*math.pi/3; add('M3 螺钉',socket_cap((cA[0]+15.5*math.cos(a),PL0+3,cA[1]+15.5*math.sin(a)),3,5.5,3,8,'v'),'black')
# 电机 A：倒装在安装板下，轴朝上
for n,s,m in planet36(0,ZA,104.0,'A'): add(n,s,m)
# 电机 B：吊在电机板下，与内轴同轴
MBf=147.0
for x in (-24,24):
    for z in (-30,24):
        hx=[(x+3.2*math.cos(a),z+3.2*math.sin(a)) for a in [i*math.pi/3+math.pi/6 for i in range(6)]]
        add('六角铜柱 M3×39',C(prism_xz(hx,PL1,MBf-4),cylv(x,z,1.25,PL1-1,MBf)),'brass')
        add('M3 螺钉',socket_cap((x,PL0+3,z),3,5.5,3,6,'v'),'black')
mbp=box(-30,30,MBf-4,MBf,-36,30); mbp=fillet(mbp,3,vline)
cB=(0,-7)
mbp=C(mbp,cylv(0,0,6.4,MBf-5,MBf+1))
for i in (0,3):
    a=-math.pi/2+math.pi/6+i*math.pi/3; mbp=C(mbp,cylv(cB[0]+15.5*math.cos(a),cB[1]+15.5*math.sin(a),1.7,MBf-5,MBf+1))
for x in (-24,24):
    for z in (-30,24): mbp=C(mbp,cylv(x,z,1.7,MBf-5,MBf+1))
add('电机板 4 mm',mbp,'plate')
for i in (0,3):
    a=-math.pi/2+math.pi/6+i*math.pi/3; add('M3 螺钉',socket_cap((cB[0]+15.5*math.cos(a),MBf-4,cB[1]+15.5*math.sin(a)),3,5.5,3,8,'v'),'black')
for x in (-24,24):
    for z in (-30,24): add('M3 螺钉',socket_cap((x,MBf,z),3,5.5,3,6,'v') if False else move(socket_cap((x,0,z),3,5.5,3,6,'v'),0,0,0) if False else cylv(x,z,2.75,MBf,MBf+3),'black')
for n,s,m in planet36(0,0,153.0,'B'): add(n,s,m)
for n,s,m in jaw_coupling(110.0,3.55,4.05): add(n,s,m)
parts=[p for p in parts if not p[0].startswith(('安装板','M3 螺钉','六角铜柱','电机板'))]
json.dump([(n,m,g) for n,_,m,g in parts],open(sys.argv[1]+'_parts.json','w'),ensure_ascii=False)
import pickle
from OCP.BRepTools import BRepTools
import os; os.makedirs(sys.argv[1],exist_ok=True)
for i,(n,s,m,g) in enumerate(parts): BRepTools.Write_s(s,f'{sys.argv[1]}/{i:03d}.brep')
print(len(parts),'parts')
