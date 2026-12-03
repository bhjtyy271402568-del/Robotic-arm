# 黑壳顶端"上脚"大概模型：轮廓取自照片 54（内侧平放），比例按小螺丝孔≈Ø2 估（9.3 像素/mm，缩放图坐标）
import sys,math,json,os,numpy as np
from OCP.gp import gp_Pnt,gp_Vec,gp_Dir,gp_Ax2
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism,BRepPrimAPI_MakeBox,BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut,BRepAlgoAPI_Fuse
from OCP.BRepTools import BRepTools
K=9.3; X0,Y0=95,238
M=lambda vx,vy:((vx-X0)/K,-(vy-Y0)/K)
def arcpts(p0,p1,R,n=16,side=1):
    p0=np.array(p0,float);p1=np.array(p1,float);m=(p0+p1)/2;d=p1-p0;L=np.linalg.norm(d);h=math.sqrt(max(R*R-(L/2)**2,0))
    nrm=np.array([-d[1],d[0]])/L*side; c=m+nrm*h
    a0=math.atan2(*(p0-c)[::-1]);a1=math.atan2(*(p1-c)[::-1])
    if side>0 and a1<a0: a1+=2*math.pi
    if side<0 and a1>a0: a1-=2*math.pi
    return [tuple(c+R*np.array([math.cos(a0+(a1-a0)*k/n),math.sin(a0+(a1-a0)*k/n)])) for k in range(n+1)]
# 外轮廓（缩放图像素，顺时针看图 = 逆时针在 y 向上坐标里）
V=[(95,340),(160,340),(165,300),(200,287),(240,292)]          # 端头小方块 → 小凹口
V+=[(225,330),(205,370),(197,420),(192,640)]                    # 壳体侧边（反光段按直线补）
V+=[(470,640),(470,152)]                                         # 截断处（后面接原壳体）
V+=[(400,158),(300,172),(230,186),(190,200),(170,218),(150,232),(100,236),(95,240)]  # 顶边
P=[M(*v) for v in V]
def prism(pts,z0,z1):
    pg=BRepBuilderAPI_MakePolygon()
    for x,y in pts: pg.Add(gp_Pnt(x,y,z0))
    pg.Close(); return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(pg.Wire()).Face(),gp_Vec(0,0,z1-z0)).Shape()
TB,TH=17.0,7.0          # 壳体半厚、上脚厚（估）
body=prism(P,0,TB)
# 外侧 C 形弧线：弧线以内（靠端头）只有上脚厚度
c1=M(300,172); c2=M(150,470)
C=arcpts(c2,c1,16.0,24,side=1)
low=[M(80,350),M(197,360)]+C[::-1][::-1]+[M(300,150),M(80,150)]
low=[M(60,470),M(150,470)]+C+[M(300,120),M(60,120)]
body=BRepAlgoAPI_Cut(body,prism(low,TH,TB+1)).Shape()
box=lambda x0,x1,y0,y1,z0,z1: BRepPrimAPI_MakeBox(gp_Pnt(x0,y0,z0),x1-x0,y1-y0,z1-z0).Shape()
cyl=lambda p,d,r,h: BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p),gp_Dir(*d)),r,h).Shape()
bx0,by0=M(95,340); bx1,by1=M(160,238)
cy=(by0+by1)/2
body=BRepAlgoAPI_Cut(body,box(bx0-1,bx0+5,cy-2.8,cy+2.8,-1,5.6)).Shape()     # 磁铁方孔 5.5×5.5，深 5（开口朝后跟）
hx,hy=M(197,240); body=BRepAlgoAPI_Cut(body,cyl((hx,hy,-1),(0,0,1),1.0,TH+2)).Shape()   # 合壳小螺丝孔
gx,gy=M(430,180); body=BRepAlgoAPI_Cut(body,cyl((gx,gy,-1),(0,0,1),1.5,TB+2)).Shape(); body=BRepAlgoAPI_Cut(body,cyl((gx,gy,TB-4),(0,0,1),3.0,5)).Shape()
magnet=box(bx0+0.2,bx0+5,cy-2.7,cy+2.7,0.1,5.5)
from OCP.gp import gp_Trsf,gp_Ax2 as _A
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
mt=gp_Trsf(); mt.SetMirror(_A(gp_Pnt(0,0,TB/2),gp_Dir(0,0,1)))   # 合壳面放到 z=TB（朝相机），和照片 54 同向
body=BRepBuilderAPI_Transform(body,mt,True).Shape(); magnet=BRepBuilderAPI_Transform(magnet,mt,True).Shape()
parts=[('黑壳顶端·上脚（大概）',body,'shell'),('方形磁铁（示意）',magnet,'steel')]
D=sys.argv[1]; os.makedirs(D,exist_ok=True)
for i,(n,s,m) in enumerate(parts): BRepTools.Write_s(s,f'{D}/{i:03d}.brep')
json.dump([(n,m,'core') for n,s,m in parts],open(D+'_parts.json','w'),ensure_ascii=False)
print('上脚伸出 A≈%.1f  方块高 B≈%.1f  截取长度≈%.1f mm'%((195-95)/K,(340-238)/K,(470-95)/K))
