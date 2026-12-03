# 拨杆 v2：用描图拟合出直线 + 圆弧，外形规整。PX、T 为估计值，实测后改
import sys,json,math,numpy as np
sys.path.insert(0,'/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/pres')
from OCP.gp import gp_Pnt,gp_Vec,gp_Dir,gp_Ax2
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism,BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Line
PX=24.4; T=5.0
c=np.array(json.load(open(sys.argv[1])));X,Y=c[:,0],c[:,1]
xL=np.median(X[(Y>950)&(Y<1200)&(X<420)]); yB=np.median(Y[(X>420)&(X<580)&(Y>1200)]); yT=np.median(Y[(X>400)&(X<560)&(Y<950)])
def fit(m):
    A=np.c_[X[m],np.ones(m.sum())]; k,b=np.linalg.lstsq(A,Y[m],rcond=None)[0]; return k,b
ku,bu=fit((X>680)&(X<800)&(Y>660)&(Y<840)); kl,bl=fit((X>700)&(X<950)&(Y>860)&(Y<1210))
k=(ku+kl)/2; bu=np.median(Y[(X>680)&(X<800)&(Y>660)&(Y<840)]-k*X[(X>680)&(X<800)&(Y>660)&(Y<840)]); bl=np.median(Y[(X>700)&(X<950)&(Y>860)&(Y<1210)]-k*X[(X>700)&(X<950)&(Y>860)&(Y<1210)])
# 转成毫米坐标（y 向上，原点在左下角）
P=lambda px,py: ((px-xL)/PX,(yB-py)/PX)
H=(yB-yT)/PX
# 斜边：像素 y=kx+b → 毫米
def line_mm(b):
    p1=P(0,b); p2=P(1000,k*1000+b); return np.array(p1),np.array(p2)
u1,u2=line_mm(bu); l1,l2=line_mm(bl)
d=(u2-u1)/np.linalg.norm(u2-u1)          # 沿臂方向（向右上）
n=np.array([-d[1],d[0]])                  # 法向（指向左上）
w=abs((u1-l1)@n)
# 臂端：轮廓点沿臂方向最远处 → 半圆圆心
pts=np.array([P(a,b) for a,b in c]); pmax=(pts@d).max()
mid0=(l1+u1)/2
ctr=mid0+d*(pmax-w/2-mid0@d)
def inter_h(p0,y):  # 直线 p0+t d 与 y=常数 的交点
    t=(y-p0[1])/d[1]; return p0+t*d
A=(0.0,0.0); B=tuple(inter_h(l1,0.0)); E=tuple(inter_h(u1,H)); Fp=(0.0,H)
Cl=ctr-n*w/2; Cu=ctr+n*w/2
poly=[A,B,tuple(Cl),tuple(Cu),E,Fp]
print('宽 W=%.1f 高 H=%.1f 臂宽 %.1f 角度 %.1f° 端头 R%.1f'%(B[0],H,w,math.degrees(math.atan2(d[1],d[0])),w/2))
pg=BRepBuilderAPI_MakePolygon()
for x,y in poly: pg.Add(gp_Pnt(x,y,0))
pg.Close(); body=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(pg.Wire()).Face(),gp_Vec(0,0,T)).Shape()
body=BRepAlgoAPI_Fuse(body,BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(ctr[0],ctr[1],0),gp_Dir(0,0,1)),w/2,T).Shape()).Shape()
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
u=ShapeUpgrade_UnifySameDomain(body,True,True,True); u.Build(); body=u.Shape()
# 竖直棱倒圆：外角 R1.2，内凹角 R2，臂下外角 R1.5
R={A:1.2,Fp:1.2,B:1.5,E:2.0}
mk=BRepFilletAPI_MakeFillet(body); ex=TopExp_Explorer(body,TopAbs_EDGE)
while ex.More():
    e=TopoDS.Edge(ex.Current()); cv=BRepAdaptor_Curve(e)
    if cv.GetType()==GeomAbs_Line and abs(cv.Line().Direction().Z())>0.99:
        p=cv.Value(cv.FirstParameter())
        for q,r in R.items():
            if math.hypot(p.X()-q[0],p.Y()-q[1])<0.05: mk.Add(r,e)
    ex.Next()
mk.Build(); print('竖棱倒圆',mk.IsDone()); body=mk.Shape()
mk=BRepFilletAPI_MakeFillet(body); ex=TopExp_Explorer(body,TopAbs_EDGE)
while ex.More():
    e=TopoDS.Edge(ex.Current()); cv=BRepAdaptor_Curve(e); p=cv.Value((cv.FirstParameter()+cv.LastParameter())/2)
    if abs(p.Z()-T)<1e-4: mk.Add(0.6,e)
    elif abs(p.Z())<1e-4: mk.Add(0.3,e)
    ex.Next()
mk.Build(); print('上下边倒圆',mk.IsDone()); body=mk.Shape() if mk.IsDone() else body
import importlib.util
spec=importlib.util.spec_from_file_location('tt','/home/user/Robotic-arm/shoe_tree_re/零件/黑套筒.py'); tt=importlib.util.module_from_spec(spec); spec.loader.exec_module(tt)
tt.write([('拨杆',body)],sys.argv[2])
from OCP.BRepTools import BRepTools
BRepTools.Write_s(body,sys.argv[3])
json.dump({'poly':poly,'ctr':ctr.tolist(),'w':w,'H':H,'T':T},open(sys.argv[3]+'.json','w'))
# 叠图核对
import cv2
im=cv2.imread(sys.argv[4])
th=np.linspace(0,2*np.pi,200)
def topx(p): return (int(p[0]*PX+xL),int(yB-p[1]*PX))
for i in range(len(poly)):
    if i==2: continue
    cv2.line(im,topx(poly[i]),topx(poly[(i+1)%len(poly)]),(0,0,255),3)
a0=math.atan2(-n[1],-n[0]); 
arc=[topx(ctr+w/2*np.array([math.cos(a0+t),math.sin(a0+t)])) for t in np.linspace(0,math.pi,40)]
cv2.polylines(im,[np.array(arc)],False,(0,0,255),3)
cv2.imwrite(sys.argv[5],im[500:1400,250:1150])
