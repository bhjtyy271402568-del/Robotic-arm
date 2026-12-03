# 黑壳顶端"上脚"（弯钩）示意：侧面轮廓拉伸 + 磁铁方孔 + 螺丝孔 + 后跟板螺丝头。尺寸为估计
import sys,math; sys.path.insert(0,'/tmp/claude-0/-home-user-Robotic-arm/36d971c5-702d-526f-a839-2aa892e619d1/scratchpad/pres')
from OCP.gp import gp_Pnt,gp_Vec,gp_Dir,gp_Ax2
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism,BRepPrimAPI_MakeBox,BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut,BRepAlgoAPI_Fuse
from OCP.BRepTools import BRepTools
import json,os
def arc(cx,cy,r,a0,a1,n=12): return [(cx+r*math.cos(math.radians(a0+(a1-a0)*k/n)),cy+r*math.sin(math.radians(a0+(a1-a0)*k/n))) for k in range(n+1)]
# 侧面轮廓（x 向后跟，y 向上），逆时针
P=[(0,-45)]+arc(6,-6,6,180,90)            # 外表面向上，大圆角拐到顶面
P+=[(40,0),(40,-11),(33,-11),(33,-6)]      # 顶面伸到端头，端头小方块下垂
P+=[(26,-6)]+arc(26,-15,9,90,180)          # 悬臂下沿 → C 形缺口圆弧
P+=[(17,-45)]
pg=BRepBuilderAPI_MakePolygon()
for x,y in P: pg.Add(gp_Pnt(x,y,0))
pg.Close(); T=14
body=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(pg.Wire()).Face(),gp_Vec(0,0,T)).Shape()
box=lambda x0,x1,y0,y1,z0,z1: BRepPrimAPI_MakeBox(gp_Pnt(x0,y0,z0),x1-x0,y1-y0,z1-z0).Shape()
cyl=lambda p,d,r,h: BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p),gp_Dir(*d)),r,h).Shape()
body=BRepAlgoAPI_Cut(body,box(36,41,-9.5,-2.5,T-8,T+1)).Shape()            # 磁铁方孔（开口朝后跟板，在合壳面一侧）
body=BRepAlgoAPI_Cut(body,cyl((29,-3.5,-1),(0,0,1),1.1,T+2)).Shape()        # 合壳螺丝小孔
body=BRepAlgoAPI_Cut(body,cyl((7,-9,-1),(0,0,1),2.2,T+2)).Shape()           # 沉头孔
body=BRepAlgoAPI_Cut(body,cyl((7,-9,-1),(0,0,1),3.6,4)).Shape()
magnet=box(36.2,40,-9.3,-2.7,T-7.8,T-0.2)
boss=cyl((48,-6,T-4),(-1,0,0),3.2,6); screw=cyl((42,-6,T-4),(-1,0,0),2.3,1.5)
heel=box(48,52,-30,4,-4,T+4)
parts=[('黑壳顶端（上脚）',body,'shell'),('方形磁铁',magnet,'steel'),('后跟板（局部）',heel,'red'),('后跟板凸台',boss,'red'),('钢螺丝头',screw,'steel')]
D=sys.argv[1]; os.makedirs(D,exist_ok=True)
for i,(n,s,m) in enumerate(parts): BRepTools.Write_s(s,f'{D}/{i:03d}.brep')
json.dump([(n,m,'core') for n,s,m in parts],open(D+'_parts.json','w'),ensure_ascii=False)
