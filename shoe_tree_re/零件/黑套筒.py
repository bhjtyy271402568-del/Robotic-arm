#!/usr/bin/env python3
"""黑套筒（后跟撑长路线），按 01 黑壳坐标直接放在装配位置。
X 沿套筒轴线（向齿轮方向为正），轴线在合壳面 Y=0、Z=-16.5（与 01 壳下端座同轴）。
实测：S1 上光滑段长 32，S2 螺纹大径 17，S3 下端凸环外径 23（凸环卡在壳体里面、贴下端壁内侧）。
定版：上光滑段外径 15（搁在 A 筋弧口）。其余为估计值，标在 EST 里，螺纹先做成光圆柱。
用法：python 黑套筒.py 输出.step
"""
import sys
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeTorus
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDataStd import TDataStd_Name
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs

S1, S2, S3 = 32.0, 17.0, 23.0          # 实测
D_TOP = 15.0                           # 定版
EST = dict(top_x=112.0,                # 套筒顶端位置（越过 A 筋 109.75 约 2）
           thread_len=57.0,            # 螺纹段长（按照片比例估）
           d_low=16.0,                 # 凸环以上光滑段外径（估）
           ring_t=3.0,                 # 凸环厚（估）
           ring_x0=4.6,                # 凸环下端面：卡在壳体下端的槽里，贴下端壁内侧（壁内侧面最靠里处 X≈4.4），留 0.2
           tail_x0=-14.0,              # 套筒伸出壳外、进旋钮的末端（估）
           bore=8.0)                   # 内孔，银轴从中穿过（估）
Y0, Z0 = 0.0, -16.5


def cyl(d, x0, x1):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x0, Y0, Z0), gp_Dir(1, 0, 0)), d / 2, x1 - x0).Shape()


def build():
    e = EST
    x_top = e["top_x"]; x_thr_end = x_top - S1; x_thr_start = x_thr_end - e["thread_len"]
    r0 = e["ring_x0"]; r1 = r0 + e["ring_t"]
    segs = [(D_TOP, x_thr_end, x_top), (S2, x_thr_start, x_thr_end), (e["d_low"], e["tail_x0"], x_thr_start),
            (S3, r0, r1)]
    s = cyl(*segs[0])
    for d, a, b in segs[1:-1]:
        s = BRepAlgoAPI_Fuse(s, cyl(d, a, b)).Shape()
    # 凸环做成圆润的：外缘整圆角（截面像 O 形圈），转起来不卡
    rt = e["ring_t"] / 2
    s = BRepAlgoAPI_Fuse(s, cyl(S3 - 2 * rt, r0, r1)).Shape()
    tor = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(r0 + rt, Y0, Z0), gp_Dir(1, 0, 0)), S3 / 2 - rt, rt).Shape()
    s = BRepAlgoAPI_Fuse(s, tor).Shape()
    s = BRepAlgoAPI_Cut(s, cyl(e["bore"], e["tail_x0"] - 1, x_top + 1)).Shape()
    return s, segs


def write(shapes, path):
    doc = TDocStd_Document(TCollection_ExtendedString("d")); st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    for n, s in shapes:
        TDataStd_Name.Set_s(st.AddShape(s, False), TCollection_ExtendedString(n))
    w = STEPCAFControl_Writer(); w.SetNameMode(True); w.Transfer(doc, STEPControl_AsIs); w.Write(path)


if __name__ == "__main__":
    s, segs = build()
    write([("黑套筒", s)], sys.argv[1] if len(sys.argv) > 1 else "黑套筒.step")
    for d, a, b in segs:
        print(f"Ø{d:<5} X {a:7.2f} → {b:7.2f}  长 {b-a:.1f}")
