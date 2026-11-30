#!/usr/bin/env python3
"""在 01 黑壳下端加一道内挡壁，和原下端壁一起形成凸环槽（照片：壳体下端的槽，凸环卡在里面）。
只用于试装和给 Codex 参考；正式修改在 SolidWorks 里做。
槽：下端壁内侧面 X=4.4 起，槽宽 = 凸环厚 3 + 间隙 0.5 → 内挡壁 X 7.9–9.9（壁厚 2，同肋厚），
内挡壁中间开 Ø18.6 半圆口（与下端壁同径、同轴，轴线 Y=0, Z=-16.5）。
"""
import sys
sys.path.insert(0, '../tools')
from step_check import load_parts
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir
GROOVE_X0, RING_T, CLEAR, WALL_T = 4.4, 3.0, 0.5, 2.0
def build(shell):
    x0 = GROOVE_X0 + RING_T + CLEAR
    wall = BRepPrimAPI_MakeBox(gp_Pnt(x0, -16.6, -31.0), WALL_T, 16.6, 29.0).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x0 - 1, 0, -16.5), gp_Dir(1, 0, 0)), 18.6 / 2, WALL_T + 2).Shape()
    wall = BRepAlgoAPI_Cut(wall, hole).Shape()
    return BRepAlgoAPI_Fuse(shell, wall).Shape(), (x0, x0 + WALL_T)
if __name__ == "__main__":
    import importlib.util
    spec = importlib.util.spec_from_file_location('tt', '黑套筒.py'); tt = importlib.util.module_from_spec(spec); spec.loader.exec_module(tt)
    shell = load_parts(sys.argv[1])[0][1]
    new, xs = build(shell)
    sl, _ = tt.build()
    tt.write([('黑壳_螺母侧_加凸环槽', new)], '01壳_加凸环槽.step')
    tt.write([('黑壳_螺母侧_加凸环槽', new), ('黑套筒', sl)], '试装_01壳+套筒.step')
    print('内挡壁 X', xs)
