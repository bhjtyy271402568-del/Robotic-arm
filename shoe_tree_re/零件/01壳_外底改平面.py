#!/usr/bin/env python3
"""把 01 黑壳最大的外表面（外底）改成平面，边缘倒圆。只做试装和预览，正式修改在 SolidWorks 里做。
平面取法：过长槽中线（Z=-16.5）上 X=17.75 和 X=107.75 两处现有外底点，且平行 Z 轴。
这样已定版的“纵肋高 5.5 / 11.5（从两端中线处外底量）”保持不变。
做法：沿外形轮廓做一块垫板补到平面（外底比平面高的地方被补平），比平面低的鼓出部分被削平；垫板外沿倒圆 R=EDGE_R。
"""
import sys, math
sys.path.insert(0, '../tools')
from step_check import load_parts
import numpy as np
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import unary_union
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepIntCurveSurface import BRepIntCurveSurface_Inter
from OCP.gp import gp_Pln, gp_Pnt, gp_Dir, gp_Vec, gp_Lin, gp_Trsf, gp_Ax1
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.GeomAbs import GeomAbs_Plane

EDGE_R, PAD_T = 1.8, 6.0


def outer_y(shell, x, z):
    it = BRepIntCurveSurface_Inter(); it.Init(shell, gp_Lin(gp_Pnt(x, 5, z), gp_Dir(0, -1, 0)), 1e-6); ys = []
    while it.More(): ys.append(it.Pnt().Y()); it.Next()
    return min(ys)


def outline(shell, y=-12.0):
    sec = BRepAlgoAPI_Section(shell, gp_Pln(gp_Pnt(0, y, 0), gp_Dir(0, 1, 0))); sec.Build()
    pts = []; ex = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while ex.More():
        d = GCPnts_QuasiUniformDeflection(BRepAdaptor_Curve(TopoDS.Edge(ex.Current())), 0.05)
        pts += [(d.Value(i).X(), d.Value(i).Z()) for i in range(1, d.NbPoints() + 1)]; ex.Next()
    pts = np.array(pts)
    # 外轮廓：点集凹包近似 → 用细线段缓冲后取外边界
    from shapely.geometry import MultiPoint, LineString
    poly = unary_union([LineString(pts[i:i + 2]).buffer(0.6) for i in range(len(pts) - 1) if np.hypot(*(pts[i + 1] - pts[i])) < 2])
    polys = list(poly.geoms) if isinstance(poly, MultiPolygon) else [poly]
    big = max(polys, key=lambda p: Polygon(p.exterior).area)
    outer = Polygon(big.exterior).buffer(-0.6).simplify(0.05)
    # 只要机身部分（去掉上方销耳和下方前掌臂）
    from shapely.geometry import box
    return outer.intersection(box(-1, -47.6, 160, 0.0))


def build(shell):
    a1, a2 = outer_y(shell, 17.75, -16.5), outer_y(shell, 107.75, -16.5)
    b = (a2 - a1) / 90.0; a = a1 - b * 17.75
    ang = math.atan(b)
    poly = outline(shell)
    if not isinstance(poly, Polygon): poly = max(poly.geoms, key=lambda p: p.area)
    # 垫板：按外轮廓在平面上做一块厚 PAD_T 的板，外沿用多层截面放样出 R=EDGE_R 的圆角
    try:
        from OCP.TColgp import TColgp_HArray1OfPnt
    except ImportError:
        from OCP.collections import HArray1_gp_Pnt as TColgp_HArray1OfPnt
    from OCP.GeomAPI import GeomAPI_Interpolate
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    def wire_at(pg, h, n=160):
        ring = pg.exterior; L = ring.length
        cs = [ring.interpolate(i * L / n).coords[0] for i in range(n)]
        arr = TColgp_HArray1OfPnt(1, n)
        for i, (x, z) in enumerate(cs): arr.SetValue(i + 1, gp_Pnt(x, h, z))
        ip = GeomAPI_Interpolate(arr, True, 1e-6); ip.Perform()
        return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ip.Curve()).Edge()).Wire()
    base = poly.buffer(0.5).buffer(-0.5).simplify(0.2)
    th = BRepOffsetAPI_ThruSections(True, False)
    for k in range(7):
        q = math.radians(90 * k / 6)
        inset = EDGE_R * (1 - math.sin(q)); h = EDGE_R * (1 - math.cos(q))
        pg = base.buffer(-inset, join_style=1) if inset > 1e-6 else base
        if not isinstance(pg, Polygon): pg = max(pg.geoms, key=lambda p: p.area)
        th.AddWire(wire_at(pg, h))
    th.AddWire(wire_at(base, PAD_T))
    th.Build()
    pad = th.Shape()
    tr = gp_Trsf(); tr.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), ang)   # 局部 Y=0 → 倾斜平面
    tr2 = gp_Trsf(); tr2.SetTranslation(gp_Vec(0, a, 0))
    pad = BRepBuilderAPI_Transform(BRepBuilderAPI_Transform(pad, tr).Shape(), tr2).Shape()
    def slab(y_off, t):                                                     # 倾斜平面局部坐标里 y_off 起、厚 t 的大板
        bx = BRepPrimAPI_MakeBox(gp_Pnt(-50, y_off, -100), 300, t, 200).Shape()
        return BRepBuilderAPI_Transform(BRepBuilderAPI_Transform(bx, tr).Shape(), tr2).Shape()
    # 垫板减去壳体后剩下的“空气”分两类：贴着平面的（外底下面的缝，要补实）和不贴平面的（壳体内腔，不能补）
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    air = BRepAlgoAPI_Cut(pad, shell).Shape()
    near = slab(0, 0.6); fill = []
    ex = TopExp_Explorer(air, TopAbs_SOLID)
    while ex.More():
        s = ex.Current()
        from OCP.Bnd import Bnd_Box
        from OCP.BRepBndLib import BRepBndLib
        bb = Bnd_Box(); BRepBndLib.AddOptimal_s(s, bb, False, False)
        lo, hi = bb.CornerMin(), bb.CornerMax()
        g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g)
        # 贴着平面：块的最低点不高于其 X 范围内平面的最低处 + 0.3（平面沿 +X 变低）
        if g.Mass() > 0.5 and lo.Y() <= a + b * hi.X() + 0.3: fill.append(s)
        ex.Next()
    new = shell
    for s in fill: new = BRepAlgoAPI_Fuse(new, s).Shape()
    new = BRepAlgoAPI_Cut(new, slab(-30, 30)).Shape()                       # 削掉比平面低（鼓出）的部分
    print('补实块数', len(fill))
    return new, (a, b, math.degrees(ang))


if __name__ == "__main__":
    import importlib.util
    spec = importlib.util.spec_from_file_location('tt', '黑套筒.py'); tt = importlib.util.module_from_spec(spec); spec.loader.exec_module(tt)
    spec2 = importlib.util.spec_from_file_location('gg', '01壳_加凸环槽.py'); gg = importlib.util.module_from_spec(spec2); spec2.loader.exec_module(gg)
    shell = load_parts(sys.argv[1])[0][1]
    shell, _ = gg.build(shell)
    new, (a, b, deg) = build(shell)
    sl, _ = tt.build()
    tt.write([('黑壳_螺母侧_外底平面+凸环槽', new)], '01壳_外底平面+凸环槽.step')
    tt.write([('黑壳_螺母侧_外底平面+凸环槽', new), ('黑套筒', sl)], '试装_01壳+套筒.step')
    print(f'外底平面：Y = {a:.3f} + ({b:.5f})·X，沿长度倾斜 {deg:.2f}°，平行 Z 轴；边缘倒圆 R{EDGE_R}')
