# STEP 가져오기 (작업 109, 118)의 시험 파일과 기준값을 OpenCASCADE로 만든다.
# 실행: pip install cadquery-ocp==7.9.3.1.1 && python benchmarks/opencascade/step_reference.py <시험 자료 폴더> <기준값 파일> <예제 폴더>
# 기준값 파일 한 줄: 이름 | 부피 (m³) | 점 (x y z, m)과 부호 거리 (m, 안 음수) 되풀이
import math
import random
import re
import sys

from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import (BRepBuilderAPI_Copy, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeVertex,
                                BRepBuilderAPI_MakeWire, BRepBuilderAPI_NurbsConvert, BRepBuilderAPI_Transform)
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder,
                             BRepPrimAPI_MakeRevol, BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus)
from OCP.GC import GC_MakeArcOfCircle
from OCP.Geom import Geom_CylindricalSurface
from OCP.Geom2d import Geom2d_Line
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Dir2d, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Controller, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound

MM = 1e-3


def axes(x, y, z, dx=0, dy=0, dz=1):
    return gp_Ax2(gp_Pnt(x, y, z), gp_Dir(dx, dy, dz))


def box(x, y, z, a, b, c):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape()


def cylinder(frame, radius, height):
    return BRepPrimAPI_MakeCylinder(frame, radius, height).Shape()


def cut(base, tool):
    return BRepAlgoAPI_Cut(base, tool).Shape()


def pipe_tank():
    # examples/flow3d/pipe_tank.toml: 가는 관 (지름 4 mm) - 통 (지름 16 mm, 길이 16 mm) - 가는 관, 축 x, 전체 길이 40 mm.
    tank = cylinder(axes(12, 0, 0, 1, 0, 0), 8, 16)
    pipe = cylinder(axes(0, 0, 0, 1, 0, 0), 2, 40)
    fused = BRepAlgoAPI_Fuse(tank, pipe)
    fused.SimplifyResult()
    return fused.Shape()


def u_channel(start):
    # examples/coupling3d/cooling_circuit.toml의 물길: 지름 4 mm. 곧은 관 (x = start ~ 40 mm, y = ±6 mm) 둘을 반지름 6 mm로 굽은 관이 잇는다.
    legs = [cylinder(axes(start, y, 0, 1, 0, 0), 2, 40 - start) for y in (-6, 6)]
    bend = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(40, 0, 0), gp_Dir(0, 0, 1), gp_Dir(0, -1, 0)), 6, 2, math.pi).Shape()
    return BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(legs[0], bend).Shape(), legs[1]).Shape()


def quarter_ring(inner, outer, length):
    ring = cut(cylinder(axes(0, 0, 0), outer, length), cylinder(axes(0, 0, -10), inner, length + 20))
    ring = cut(ring, box(-2 * outer, -2 * outer, -10, 4 * outer, 2 * outer, length + 20))
    return cut(ring, box(-2 * outer, -2 * outer, -10, 2 * outer, 4 * outer, length + 20))


def press_fit():
    # examples/solid3d/press_fit.toml: 안쪽 고리의 바깥 반지름이 바깥 고리의 안 반지름 30 mm보다 0.03 mm 크다 (1/4, 길이 10 mm).
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    builder.Add(compound, quarter_ring(20, 30.03, 10))
    builder.Add(compound, quarter_ring(30, 45, 10))
    return compound


def parts_of(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    found = []
    while explorer.More():
        if not any(explorer.Current().IsSame(other) for other in found):
            found.append(explorer.Current())
        explorer.Next()
    return found


def all_edges_filleted(shape, radius):
    maker = BRepFilletAPI_MakeFillet(shape)
    for edge in parts_of(shape, TopAbs_EDGE):
        maker.Add(radius, TopoDS.Edge_s(edge))
    return maker.Shape()


def boss_fillet():
    # 판에 선 축의 밑동을 빙 두른 오목한 둥글기 (작업 197). OpenCASCADE는 이 면의 경계를 거꾸로 적는다.
    fused = BRepAlgoAPI_Fuse(box(0, 0, 0, 80, 50, 10), cylinder(axes(40, 25, 0), 16, 32))
    fused.SimplifyResult()
    maker = BRepFilletAPI_MakeFillet(fused.Shape())
    for edge in parts_of(fused.Shape(), TopAbs_EDGE):
        properties = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, properties)
        middle = properties.CentreOfMass()
        if abs(middle.Z() - 10) < 1e-6 and abs(middle.X() - 40) < 1e-6 and abs(middle.Y() - 25) < 1e-6:
            maker.Add(3, TopoDS.Edge_s(edge))
    return maker.Shape()


def helix_thread():
    # 피치 6 mm 나선 세 바퀴를 따라 사다리꼴 단면을 민다.
    surface = Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10)
    line = Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * math.pi, 6))
    edge = BRepBuilderAPI_MakeEdge(line, surface, 0, 3 * math.hypot(2 * math.pi, 6)).Edge()
    BRepLib.BuildCurve3d_s(edge)
    profile = BRepBuilderAPI_MakePolygon(gp_Pnt(9, 0, -1.5), gp_Pnt(12, 0, -0.7), gp_Pnt(12, 0, 0.7), gp_Pnt(9, 0, 1.5), True)
    pipe = BRepOffsetAPI_MakePipeShell(BRepBuilderAPI_MakeWire(edge).Wire())
    pipe.SetMode(gp_Dir(0, 0, 1))
    pipe.Add(profile.Wire())
    pipe.Build()
    pipe.MakeSolid()
    return pipe.Shape()


def placed(shape, angle, offset):
    turn = gp_Trsf()
    turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 3)), angle)
    move = gp_Trsf()
    move.SetTranslation(gp_Vec(*offset))
    return shape.Moved(TopLoc_Location(move.Multiplied(turn)))


def assembly():
    # 같은 기울어진 원기둥 두 개와 상자 하나. 서로 떨어져 있다.
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    pin = cylinder(axes(5, 3, 1, 1, 1, 1), 10, 30)
    builder.Add(compound, placed(pin, 0.7, (150, 0, 0)))
    builder.Add(compound, placed(pin, -0.4, (0, 120, 10)))
    builder.Add(compound, box(0, 0, 0, 100, 60, 40))
    return compound


def bracket():
    # 거울에 비추면 달라지는 부품: 한 모서리를 둥글린 상자에 비스듬한 구멍
    base = box(0, 0, 0, 40, 25, 15)
    maker = BRepFilletAPI_MakeFillet(base)
    maker.Add(6, TopoDS.Edge_s(parts_of(base, TopAbs_EDGE)[0]))
    return cut(maker.Shape(), cylinder(axes(28, 8, -10, 0.2, 0.1, 1), 4, 40))


def mirrored(shape):
    # 평면 x = 50 mm에 비춘다.
    mirror = gp_Trsf()
    mirror.SetMirror(gp_Ax2(gp_Pnt(50, 0, 0), gp_Dir(1, 0, 0)))
    return BRepBuilderAPI_Transform(shape, mirror, True).Shape()


def add_mirrored_copy(path):
    # OpenCASCADE는 거울 배치를 쓰지 않으므로 MAPPED_ITEM을 손으로 붙인다: x → 100 − x
    text = open(path).read()
    representation, context = re.search(r"#(\d+) = ADVANCED_BREP_SHAPE_REPRESENTATION\('',\([^)]*\),#(\d+)\);", text).groups()
    records = """#9001=CARTESIAN_POINT('',(0.,0.,0.)); #9002=DIRECTION('',(0.,0.,1.)); #9003=DIRECTION('',(1.,0.,0.));
#9004=AXIS2_PLACEMENT_3D('',#9001,#9002,#9003); #9005=REPRESENTATION_MAP(#9004,#%s);
#9006=CARTESIAN_POINT('',(100.,0.,0.)); #9007=DIRECTION('',(-1.,0.,0.)); #9008=DIRECTION('',(0.,1.,0.));
#9009=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#9007,#9008,#9006,1.,#9002);
#9010=MAPPED_ITEM('',#9005,#9004); #9011=MAPPED_ITEM('',#9005,#9009);
#9012=SHAPE_REPRESENTATION('',(#9004,#9010,#9011),#%s);
""" % (representation, context)
    head, tail = text.rsplit("ENDSEC;", 1)
    open(path, "w").write(head + records + "ENDSEC;" + tail)


def separate_faces(shape):
    # 면마다 꼭짓점과 모서리를 따로 가진 곡면 모음
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    for index, face in enumerate(parts_of(shape, TopAbs_FACE)):
        copied = BRepBuilderAPI_Copy(face).Shape()
        builder.Add(compound, copied.Reversed() if index % 2 else copied)
    return compound


def write_step(path, shape, unit="MM", as_assembly=False):
    if not Interface_Static.SetCVal_s("write.step.unit", unit):
        raise RuntimeError("STEP unit was not set")
    Interface_Static.SetIVal_s("write.step.assembly", 1 if as_assembly else 0)
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    writer.Write(path)


def reference_line(name, shape, box_lo, box_hi, count=12):
    properties = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, properties, 1e-9)
    values = [properties.Mass() * MM**3]
    solids = parts_of(shape, TopAbs_SOLID)
    shells = parts_of(shape, TopAbs_SHELL)
    random.seed(1)
    for _ in range(count):
        p = [random.uniform(lo, hi) for lo, hi in zip(box_lo, box_hi)]
        vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()
        distance = min(BRepExtrema_DistShapeShape(vertex, shell).Value() for shell in shells)
        inside = any(BRepClass3d_SolidClassifier(solid, gp_Pnt(*p), 1e-9).State() == TopAbs_IN for solid in solids)
        values += [x * MM for x in p] + [(-distance if inside else distance) * MM]
    return name + " | " + " ".join("%.15g" % value for value in values)


def quarter_turn(corners, fillet_middle=None):
    """(r, z) 꼭짓점을 이은 면을 z축으로 90도 돌린다. fillet_middle이 있으면 셋째 변은 그 점을 지나는 원호다."""
    points = [gp_Pnt(r, 0, z) for r, z in corners]
    wire = BRepBuilderAPI_MakeWire()
    for i, start in enumerate(points):
        end = points[(i + 1) % len(points)]
        if i == 2 and fillet_middle is not None:
            middle = gp_Pnt(fillet_middle[0], 0, fillet_middle[1])
            wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(start, middle, end).Value()).Edge())
        else:
            wire.Add(BRepBuilderAPI_MakeEdge(start, end).Edge())
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.pi / 2).Shape()


def write_quarter_bolt(directory):
    """머리 밑에 반지름 0.4 mm의 둥글기가 있는 볼트와 판의 4분의 1 (작업 191)."""
    radius = 0.4
    inset = radius * (1 - math.sqrt(0.5))
    bolt = quarter_turn([(0, -8), (5, -8), (5, 8 - radius), (5 + radius, 8), (8, 8), (8, 14), (0, 14)], (5 + inset, 8 - inset))
    plate = quarter_turn([(5.5, 0), (15, 0), (15, 8), (5.5, 8)])
    write_step(directory + "/quarter_bolt_fillet.step", bolt, "MM", False)
    write_step(directory + "/quarter_bolt_plate.step", plate, "MM", False)


def main():
    data_directory, reference_path, example_directory = sys.argv[1:4]
    # 먼저 초기화해야 아래의 단위 설정이 먹는다.
    STEPControl_Controller.Init_s()
    torus_half = cut(BRepPrimAPI_MakeTorus(axes(0, 0, 0), 20, 6).Shape(), box(0, -40, -40, 80, 80, 80))
    shapes = {
        # 이름: (형상, 거리 비교점을 뽑는 상자의 두 모서리 (mm), 파일 단위)
        "box_inch": (box(0, 0, 0, 100, 60, 40), (-10, -6, -4), (110, 66, 44), "INCH"),
        "cone_cut": (cut(BRepPrimAPI_MakeCone(axes(0, 0, 0), 10, 0, 20).Shape(), box(0, -30, -30, 60, 60, 60)),
                     (-11, -11, -2), (2, 11, 22), "MM"),
        "fillet_box": (all_edges_filleted(box(0, 0, 0, 40, 30, 20), 3), (-4, -3, -2), (44, 33, 22), "MM"),
        "boss_fillet": (boss_fillet(), (-4, -3, -2), (84, 53, 36), "MM"),
        "helix_thread": (helix_thread(), (-13, -13, -3), (13, 13, 21), "MM"),
        "nurbs_torus_cut": (BRepBuilderAPI_NurbsConvert(torus_half).Shape(), (-28, -28, -7), (3, 28, 7), "MM"),
        "shell_void": (cut(box(0, 0, 0, 40, 40, 40), box(10, 10, 10, 20, 20, 20)), (-4, -4, -4), (44, 44, 44), "MM"),
        "sphere_drilled": (cut(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 20).Shape(), cylinder(axes(5, 0, -30), 4, 60)),
                           (-22, -22, -22), (22, 22, 22), "MM"),
        "assembly": (assembly(), (-10, -10, -10), (180, 150, 60), "MM"),
    }
    lines = []
    for name, (shape, box_lo, box_hi, unit) in shapes.items():
        write_step(data_directory + "/" + name + ".step", shape, unit, name == "assembly")
        lines.append(reference_line(name, shape, box_lo, box_hi))
    # 부품과 거울에 비춘 부품
    write_step(data_directory + "/mirrored_pair.step", bracket())
    add_mirrored_copy(data_directory + "/mirrored_pair.step")
    pair = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(pair)
    builder.Add(pair, bracket())
    builder.Add(pair, mirrored(bracket()))
    lines.append(reference_line("mirrored_pair", pair, (-5, -5, -5), (105, 30, 20), 24))
    # 곡면만 있는 모형: 면이 모두 떨어져 있고 방향이 섞여 있다. 안에 빈 곳이 있다.
    hollow = cut(bracket(), box(4, 10, 4, 10, 8, 6))
    write_step(data_directory + "/loose_faces.step", separate_faces(hollow))
    lines.append(reference_line("loose_faces", hollow, (-5, -5, -5), (45, 30, 20), 24))
    with open(reference_path, "w") as output:
        output.write("\n".join(lines) + "\n")
    # examples/heat3d/plate_hole.toml과 같은 판: 100×60×10 mm, 구멍 반지름 8 mm.
    plate = cut(box(-50, -30, -5, 100, 60, 10), cylinder(axes(-20, 5, -10), 8, 20))
    write_step(example_directory + "/plate_hole.step", plate, "MM", False)
    # examples/solid3d/pressure_tube.toml의 1/4 관: 안 반지름 20 mm, 바깥 반지름 40 mm, 길이 10 mm.
    tube = cut(cut(cylinder(axes(0, 0, 0), 40, 10), cylinder(axes(0, 0, -10), 20, 30)), box(-50, -50, -10, 100, 50, 30))
    tube = cut(tube, box(-50, -50, -10, 50, 100, 30))
    write_step(example_directory + "/quarter_tube.step", tube, "MM", False)
    write_step(example_directory + "/press_fit.step", press_fit(), "MM", True)
    write_step(example_directory + "/pipe_tank.step", pipe_tank(), "MM", False)
    # straight_pipe.step (지름 10 mm, 길이 40 mm, x축)을 둘러싸는 고체: 바깥지름 16 mm의 관 벽과, 물길이 있는 냉각판 40×30×16 mm.
    channel = cylinder(gp_Ax2(gp_Pnt(-10, 0, 0), gp_Dir(1, 0, 0)), 5, 60)
    wall = cut(cylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 8, 40), channel)
    write_step(example_directory + "/pipe_wall.step", wall, "MM", False)
    write_step(example_directory + "/cooling_plate.step", cut(box(0, -15, -8, 40, 30, 16), channel), "MM", False)
    # 1D 회로에 잇는 부품 (작업 128): 가는 곧은 관 (지름 2 mm, 길이 40 mm, x축), U자 물길과 그 물길이 있는 판 52×28×10 mm.
    write_step(example_directory + "/narrow_pipe.step", cylinder(axes(0, 0, 0, 1, 0, 0), 1, 40), "MM", False)
    write_step(example_directory + "/u_channel.step", u_channel(0), "MM", False)
    write_step(example_directory + "/u_channel_plate.step", cut(box(0, -14, -5, 52, 28, 10), u_channel(-5)), "MM", False)
    write_quarter_bolt(example_directory)


main()
