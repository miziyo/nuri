# STEP 가져오기 (작업 109)의 시험 파일과 기준값을 OpenCASCADE로 만든다.
# 실행: pip install cadquery-ocp==7.9.3.1.1 && python benchmarks/opencascade/step_reference.py <시험 자료 폴더> <기준값 파일> <예제 폴더>
# 기준값 파일 한 줄: 이름 | 부피 (m³) | 점 (x y z, m)과 부호 거리 (m, 안 음수) 되풀이
import math
import random
import sys

from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeVertex,
                                BRepBuilderAPI_MakeWire, BRepBuilderAPI_NurbsConvert)
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder,
                             BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus)
from OCP.Geom import Geom_CylindricalSurface
from OCP.Geom2d import Geom2d_Line
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Dir2d, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Controller, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_IN, TopAbs_SHELL, TopAbs_SOLID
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
    with open(reference_path, "w") as output:
        output.write("\n".join(lines) + "\n")
    # examples/heat3d/plate_hole.toml과 같은 판: 100×60×10 mm, 구멍 반지름 8 mm.
    plate = cut(box(-50, -30, -5, 100, 60, 10), cylinder(axes(-20, 5, -10), 8, 20))
    write_step(example_directory + "/plate_hole.step", plate, "MM", False)
    # examples/solid3d/pressure_tube.toml의 1/4 관: 안 반지름 20 mm, 바깥 반지름 40 mm, 길이 10 mm.
    tube = cut(cut(cylinder(axes(0, 0, 0), 40, 10), cylinder(axes(0, 0, -10), 20, 30)), box(-50, -50, -10, 100, 50, 30))
    tube = cut(tube, box(-50, -50, -10, 50, 100, 30))
    write_step(example_directory + "/quarter_tube.step", tube, "MM", False)


main()
