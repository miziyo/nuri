# NuriCAD의 형상 엔진 프로그램: 만드는 순서 (TOML, mm)를 읽어 OpenCASCADE로 형상을 만들고, 이름이 있는 STEP과 잰 값을 쓴다.
# 실행: python open_cascade_worker.py <plan.toml> <결과.step> <report.toml>
# 필요한 것: Python 3.11 이상, cadquery-ocp-novtk 7.9.3.1.1
import json
import math
import re
import sys
import tomllib

from OCP.Bnd import Bnd_Box
from OCP.BOPAlgo import BOPAlgo_MakerVolume
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse, BRepAlgoAPI_Splitter
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_RightCorner, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, \
    BRepBuilderAPI_MakeVertex, BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing, BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffset import BRepOffset_Skin
from OCP.BRepOffsetAPI import BRepOffsetAPI_DraftAngle, BRepOffsetAPI_MakeOffset, BRepOffsetAPI_MakeOffsetShape, BRepOffsetAPI_MakePipeShell, BRepOffsetAPI_MakeThickSolid, BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.Font import Font_FA_Bold, Font_FA_Regular, Font_StrictLevel_Any
from OCP.GC import GC_MakeArcOfCircle
from OCP.Geom import Geom_BezierCurve, Geom_CylindricalSurface
from OCP.Geom2d import Geom2d_Line
from OCP.GeomAPI import GeomAPI_Interpolate, GeomAPI_PointsToBSpline
from OCP.GeomAbs import GeomAbs_Arc, GeomAbs_Circle, GeomAbs_C2, GeomAbs_Cone, GeomAbs_Intersection, GeomAbs_Plane
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Circ, gp_Dir, gp_Dir2d, gp_Elips, gp_Lin, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Interface import Interface_Static
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.IFSelect import IFSelect_RetDone
from OCP.NCollection import NCollection_Utf8String
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCP.StdPrs import StdPrs_BRepFont, StdPrs_BRepTextBuilder
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID, TopAbs_WIRE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TCollection import TCollection_AsciiString
from OCP.TColgp import TColgp_Array1OfPnt, TColgp_HArray1OfPnt
from OCP.TColStd import TColStd_Array1OfReal
from OCP.TopTools import TopTools_HSequenceOfShape, TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListOfShape

# 스케치 평면마다 (가로 축, 세로 축, 법선 축)의 번호. 면 위의 스케치도 법선 축이 같은 평면을 쓴다.
PLANE_AXES = {"xy": (0, 1, 2), "xz": (0, 2, 1), "yz": (1, 2, 0)}
PLANE_OF_NORMAL = {2: "xy", 1: "xz", 0: "yz"}
AXIS_ALIGNED = 1 - 1e-9
COPLANAR_MM = 1e-6
SMALLEST_CHANGE = 1e-12  # 이보다 작은 부피 변화 (앞 부피에 대한 비)는 바뀐 것이 없다고 본다
SMALLEST_OVERLAP = 1e-9  # 이보다 작은 겹침 (작은 부품의 부피에 대한 비)은 닿기만 한 것으로 본다
TOUCHING_MM = 1e-6  # 이보다 가까운 두 조각은 닿은 것으로 본다
SEWING_MM = 1e-3  # 흩어진 면을 꿰맬 때 메우는 틈
VOLUME_ERROR = 1e-6  # 부피를 적분할 때의 허용 오차 (비율)
AREA_ERROR = 1e-9  # 평평한 면의 넓이를 적분할 때의 허용 오차 (비율)
MATCH = 0.01  # Nuri와 엔진이 잰 면의 넓이와 중심이 이만큼 (비율) 다르면 다른 면으로 본다
NO_EFFECT = "this step changes nothing"


class StepError(Exception):
    """만들 수 없는 작업. where는 모델 파일의 자리다."""

    def __init__(self, code, message, where, hint=""):
        super().__init__(message)
        self.code, self.message, self.where, self.hint = code, message, where, hint


class NamedShape:
    """형상과 그 면의 이름. names는 (면, 이름)의 목록이다."""

    def __init__(self, shape, names):
        self.shape = shape
        self.names = names

    def name_of(self, face):
        for known, name in self.names:
            if known.IsSame(face):
                return name
        return None

    def find(self, name, where):
        found = [face for face, known in self.names if known == name]
        if not found:
            available = ", ".join(sorted({known for _, known in self.names}))
            raise StepError("no_face", f'no face is named "{name}" at this step', where, f"Available: {available}")
        return found


def explore(shape, kind, cast):
    explorer = TopExp_Explorer(shape, kind)
    found = []
    while explorer.More():
        found.append(cast(explorer.Current()))
        explorer.Next()
    return found


def faces_of(shape):
    return explore(shape, TopAbs_FACE, TopoDS.Face_s)


def solids_of(shape):
    return explore(shape, TopAbs_SOLID, TopoDS.Solid_s)


def exact_volume(shape):
    """사용자에게 알리는 부피. 면마다 z=0 평면까지의 부피를 부호와 함께 더한다.

    GK 적분은 면의 안쪽만 나누고 테두리는 나누지 않는다. 테두리에 긴 곡선이 있는 평평한 면에서 0.01%까지 틀린다.
    그래서 평평한 면은 테두리도 나누는 넓이 적분으로 셈한다.
    """
    ground = gp_Pln(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
    total = 0.0
    for face in faces_of(shape):
        properties = GProp_GProps()
        normal = flat_normal(face)
        if normal is None:
            BRepGProp.VolumePropertiesGK_s(face, properties, ground, VOLUME_ERROR, False, True, False, False, False)
            total += properties.Mass()
        else:
            BRepGProp.SurfaceProperties_s(face, properties, AREA_ERROR)
            total += properties.Mass() * properties.CentreOfMass().Z() * normal[2]
    return total


def volume_of(shape):
    """작업이 형상을 바꿨는지 보는 빠른 부피. 매끈한 곡선이 한 바퀴 도는 곡면에서는 0.5%까지 틀린다."""
    properties = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, properties)
    return properties.Mass()


def bounds_of(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    values = box.Get()
    return list(values[:3]), list(values[3:])


def carried_names(operation, sources, result):
    """앞 형상의 면 이름을 연산의 이력 (Modified, IsDeleted)으로 새 형상에 옮긴다."""
    carried = []
    for face, name in sources:
        if operation.IsDeleted(face):
            continue
        changed = list(operation.Modified(face)) or [face]
        carried += [(TopoDS.Face_s(piece), name) for piece in changed]
    lookup = NamedShape(result, carried)
    return [(face, lookup.name_of(face)) for face in faces_of(result)]


def simplified(shape):
    """입체가 하나면 묶음 (compound)을 벗긴다."""
    solids = solids_of(shape)
    return solids[0] if len(solids) == 1 else shape


def finish(step, shape, names):
    """단계의 결과를 검사한다: 입체가 있는지, 형상이 올바른지, 이름 없는 면이 없는지."""
    where = f"feature.{step['id']}"
    if not solids_of(shape):
        raise StepError("empty_shape", "nothing is left after this step", where)
    if not BRepCheck_Analyzer(shape).IsValid():
        raise StepError("invalid_shape", "the shape engine made an invalid shape", where, "Change the size or position a little.")
    # 엔진의 검사를 통과해도 면이 스스로 접힌 형상이 있다 (기울어진 두 스케치 잇기의 껍질). 접힌 면은 넓이가 0보다 작다.
    folded = sorted({str(name) for face, name in names if face_entry(face, "")["area_mm2"] <= 0})
    if folded:
        raise StepError("invalid_shape", f"the shape engine folded these faces: {', '.join(folded)}", where,
                        "Change the size a little, or build the shape another way. For a hollow loft, cut with a second loft.")
    if any(name is None for _, name in names):
        raise StepError("lost_name", "a face lost its name", where)
    return NamedShape(shape, names)


def unit_axis(axis):
    return [1.0 if index == axis else 0.0 for index in range(3)]


def dot(first, second):
    return sum(a * b for a, b in zip(first, second))


def cross(first, second):
    return [first[1] * second[2] - first[2] * second[1], first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0]]


class Frame:
    """스케치 평면: 2D 점 (a, b)를 3D 점 origin + a·across + b·up으로 옮긴다.

    처음의 origin은 offset·normal이다. 평면을 돌리면 (turned) 그 위의 좌표도 종이처럼 함께 돈다.
    outward는 면의 바깥 방향이다 (normal의 +1 또는 -1, 평면이면 +1).
    """

    def __init__(self, across, up, normal, offset, outward=1, origin=None):
        self.across, self.up, self.normal = across, up, normal
        self.origin = origin or [offset * value for value in normal]
        self.outward = outward
        # xz 평면은 가로 × 세로가 법선 (y)의 반대 방향이다.
        self.turn = math.copysign(1.0, dot(cross(across, up), normal))

    @classmethod
    def on_plane(cls, plane, offset, outward=1):
        return cls(*[unit_axis(axis) for axis in PLANE_AXES[plane]], offset, outward)

    @classmethod
    def on_slope(cls, normal, offset):
        """x, y, z에 나란하지 않은 면. 가로는 수평이고 (z × normal), 세로는 비탈을 올라간다 (normal × 가로)."""
        level = math.hypot(normal[0], normal[1])
        across = [-normal[1] / level, normal[0] / level, 0.0]
        return cls(across, cross(normal, across), normal, offset)

    @classmethod
    def through(cls, first, second, third):
        """세 점을 지나는 평면. 원점은 first, 가로는 second 쪽, 세로는 third가 있는 쪽이다."""
        side = [b - a for a, b in zip(first, second)]
        normal = cross(side, [b - a for a, b in zip(first, third)])
        across, normal = [[value / math.hypot(*way) for value in way] for way in (side, normal)]
        return cls(across, cross(normal, across), normal, 0.0, origin=list(first))

    def point(self, pair, along=0.0):
        return gp_Pnt(*[start + pair[0] * a + pair[1] * b + along * c
                        for start, a, b, c in zip(self.origin, self.across, self.up, self.normal)])

    def vector(self, length):
        return gp_Vec(*[length * value for value in self.normal])

    def lifted(self, distance):
        """바깥 방향으로 distance만큼 띄운 평면"""
        origin = [start + self.outward * distance * value for start, value in zip(self.origin, self.normal)]
        return Frame(self.across, self.up, self.normal, 0.0, self.outward, origin)

    def turned(self, transform):
        """transform (회전)으로 돌린 평면"""
        ways = []
        for way in (self.across, self.up, self.normal):
            turned = gp_Vec(*way).Transformed(transform)
            ways.append([turned.X(), turned.Y(), turned.Z()])
        origin = gp_Pnt(*self.origin).Transformed(transform)
        return Frame(*ways, 0.0, self.outward, [origin.X(), origin.Y(), origin.Z()])


def flat_normal(face):
    """평평한 면의 바깥 방향. 평평하지 않으면 None이다."""
    surface = BRepAdaptor_Surface(face)
    if surface.GetType() != GeomAbs_Plane:
        return None
    direction = surface.Plane().Axis().Direction()
    flips = (not surface.Plane().Direct()) != (face.Orientation() == TopAbs_REVERSED)
    return [(-value if flips else value) for value in (direction.X(), direction.Y(), direction.Z())]


def frame_on_face(current, name, where):
    """이름이 같은 면들이 한 평면에 있을 때만 스케치를 놓는다."""
    frames = []
    for face in current.find(name, where):
        normal = flat_normal(face)
        if normal is None:
            raise StepError("not_flat", f'"{name}" is not flat', where)
        location = BRepAdaptor_Surface(face).Plane().Location()
        frames.append((normal, [location.X(), location.Y(), location.Z()]))
    normal, location = frames[0]
    for other, place in frames[1:]:
        height = dot(normal, place) - dot(normal, location)
        if dot(normal, other) < AXIS_ALIGNED or abs(height) > COPLANAR_MM:
            raise StepError("not_flat", f'the pieces of "{name}" are not in one plane', where)
    axis = max(range(3), key=lambda index: abs(normal[index]))
    if abs(normal[axis]) < AXIS_ALIGNED:
        return Frame.on_slope(normal, dot(normal, location))
    return Frame.on_plane(PLANE_OF_NORMAL[axis], location[axis], math.copysign(1, normal[axis]))


def ellipse_of(entry, frame, along, turn):
    """축이 스케치의 가로와 세로인 타원. turn이 양수이면 2D에서 시계 반대 방향으로 돈다."""
    across, up = entry["radii_mm"]
    # 엔진의 타원은 긴 축을 기준으로 적는다.
    long_way = frame.across if across >= up else frame.up
    axes = gp_Ax2(frame.point(entry["center_mm"], along), gp_Dir(frame.vector(frame.turn * turn)), gp_Dir(*long_way))
    return gp_Elips(axes, max(across, up), min(across, up))


def ellipse_edge(entry, start, end, frame, along):
    """start에서 end까지 타원의 짧은 쪽 호"""
    center = entry["center_mm"]
    first, second = [[point[0] - center[0], point[1] - center[1]] for point in (start, end)]
    turn = math.copysign(1.0, first[0] * second[1] - first[1] * second[0])
    return BRepBuilderAPI_MakeEdge(ellipse_of(entry, frame, along, turn), frame.point(start, along), frame.point(end, along)).Edge()


def spline_edge(entry, start, frame, along):
    """start에서 끝점까지, 적힌 점을 모두 지나는 매끈한 곡선"""
    points = [start, *entry["spline_mm"], entry["to"]]
    if "fit_mm" in entry:
        array = TColgp_Array1OfPnt(1, len(points))
    else:
        array = TColgp_HArray1OfPnt(1, len(points))
    for number, point in enumerate(points, start=1):
        array.SetValue(number, frame.point(point, along))
    if "fit_mm" in entry:
        # 식에서 고른 촘촘한 점이다. 점마다 조각을 만들지 않고, 정한 오차 안에서 적은 조각으로 맞춘다.
        fitted = GeomAPI_PointsToBSpline(array, 3, 8, GeomAbs_C2, entry["fit_mm"])
        return BRepBuilderAPI_MakeEdge(fitted.Curve()).Edge()
    maker = GeomAPI_Interpolate(array, False, 1e-9)
    maker.Perform()
    return BRepBuilderAPI_MakeEdge(maker.Curve()).Edge()


def bezier_edge(entry, start, frame, along):
    """조절점이 끌어당기는 곡선. 무게가 있으면 유리 베지에 곡선이다."""
    points = [start, *entry["bezier_mm"], entry["to"]]
    poles, weights = TColgp_Array1OfPnt(1, len(points)), TColStd_Array1OfReal(1, len(points))
    for number, (point, weight) in enumerate(zip(points, entry["weights"]), start=1):
        poles.SetValue(number, frame.point(point, along))
        weights.SetValue(number, weight)
    return BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles, weights)).Edge()


def profile_wire(loop, frame, along, where):
    """닫힌 윤곽 하나의 선 (wire)과, 변마다 (모서리, 선 id)를 만든다."""
    maker = BRepBuilderAPI_MakeWire()
    edges = []
    if "circle" in loop:
        circle = loop["circle"]
        normal = gp_Dir(frame.vector(frame.turn))  # 2D에서 시계 반대 방향으로 돌게 한다.
        edge = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(frame.point(circle["center_mm"], along), normal), circle["radius_mm"])).Edge()
        maker.Add(edge)
        edges.append((maker.Edge(), circle["id"]))
        return maker.Wire(), edges
    if "ellipse" in loop:
        maker.Add(BRepBuilderAPI_MakeEdge(ellipse_of(loop["ellipse"], frame, along, 1.0)).Edge())
        edges.append((maker.Edge(), loop["ellipse"]["id"]))
        return maker.Wire(), edges
    start = loop.get("start_mm") or loop["edges"][-1]["to"]  # 열린 선 (길)에는 시작점이 따로 있다.
    for entry in loop["edges"]:
        end = entry["to"]
        line_where = f"{where}.lines.{entry['id']}"
        if math.dist(start, end) < 1e-6 and "spline_mm" not in entry and "bezier_mm" not in entry:
            raise StepError("short_line", f'the line "{entry["id"]}" has no length', line_where)
        if "through" in entry:
            arc = GC_MakeArcOfCircle(frame.point(start, along), frame.point(entry["through"], along), frame.point(end, along))
            if not arc.IsDone():
                raise StepError("bad_arc", "the three points of the arc are on one line", line_where)
            edge = BRepBuilderAPI_MakeEdge(arc.Value()).Edge()
        elif "radii_mm" in entry:
            edge = ellipse_edge(entry, start, end, frame, along)
        elif "spline_mm" in entry:
            edge = spline_edge(entry, start, frame, along)
        elif "bezier_mm" in entry:
            edge = bezier_edge(entry, start, frame, along)
        else:
            edge = BRepBuilderAPI_MakeEdge(frame.point(start, along), frame.point(end, along)).Edge()
        maker.Add(edge)
        if not maker.IsDone():
            raise StepError("open_profile", "the profile does not connect", line_where)
        edges.append((maker.Edge(), entry["id"]))
        start = end
    return maker.Wire(), edges


def profile_face(step, frame, along):
    """윤곽의 면과, 변마다 (모서리, 선 id)를 만든다. 떨어진 윤곽 (others)이 있으면 면을 모은 형상이다."""
    first, edges = outline_face(step, frame, along)
    faces = [first]
    for other in step.get("others", []):
        face, more = outline_face({**{key: value for key, value in step.items() if key not in OUTLINE_KEYS}, **other}, frame, along)
        # 겹치거나 닿은 윤곽은 살이 두 번 겹치거나 한 줄로 이어진다.
        if any(BRepExtrema_DistShapeShape(face, known).Value() < TOUCHING_MM for known in faces):
            raise StepError("bad_profile", "two outlines of the sketch touch or cross each other", f"feature.{step['id']}",
                            "Keep a gap between the outlines, or draw them as one outline.")
        faces.append(face)
        edges += more
    if len(faces) == 1:
        return first, edges
    together = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(together)
    for face in faces:
        builder.Add(together, face)
    return together, edges


OUTLINE_KEYS = ("edges", "circle", "ellipse", "inner", "others")


def outline_face(step, frame, along):
    """바깥 윤곽 하나의 면과, 변마다 (모서리, 선 id). inner의 윤곽은 구멍이다."""
    where = f"feature.{step['id']}"
    wire, edges = profile_wire(step, frame, along, where)
    face = BRepBuilderAPI_MakeFace(wire, True)
    for loop in step.get("inner", []):
        inner_wire, inner_edges = profile_wire(loop, frame, along, where)
        # 안쪽 변의 목록은 시계 방향이지만 원은 늘 시계 반대 방향으로 만들어진다.
        face.Add(TopoDS.Wire_s(inner_wire.Reversed()) if "circle" in loop else inner_wire)
        edges += inner_edges
    if not face.IsDone() or not BRepCheck_Analyzer(face.Face()).IsValid():
        raise StepError("bad_profile", "the profile crosses itself or is not a closed outline", where)
    return shaped(step, face.Face(), edges, where)


def facing(wire, normal):
    """normal 쪽에서 볼 때 시계 반대 방향으로 도는 선. 구멍에는 반대 방향을 준다."""
    is_same = dot(flat_normal(BRepBuilderAPI_MakeFace(wire, True).Face()), normal) > 0
    return wire if is_same else TopoDS.Wire_s(wire.Reversed())


def moved_wire(wire, normal, edges, distance, is_sharp):
    """닫힌 선을 바깥으로 distance만큼 띄운 선과, 변마다 (모서리, 원래 이름). 새로 생긴 둥근 모퉁이의 이름은 corner다. 띄울 수 없으면 None이다."""
    own = explore(wire, TopAbs_EDGE, TopoDS.Edge_s)
    curve = BRepAdaptor_Curve(own[0])
    if len(own) == 1 and curve.GetType() == GeomAbs_Circle:
        # 원을 띄우면 다시 원이다. 반지름 1 mm 이하의 원을 안으로 띄우면 형상 엔진의 함수가 죽으므로 (실측) 직접 만든다.
        circle = curve.Circle()
        if circle.Radius() + distance < TOUCHING_MM:
            return None
        circle.SetRadius(circle.Radius() + distance)
        edge = BRepBuilderAPI_MakeEdge(circle).Edge()
        return BRepBuilderAPI_MakeWire(edge).Wire(), [(edge, next((name for known, name in edges if known.IsSame(own[0])), "corner"))]
    alone = BRepBuilderAPI_MakeFace(facing(wire, normal), True).Face()
    maker = BRepOffsetAPI_MakeOffset(alone, GeomAbs_Intersection if is_sharp else GeomAbs_Arc)
    maker.Perform(distance)
    found = explore(maker.Shape(), TopAbs_WIRE, TopoDS.Wire_s) if maker.IsDone() else []
    if len(found) != 1:  # 사라지거나 여러 조각으로 나뉘었다
        return None
    known = [(piece, name) for edge, name in edges if any(edge.IsSame(other) for other in own) for piece in maker.Generated(edge)]
    return found[0], [(edge, next((name for piece, name in known if piece.IsSame(edge)), "corner")) for edge in explore(found[0], TopAbs_EDGE, TopoDS.Edge_s)]


def widened(step, face, edges, where):
    """윤곽을 바깥으로 widen_mm만큼 띄운 면. 음수이면 안으로 줄인다. 구멍은 반대로 바뀐다."""
    failure = StepError("bad_profile", f"the profile cannot be widened by {step['widen_mm']:g} mm", f"{where}.widen", "Use a smaller distance.")
    normal = flat_normal(face)
    outer = BRepTools.OuterWire_s(face)
    builder, names = None, []
    # 구멍과 함께 띄우면 엔진이 그릇된 면을 만든다. 그래서 선마다 따로 띄운다.
    for wire in sorted(explore(face, TopAbs_WIRE, TopoDS.Wire_s), key=lambda wire: not wire.IsSame(outer)):
        is_outer = wire.IsSame(outer)
        made = moved_wire(wire, normal, edges, step["widen_mm"] if is_outer else -step["widen_mm"], step["sharp_corners"])
        if made is None:
            raise failure
        if is_outer:
            builder = BRepBuilderAPI_MakeFace(facing(made[0], normal), True)
        else:
            builder.Add(facing(made[0], [-value for value in normal]))
        names += made[1]
    if not builder.IsDone() or not BRepCheck_Analyzer(builder.Face()).IsValid():
        raise failure
    return builder.Face(), names


def band_of(step, face, edges, where):
    """바깥 테두리를 따라 도는 폭 band_mm의 띠. 양수이면 테두리의 안쪽, 음수이면 바깥쪽이다. 면의 구멍은 보지 않는다."""
    failure = StepError("bad_profile", f"no band of {step['band_mm']:g} mm fits along the outline", f"{where}.band", "Use a narrower band.")
    normal = flat_normal(face)
    border = BRepTools.OuterWire_s(face)
    made = moved_wire(border, normal, edges, -step["band_mm"], step["sharp_corners"])
    if made is None:
        raise failure
    other, other_names = made
    outside, inside = (border, other) if step["band_mm"] > 0 else (other, border)
    builder = BRepBuilderAPI_MakeFace(facing(outside, normal), True)
    builder.Add(facing(inside, [-value for value in normal]))
    if not builder.IsDone() or not BRepCheck_Analyzer(builder.Face()).IsValid():
        raise failure
    own = explore(border, TopAbs_EDGE, TopoDS.Edge_s)
    return builder.Face(), [(edge, name) for edge, name in edges if any(edge.IsSame(kept) for kept in own)] + [(edge, f"band.{name}") for edge, name in other_names]


def shaped(step, face, edges, where):
    """윤곽의 면을 띄우고 (widen_mm), 그 테두리의 띠만 남긴다 (band_mm)."""
    if "widen_mm" in step:
        face, edges = widened(step, face, edges, where)
    return band_of(step, face, edges, where) if "band_mm" in step else (face, edges)


def prism(step, frame, begin, length):
    """begin (법선 방향 자리)에서 length만큼 민 입체와 면 이름"""
    base, edges = profile_face(step, frame, begin)
    maker = BRepPrimAPI_MakePrism(base, frame.vector(length))
    shape = maker.Shape()
    known = [(TopoDS.Face_s(maker.Generated(edge).First()), f"{step['id']}.side.{name}") for edge, name in edges]
    known += [(face, f"{step['id']}.start") for face in faces_of(maker.FirstShape())]
    known += [(face, f"{step['id']}.end") for face in faces_of(maker.LastShape())]
    lookup = NamedShape(shape, known)
    return NamedShape(shape, [(face, lookup.name_of(face)) for face in faces_of(shape)])


def combine(kind, current, tool, step):
    operation = kind(current.shape, tool.shape)
    where = f"feature.{step['id']}"
    if not operation.IsDone():
        raise StepError("boolean_failed", "the shape engine could not combine the shapes", where)
    result = simplified(operation.Shape())
    return finish(step, result, carried_names(operation, current.names + tool.names, result))


def past_everything(shape):
    """형상을 끝까지 지나는 길이"""
    lower, upper = bounds_of(shape)
    return 2 * math.dist(lower, upper) + max(abs(value) for value in lower + upper)


OPERATIONS = {"add": BRepAlgoAPI_Fuse, "cut": BRepAlgoAPI_Cut, "common": BRepAlgoAPI_Common}


def apply_tool(step, current, operation, tool, tools, where, message, hint="Check the position and direction."):
    """입체 (tool)를 더하거나, 파내거나, 겹친 곳만 남긴다. 되풀이와 거울이 다시 쓰도록 tools에 적어 둔다."""
    tools.setdefault(step["id"], []).append((operation, tool))
    if operation == "new":
        return finish(step, tool.shape, tool.names)
    before = volume_of(current.shape)
    result = combine(OPERATIONS[operation], current, tool, step)
    after = volume_of(result.shape)
    if (after - before if operation == "add" else before - after) <= before * SMALLEST_CHANGE:
        raise StepError("no_effect", message, where, hint)
    return result


def flat_place(name, current, tools, where):
    """이름이 기준 평면 (plane 작업의 id)이면 그 평면, 아니면 그 이름의 평평한 면"""
    if isinstance(tools.get(name), Frame):
        return tools[name]
    return frame_on_face(current, name, where)


def plane(step, current, tools):
    """형상은 그대로 두고 기준 평면을 적어 둔다: 띄운 뒤에 축 둘레로 돌린다."""
    frame = Frame.through(*step["points_mm"]) if "points_mm" in step else frame_of(step, current, tools, f"feature.{step['id']}")
    frame = frame.lifted(step["lift_mm"])
    if "axis" in step:
        frame = frame.turned(rotation(axis_line("xyz".index(step["axis"]), step["through_mm"]), step["angle_deg"]))
    tools[step["id"]] = frame
    return current


def frame_of(step, current, tools, where):
    """스케치를 놓을 평면: 앞의 스케치 작업, 면, 또는 xy, xz, yz 평면"""
    if "sketch" in step:
        return tools[step["sketch"]]
    if "face" in step:
        return flat_place(step["face"], current, tools, f"{where}.face")
    return Frame.on_plane(step["plane"], step["offset_mm"])


def sketch(step, current, tools):
    """형상은 그대로 두고, 그린 평면만 적어 둔다."""
    tools[step["id"]] = frame_of(step, current, tools, f"feature.{step['id']}")
    return current


def pushed_faces(step, current, where):
    """평평한 면의 테두리를 그대로 윤곽으로 써서 민 입체. 같은 이름의 면이 여럿이면 저마다 자기 바깥 방향으로 민다."""
    neighbors = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(current.shape, TopAbs_EDGE, TopAbs_FACE, neighbors)
    solids = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(solids)
    names = []
    for face in current.find(step["outline"], f"{where}.outline"):
        outward = flat_normal(face)
        if outward is None:
            raise StepError("not_flat", f'"{step["outline"]}" is not flat', f"{where}.outline")
        beside = [(edge, next(name for other in neighbors.FindFromKey(edge) for name in [current.name_of(TopoDS.Face_s(other))]
                              if not TopoDS.Face_s(other).IsSame(face))) for edge in explore(face, TopAbs_EDGE, TopoDS.Edge_s)]
        base, edges = shaped(step, face, beside, where)
        reach = past_everything(current.shape) if step["through"] else step["distance_mm"]
        length = reach if step["direction"] == "outward" else -reach
        maker = BRepPrimAPI_MakePrism(base, gp_Vec(*[length * value for value in outward]))
        builder.Add(solids, maker.Shape())
        known = [(TopoDS.Face_s(maker.FirstShape()), f"{step['id']}.start"), (TopoDS.Face_s(maker.LastShape()), f"{step['id']}.end")]
        known += [(TopoDS.Face_s(side), f"{step['id']}.side.{name}") for edge, name in edges for side in maker.Generated(edge)]
        lookup = NamedShape(maker.Shape(), known)
        names += [(side, lookup.name_of(side)) for side in faces_of(maker.Shape())]
    return NamedShape(solids, names)


def pieces_of(step, operation, tool):
    """연산으로 나눈 tool의 조각마다 이름이 있는 입체. 나누면서 새로 생긴 면은 end다."""
    end = f"{step['id']}.end.new"
    pieces = []
    for solid in solids_of(operation.Shape()):
        names = carried_names(operation, tool.names, solid)
        pieces.append(NamedShape(solid, [(face, name or end) for face, name in names]))
    return pieces


def has_name(piece, name):
    return any(known == name for _, known in piece.names)


def split_by(tool, blade):
    operation = BRepAlgoAPI_Splitter()
    for add, shape in ((operation.SetArguments, tool.shape), (operation.SetTools, blade)):
        shapes = TopTools_ListOfShape()
        shapes.Append(shape)
        add(shapes)
    operation.Build()
    return operation


def front_places(shape, forward):
    """미는 방향 (forward)을 거슬러 보이는 면의 (면, 점). 면을 삼각형으로 나누어 가운데 점을 쓴다."""
    lower, upper = bounds_of(shape)
    BRepMesh_IncrementalMesh(shape, math.dist(lower, upper) / 200, False, 0.2)
    places = []
    for face in faces_of(shape):
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        for number in range(1, mesh.NbTriangles() + 1 if mesh else 1):
            corners = [mesh.Node(node).Transformed(location.Transformation()) for node in mesh.Triangle(number).Get()]
            across = gp_Vec(corners[0], corners[1]).Crossed(gp_Vec(corners[0], corners[2]))
            slope = across.Dot(gp_Vec(*forward)) / (across.Magnitude() or 1.0) * (-1 if face.Orientation() == TopAbs_REVERSED else 1)
            if slope < -0.01:
                places.append((face, gp_Pnt(*[sum(values) / 3 for values in zip(*[(corner.X(), corner.Y(), corner.Z()) for corner in corners])])))
    return places


def first_met(pieces, forward, failure):
    """미는 방향에서 처음 만나는 조각. 한 조각의 일부만 다른 살에 가려 있으면 어디까지인지 정할 수 없으므로 failure를 낸다."""
    backward = gp_Dir(*[-value for value in forward])
    walls = []
    for piece in pieces:
        wall = IntCurvesFace_ShapeIntersector()
        wall.Load(piece.shape, TOUCHING_MM)
        walls.append(wall)
    kept = []
    for piece in pieces:
        hidden = []
        for _, place in front_places(piece.shape, forward):
            hits = 0
            for wall in walls:
                wall.Perform(gp_Lin(place, backward), 0.01, 1e9)  # 곡면의 삼각형은 면에서 조금 떨어져 있다.
                hits += wall.NbPnt()
            hidden.append(hits > 0)
        if any(hidden) and not all(hidden):
            raise failure
        if not any(hidden):
            kept.append(piece)
    return kept


def stopped(step, current, tool, forward, tools, where):
    """끝까지 민 입체 (tool)에서, 다음 면이나 고른 면 (until)까지의 조각만 남긴다. forward는 미는 방향이다."""
    start, end = f"{step['id']}.start", f"{step['id']}.end"
    if step["until"] == "next":
        failure = StepError("not_reached", "the profile does not meet one wall of the part everywhere", f"{where}.distance",
                            "Start outside the part, check the direction, make the profile smaller, or give a length.")
        if step["operation"] == "add":
            kept = [piece for piece in pieces_of(step, BRepAlgoAPI_Cut(tool.shape, current.shape), tool) if has_name(piece, start)]
            # 시작하는 면 말고도 앞을 보는 면이 있으면, 다른 살의 뒤로 돌아간 것이다.
            if any(piece.name_of(face) != start for piece in kept for face, _ in front_places(piece.shape, forward)):
                raise failure
        else:
            kept = first_met(pieces_of(step, BRepAlgoAPI_Common(tool.shape, current.shape), tool), forward, failure)
    else:
        place = f"{where}.until"
        kept = []
        for blade in blades(step["until"], current, tools, place):
            kept = [piece for piece in pieces_of(step, split_by(tool, blade), tool) if has_name(piece, start)]
            if kept and not any(has_name(piece, end) for piece in kept):
                break
        failure = StepError("not_reached", f'the profile does not end on "{step["until"]}"', place,
                            "The face must cross the whole profile, in the direction of the extrusion.")
    if not kept or any(has_name(piece, end) for piece in kept):
        raise failure
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    for piece in kept:
        builder.Add(compound, piece.shape)
    return NamedShape(simplified(compound), [(face, end if name == f"{end}.new" else name) for piece in kept for face, name in piece.names])


def blades(name, current, tools, where):
    """입체를 나눌 면. 평평한 면과 기준 평면은 끝없이 넓힌다."""
    if isinstance(tools.get(name), Frame) or all(flat_normal(face) for face in current.find(name, where)):
        frame = flat_place(name, current, tools, where)
        plane = gp_Pln(frame.point((0, 0)), gp_Dir(frame.vector(1)))
        reach = 2 * past_everything(current.shape) + 2 * math.hypot(*frame.origin)
        return [BRepBuilderAPI_MakeFace(plane, -reach, reach, -reach, reach).Face()]
    return current.find(name, where)


def split(step, current, tools):
    """평면으로 잘라 한쪽만 남긴다."""
    where = f"feature.{step['id']}"
    frame = frame_of(step, current, tools, where)
    keep = {"positive": 1, "negative": -1, "outward": frame.outward, "inward": -frame.outward}[step["keep"]]
    reach = 2 * past_everything(current.shape) + 2 * math.hypot(*frame.origin)
    corners = [(reach, -reach), (reach, reach), (-reach, reach), (-reach, -reach)]
    block = prism({"id": step["id"], "edges": [{"id": "far", "to": corner} for corner in corners]}, frame, 0.0, -keep * reach)
    names = [(face, f"{step['id']}.face" if name.endswith(".start") else name) for face, name in block.names]
    return apply_tool(step, current, "cut", NamedShape(block.shape, names), {}, where, NO_EFFECT, "The plane does not cross the part, or the part is on the side to keep.")


def extrude(step, current, tools):
    where = f"feature.{step['id']}"
    if "outline" in step:
        tool = pushed_faces(step, current, where)
        if "until" in step:
            normal, sign = flat_normal(current.find(step["outline"], where)[0]), 1 if step["direction"] == "outward" else -1
            tool = stopped(step, current, tool, [sign * value for value in normal], tools, where)
        return apply_tool(step, current, step["operation"], tool, tools, where, NO_EFFECT)
    frame = frame_of(step, current, tools, where)
    sign = {"positive": 1, "negative": -1, "outward": frame.outward, "inward": -frame.outward, "both": 1}[step["direction"]]
    if step["through"]:
        reach = past_everything(current.shape) + math.hypot(*frame.origin)
        begin, length = (-reach, 2 * reach) if step["direction"] == "both" else (0.0, sign * reach)
    else:
        distance = step["distance_mm"]
        begin, length = (-distance / 2, distance) if step["direction"] == "both" else (0.0, sign * distance)
    tool = twisted(step, frame, begin, length, where) if "twist_deg" in step else prism(step, frame, begin, length)
    if "until" in step:
        tool = stopped(step, current, tool, [sign * value for value in frame.normal], tools, where)
    return apply_tool(step, current, step["operation"], tool, tools, where, NO_EFFECT)


def moved(shape, transform, rename=lambda name: name):
    """옮기거나 비춘 형상. 면 이름은 rename으로 바꾼다."""
    operation = BRepBuilderAPI_Transform(shape.shape, transform, True)
    known = [(TopoDS.Face_s(operation.ModifiedShape(face)), rename(name)) for face, name in shape.names]
    lookup = NamedShape(operation.Shape(), known)
    return NamedShape(operation.Shape(), [(face, lookup.name_of(face)) for face in faces_of(operation.Shape())])


def axis_line(axis, point, reverse=False):
    direction = [0.0, 0.0, 0.0]
    direction[axis] = -1.0 if reverse else 1.0
    return gp_Ax1(gp_Pnt(*point), gp_Dir(*direction))


def rotation(line, degrees):
    transform = gp_Trsf()
    transform.SetRotation(line, math.radians(degrees))
    return transform


def middle_of(edge):
    curve = BRepAdaptor_Curve(edge)
    return curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)


def touches(face, point):
    distance = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(point).Vertex(), face)
    return distance.IsDone() and distance.Value() < COPLANAR_MM


def revolve(step, current, tools):
    where = f"feature.{step['id']}"
    frame = frame_of(step, current, tools, where)
    # 회전축: 스케치의 가로나 세로에 나란하고, 다른 쪽 좌표가 axis_at_mm인 선
    ways = {"across": frame.across, "up": frame.up}
    chosen = step["axis"] if step["axis"] in ways else next(
        (name for name, way in ways.items() if way == unit_axis("xyz".index(step["axis"]))), None)
    if chosen is None:
        raise StepError("bad_value", f"the {step['axis']} axis is not in the plane of the sketch", f"{where}.axis",
                        'Use "across" or "up" on a tilted plane.')
    point = frame.point([0.0, step["axis_at_mm"]] if chosen == "across" else [step["axis_at_mm"], 0.0])
    base, edges = profile_face(step, frame, 0.0)
    sideways = frame.up if chosen == "across" else frame.across
    flat = Frame(*[unit_axis(index) for index in range(3)], 0.0)
    if tuple(sideways) not in {(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)}:
        # 기울인 평면에서는 스케치의 좌표로 다시 그려서 폭을 잰다.
        lower, upper = bounds_of(profile_face(step, flat, 0.0)[0])
        index = 1 if chosen == "across" else 0
    else:
        lower, upper = bounds_of(base)
        index = sideways.index(1.0)
    low, high, at = lower[index], upper[index], step["axis_at_mm"]
    if low < at - COPLANAR_MM and high > at + COPLANAR_MM:
        raise StepError("crosses_axis", "the profile crosses the axis of rotation", f"{where}.axis_at",
                        f"The profile covers {low:.6g} to {high:.6g} mm. The axis is at {at:.6g} mm.")
    angle = step["angle_deg"]
    way = ways[chosen]
    line = gp_Ax1(point, gp_Dir(*[-value for value in way] if step["direction"] == "negative" else way))
    is_full = angle == 360
    maker = BRepPrimAPI_MakeRevol(base, line) if is_full else BRepPrimAPI_MakeRevol(base, line, math.radians(angle))
    shape = maker.Shape()
    known = []
    for edge, name in edges:
        made = [TopoDS.Face_s(face) for face in maker.Generated(edge) if face.ShapeType() == TopAbs_FACE]
        # 한 바퀴를 돌리면 엔진의 이력에 축에 수직인 평면이 빠진다. 그 면은 선의 가운데 점이 놓인 면이다.
        # 회전축 위의 선은 면을 만들지 않는다. 한 바퀴가 아니면 그 선이 시작 면과 끝 면에 놓이므로 찾지 않는다.
        if is_full and not made:
            made = [face for face in faces_of(shape) if touches(face, middle_of(edge))]
        known += [(face, f"{step['id']}.side.{name}") for face in made]
    if not is_full:
        known += [(face, f"{step['id']}.start") for face in faces_of(maker.FirstShape())]
        known += [(face, f"{step['id']}.end") for face in faces_of(maker.LastShape())]
    lookup = NamedShape(shape, known)
    tool = NamedShape(shape, [(face, lookup.name_of(face)) for face in faces_of(shape)])
    if volume_of(shape) <= 0:
        raise StepError("invalid_shape", "the revolved shape has no volume", where)
    if step["direction"] == "both":
        tool = moved(tool, rotation(line, -angle / 2))
    return apply_tool(step, current, step["operation"], tool, tools, where, NO_EFFECT)


def loft(step, current, tools):
    """스케치의 윤곽을 차례로 이은 입체. 옆면의 이름은 그 면이 지나는 첫 윤곽의 선에서 온다."""
    where = f"feature.{step['id']}"
    maker = BRepOffsetAPI_ThruSections(True, not step["smooth"])
    outlines = []
    for section in step["sections"]:
        frame = tools[section["sketch"]]
        base, edges = profile_face({"id": step["id"], **section}, frame, 0.0)
        maker.AddWire(profile_wire(section, frame, 0.0, where)[0])
        outlines.append(edges)
    failure = StepError("loft_failed", "the shape engine could not join the sketches", f"{where}.profiles",
                        "Put the sketches on different planes, and draw them in the same direction and order.")
    try:
        maker.Build()
        if not maker.IsDone():
            raise failure
        shape = maker.Shape()
    except StepError:
        raise
    except Exception as error:
        raise failure from error
    if volume_of(shape) < 0:
        shape = shape.Reversed()
    if abs(volume_of(shape)) < SMALLEST_CHANGE or not BRepCheck_Analyzer(shape).IsValid():
        raise failure
    first, last = maker.FirstShape(), maker.LastShape()
    names = []
    for face in faces_of(shape):
        if face.IsSame(first) or face.IsSame(last):
            names.append((face, f"{step['id']}.{'start' if face.IsSame(first) else 'end'}"))
            continue
        # 변의 수가 다르면 엔진이 변을 나누므로, 가운데 점이 닿는 면이 없을 수 있다. 그때는 다음 윤곽에서 찾는다.
        side = next((name for edges in outlines for edge, name in edges if touches(face, middle_of(edge))), None)
        names.append((face, f"{step['id']}.side.{side}" if side else f"{step['id']}.side"))
    return apply_tool(step, current, step["operation"], NamedShape(shape, names), tools, where, NO_EFFECT)


def coil(place, radius, turns, height, start=0.0):
    """place의 축 둘레로 감아 올라가는 선. 원기둥의 펼친 면에 그은 곧은 선이다. turns가 음수이면 왼쪽으로 감는다."""
    angle = 2 * math.pi * turns
    line = Geom2d_Line(gp_Pnt2d(start, 0.0), gp_Dir2d(angle, height))
    edge = BRepBuilderAPI_MakeEdge(line, Geom_CylindricalSurface(place, radius), 0.0, math.hypot(angle, height)).Edge()
    BRepLib.BuildCurves3d_s(edge)
    return BRepBuilderAPI_MakeWire(edge).Wire()


def helix_wire(helix):
    """작업의 표에 적은, 모델의 축 둘레로 감아 올라가는 길"""
    index = "xyz".index(helix["axis"])
    center = gp_Pnt(*[helix["start_mm"] * c + helix["center_mm"][0] * a + helix["center_mm"][1] * b
                      for a, b, c in zip(*(unit_axis(other) for other in range(3) if other != index), unit_axis(index))])
    place = gp_Ax3(center, gp_Dir(*unit_axis(index)), gp_Dir(*unit_axis((index + 1) % 3)))
    turns = helix["height_mm"] / helix["pitch_mm"] * (-1 if helix["left"] else 1)
    return coil(place, helix["radius_mm"], turns, helix["height_mm"], math.radians(helix["from_deg"]))


def pushed_along(step, frame, begin, path, set_mode, failure, where):
    """윤곽을 길을 따라 민 입체. 안쪽 윤곽이 있으면 같은 길로 밀어서 뺀다. set_mode는 단면이 도는 방법을 정한다."""
    profile_face(step, frame, begin)  # 닫힌 윤곽인지 확인한다.
    pieces = []
    outer = {key: step[key] for key in ("edges", "circle", "ellipse") if key in step}
    for loop in [outer, *step.get("inner", [])]:
        wire, edges = profile_wire(loop, frame, begin, where)
        maker = BRepOffsetAPI_MakePipeShell(path)
        maker.SetTransitionMode(BRepBuilderAPI_RightCorner)
        set_mode(maker)
        maker.Add(wire, False, False)
        try:
            maker.Build()
            if not maker.IsDone() or not maker.MakeSolid():
                raise failure
            shape = maker.Shape()
        except StepError:
            raise
        except Exception as error:
            raise failure from error
        if volume_of(shape) < 0:
            shape = shape.Reversed()
        known = [(TopoDS.Face_s(face), f"{step['id']}.side.{name}")
                 for edge, name in edges for face in maker.Generated(edge) if face.ShapeType() == TopAbs_FACE]
        known += [(TopoDS.Face_s(maker.FirstShape()), f"{step['id']}.start"), (TopoDS.Face_s(maker.LastShape()), f"{step['id']}.end")]
        lookup = NamedShape(shape, known)
        pieces.append(NamedShape(shape, [(face, lookup.name_of(face) or f"{step['id']}.side") for face in faces_of(shape)]))
    tool = pieces[0]
    if not BRepCheck_Analyzer(tool.shape).IsValid():
        raise failure
    for hollow in pieces[1:]:
        tool = combine(BRepAlgoAPI_Cut, tool, hollow, step)
    return tool


def twisted(step, frame, begin, length, where):
    """밀면서 돌린 입체. 도는 축은 스케치의 점 twist_at_mm을 지난다."""
    away = 1.0 if length > 0 else -1.0
    bottom, top = [frame.point(step["twist_at_mm"], along) for along in (begin, begin + length)]
    path = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(bottom, top).Edge()).Wire()
    guide = coil(gp_Ax3(bottom, gp_Dir(frame.vector(away)), gp_Dir(*frame.across)), 1.0, step["twist_deg"] / 360, abs(length))
    failure = StepError("twist_failed", f"the shape engine could not twist the profile by {step['twist_deg']} degrees", f"{where}.twist",
                        "Use a smaller angle, or split the extrusion into shorter ones.")
    return pushed_along(step, frame, begin, path, lambda maker: maker.SetMode(guide, True), failure, where)


def sweep(step, current, tools):
    """스케치의 윤곽을 길을 따라 민 입체"""
    where = f"feature.{step['id']}"
    if "helix" in step:
        path = helix_wire(step["helix"])
    else:
        path = profile_wire(step["path"], tools[step["path"]["sketch"]], 0.0, f"{where}.path")[0]
    failure = StepError("sweep_failed", "the shape engine could not push the profile along the path", f"{where}.path",
                        "Start the path at the profile, at a right angle to it. Bends must be wider than the profile.")

    def set_mode(maker):
        if "helix" in step:
            maker.SetMode(gp_Dir(*unit_axis("xyz".index(step["helix"]["axis"]))))  # 단면이 축에 대해 기울지 않게 한다.

    tool = pushed_along(step, tools[step["sketch"]], 0.0, path, set_mode, failure, where)
    return apply_tool(step, current, step["operation"], tool, tools, where, NO_EFFECT)


def draft(step, current, tools):
    """면을 중립면과 만나는 선에서 기울인다. 중립면에서 멀어질수록 살이 가늘어진다."""
    where = f"feature.{step['id']}"
    neutral = flat_place(step["from"], current, tools, f"{where}.from")
    # 면이면 부품의 안쪽, 기준 평면이면 그 법선이 빼내는 방향이다.
    away = 1.0 if isinstance(tools.get(step["from"]), Frame) else -neutral.outward
    pull = gp_Dir(neutral.vector(away))
    maker = BRepOffsetAPI_DraftAngle(current.shape)
    failure = StepError("draft_failed", f"the shape engine could not lean these faces by {step['angle_deg']} degrees", f"{where}.faces",
                        "Use a smaller angle, or lean the faces before the fillets.")
    for name in step["faces"]:
        for face in current.find(name, f"{where}.faces"):
            maker.Add(face, pull, math.radians(step["angle_deg"]), gp_Pln(neutral.point([0.0, 0.0]), gp_Dir(neutral.vector(1.0))))
            if not maker.AddDone():
                raise failure
    try:
        maker.Build()
        if not maker.IsDone():
            raise failure
        result = simplified(maker.Shape())
    except StepError:
        raise
    except Exception as error:
        raise failure from error
    # 기울인 면은 이력 (Modified)에 나오지 않는다.
    known = [(TopoDS.Face_s(maker.ModifiedShape(face)), name) for face, name in current.names]
    lookup = NamedShape(result, known)
    return finish(step, result, [(face, lookup.name_of(face)) for face in faces_of(result)])


def head_room(step, frame, center, name):
    """볼트 머리의 자리 (원기둥)나 접시머리의 자리 (원뿔). 없으면 None이다."""
    if "seat_radius_mm" in step:
        tool = prism({"id": name, "circle": {"id": "wall", "center_mm": center, "radius_mm": step["seat_radius_mm"]}}, frame, 0.0,
                     -frame.outward * step["seat_depth_mm"])
        renamed = {f"{name}.side.wall": f"{name}.seat", f"{name}.end": f"{name}.seat_floor", f"{name}.start": f"{name}.start"}
        return NamedShape(tool.shape, [(face, renamed[known]) for face, known in tool.names])
    if "sink_radius_mm" in step:
        axes = gp_Ax2(frame.point(center), gp_Dir(frame.vector(-frame.outward)))
        shape = BRepPrimAPI_MakeCone(axes, step["sink_radius_mm"], step["radius_mm"], step["sink_depth_mm"]).Shape()
        is_cone = [(face, BRepAdaptor_Surface(face).GetType() == GeomAbs_Cone) for face in faces_of(shape)]
        return NamedShape(shape, [(face, f"{name}.sink" if cone else f"{name}.start") for face, cone in is_cone])
    return None


SMOOTH_JOINT = math.sin(math.radians(1))  # 두 변의 방향이 이보다 (sin) 적게 꺾이면 매끄럽게 이어진 것으로 본다


def end_ways(edge):
    """선 (wire)을 따라갈 때 변의 처음과 끝에서 나아가는 방향 (단위 벡터)"""
    curve = BRepAdaptor_Curve(edge)
    places, sign = [curve.FirstParameter(), curve.LastParameter()], 1
    if edge.Orientation() == TopAbs_REVERSED:
        places, sign = places[::-1], -1
    ways = [curve.DN(place, 1) for place in places]
    return [[sign * value / way.Magnitude() for value in (way.X(), way.Y(), way.Z())] for way in ways]


def inset_corners(step, current, frame, where):
    """면의 바깥 테두리를 inset_mm만큼 안으로 띄운 윤곽의 모퉁이. 스케치의 왼쪽 아래부터 시계 반대 방향이다."""
    place = f"{where}.inset"
    faces = [face for face, name in current.names if name == step["face"]]
    if len(faces) != 1:
        raise StepError("no_outline", f'"{step["face"]}" is {"a plane" if not faces else "in several pieces"}, so it has no single outline', place,
                        "Choose one face, or write the centers in `at`.")
    outline = BRepBuilderAPI_MakeFace(facing(BRepTools.OuterWire_s(faces[0]), flat_normal(faces[0])), True).Face()
    try:
        smaller, _ = widened({"widen_mm": -step["inset_mm"], "sharp_corners": True}, outline, [], where)
    except StepError as error:
        raise StepError("bad_profile", f"the face has no room for an inset of {step['inset_mm']:g} mm", place, error.hint) from error
    explorer, edges = BRepTools_WireExplorer(BRepTools.OuterWire_s(smaller)), []
    while explorer.More():
        edges.append((explorer.Current(), BRep_Tool.Pnt_s(explorer.CurrentVertex())))
        explorer.Next()
    corners = []
    for (before, _), (after, point) in zip(edges[-1:] + edges[:-1], edges):
        if math.hypot(*cross(end_ways(before)[1], end_ways(after)[0])) > SMOOTH_JOINT:
            shift = [value - start for value, start in zip((point.X(), point.Y(), point.Z()), frame.origin)]
            corners.append([dot(shift, frame.across), dot(shift, frame.up)])
    if not corners:
        raise StepError("no_corner", f'the outline of "{step["face"]}" has no corners', place, "Write the centers in `at`.")
    turn = sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(corners, corners[1:] + corners[:1]))
    if turn < 0:
        corners.reverse()
    size = max(math.dist(corners[0], corner) for corner in corners)
    # 두 모퉁이의 가로 + 세로가 같으면 (반올림 안에서) 더 왼쪽의 것을 고른다.
    lowest = min(sum(corner) for corner in corners)
    first = min((corner for corner in corners if sum(corner) <= lowest + 1e-6 * size), key=lambda corner: corner[0])
    start = corners.index(first)
    return corners[start:] + corners[:start]


def hole(step, current, tools):
    where = f"feature.{step['id']}"
    frame = flat_place(step["face"], current, tools, f"{where}.face")
    centers = inset_corners(step, current, frame, where) if "inset_mm" in step else step["centers_mm"]
    for number, center in enumerate(centers, start=1):
        length = past_everything(current.shape) + math.hypot(*frame.origin) if step["through"] else step["depth_mm"]
        name = f"{step['id']}.{number}"
        tool_step = {"id": name, "circle": {"id": "wall", "center_mm": center, "radius_mm": step["radius_mm"]}}
        tool = prism(tool_step, frame, 0.0, -frame.outward * length)
        renamed = {f"{name}.side.wall": f"{name}.wall", f"{name}.end": f"{name}.floor", f"{name}.start": f"{name}.start"}
        tool = NamedShape(tool.shape, [(face, renamed[known]) for face, known in tool.names])
        place, message = f"{where}.inset" if "inset_mm" in step else f"{where}.at.{number}", f"hole {number} at {center} mm does not touch the part"
        hint = "The two numbers are model coordinates on the face."
        room = head_room(step, frame, center, name)
        if room:
            current = apply_tool(step, current, "cut", room, tools, place, message, hint)
        try:
            current = apply_tool(step, current, "cut", tool, tools, place, message, hint)
        except StepError as error:
            # 얇은 판에서는 접시머리의 자리만으로 판이 다 뚫려서, 곧은 구멍이 더 파낼 살이 없다.
            if not room or error.code != "no_effect":
                raise
        if not any(known in (f"{name}.wall", f"{name}.sink") for _, known in current.names):
            raise StepError("no_effect", message, place, hint)
    return current


def apply_copies(step, current, tools, transform, prefix, label):
    """앞 작업의 입체를 옮겨 같은 순서로 더하거나 파낸다. 둥글기와 모따기는 옮긴 입체의 모서리에 다시 한다."""
    where = f"feature.{step['id']}.features"
    entries = [(source, *entry) for source in step["features"] for entry in list(tools[source])]
    copied = {name for _, operation, made in entries for name in (made["made"] if operation == "round" else [known for _, known in made.names])}
    for source, operation, made in entries:
        if operation == "round":
            copy = {**made, "name": f"{prefix}.{made['name']}"}
            for key, choices in (("between", made["between"]), ("around", [[name] for name in made["around"]])):
                if any(copied.isdisjoint(names) for names in choices):
                    raise StepError("bad_source", f'an edge of "{source}" is not made by the copied features', where,
                                    "Add the feature that makes the edge to `features`, or round the edge after the copies.")
                renamed = [[f"{prefix}.{name}" if name in copied else name for name in names] for names in choices]
                copy[key] = renamed if key == "between" else [name for names in renamed for name in names]
            try:
                current = rounded(copy, step["id"], current, tools, where)
            except StepError as error:
                raise StepError(error.code, f'{label} of "{source}": {error.message}', where, error.hint) from error
            continue
        copy = moved(made, transform, lambda name: f"{prefix}.{name}")
        current = apply_tool(step, current, "add" if operation == "new" else operation, copy, tools, where,
                             f'{label} of "{source}" changes nothing')
    return current


def pattern(step, current, tools):
    for number in range(2, step["count"] + 1):
        if "move_mm" in step:
            transform = gp_Trsf()
            transform.SetTranslation(gp_Vec(*[(number - 1) * value for value in step["move_mm"]]))
        else:
            axis = "xyz".index(step["axis"])
            point = [0.0, 0.0, 0.0]
            for index, value in zip([index for index in range(3) if index != axis], step["center_mm"]):
                point[index] = value
            transform = rotation(axis_line(axis, point), (number - 1) * step["angle_deg"])
        current = apply_copies(step, current, tools, transform, f"{step['id']}.{number}", f"copy {number}")
    return current


def mirror(step, current, tools):
    frame = frame_of(step, current, tools, f"feature.{step['id']}")
    transform = gp_Trsf()
    transform.SetMirror(gp_Ax2(frame.point([0.0, 0.0]), gp_Dir(frame.vector(1.0))))
    if step["features"]:
        return apply_copies(step, current, tools, transform, step["id"], "the mirror image")
    image = moved(current, transform, lambda name: f"{step['id']}.{name}")
    return apply_tool(step, current, "add", image, tools, f"feature.{step['id']}.{'face' if 'face' in step else 'plane'}", "the mirror image adds nothing",
                      "The shape is already symmetric about this plane.")


def offset_faces(shape, distance, join):
    """면을 모두 distance만큼 밖으로 옮긴 닫힌 입체와, 새 면을 만든 연산"""
    maker = BRepOffsetAPI_MakeOffsetShape()
    maker.PerformByJoin(shape, distance, 1e-6, BRepOffset_Skin, False, False, join)
    if not maker.IsDone():
        return None, maker
    shells = explore(maker.Shape(), TopAbs_SHELL, TopoDS.Shell_s)
    solid = solids_of(maker.Shape())[0] if solids_of(maker.Shape()) else BRepBuilderAPI_MakeSolid(shells[0]).Solid()
    return (solid.Reversed() if volume_of(solid) < 0 else solid), maker


def opened_wall(shape, opened, distance, join):
    """열어 둘 면을 없애고 벽을 만든다. (만든 연산, 형상)이고, 만들지 못하면 형상이 None이다.

    엔진은 옮긴 면을 이웃끼리만 자르거나, 모든 면끼리 자른다. 앞의 것이 빠르고 이름이 잘 남는다. 구나 원뿔이 있으면 뒤의 것만 될 때가 있다.
    """
    whole = volume_of(shape)
    result, maker = None, None
    for cut_all in (False, True):
        maker = BRepOffsetAPI_MakeThickSolid()
        try:
            maker.MakeThickSolidByJoin(shape, opened, distance, 1e-6, BRepOffset_Skin, cut_all, cut_all, join)
            maker.Build()
        except Exception:
            continue
        if not maker.IsDone() or not solids_of(maker.Shape()):
            continue
        result = simplified(maker.Shape())
        volume = volume_of(result)
        if BRepCheck_Analyzer(result).IsValid() and volume > 0 and (distance > 0 or volume < whole * (1 - SMALLEST_CHANGE)):
            break
    return maker, result


def shell(step, current, tools):
    """같은 두께의 벽만 남긴다. outside이면 벽을 바깥에 두른다. 열어 둘 면이 없으면 속이 빈 닫힌 입체다."""
    where = f"feature.{step['id']}"
    opened = TopTools_ListOfShape()
    for name in step["open"]:
        for face in current.find(name, f"{where}.open"):
            opened.Append(face)
    failure = StepError("shell_failed", f"the shape engine could not make a wall of {step['thickness_mm']} mm", f"{where}.thickness",
                        'Use a thinner wall, put this step before the fillets and holes, or try corners = "round".')
    outside = step["outside"]
    distance = step["thickness_mm"] if outside else -step["thickness_mm"]
    join = GeomAbs_Arc if step["round_corners"] else GeomAbs_Intersection
    try:
        if step["open"]:
            maker, result = opened_wall(current.shape, opened, distance, join)
        else:
            moved_shape, maker = offset_faces(current.shape, distance, join)
            if moved_shape is None:
                raise failure
            outer, core = (moved_shape, current.shape) if outside else (current.shape, moved_shape)
            hollow = BRepAlgoAPI_Cut(outer, core)
            if not hollow.IsDone():
                raise failure
            result = simplified(hollow.Shape())
    except StepError:
        raise
    except Exception as error:
        raise failure from error
    if result is None:
        raise failure
    if volume_of(result) <= 0 or (not outside and volume_of(result) >= volume_of(current.shape) * (1 - SMALLEST_CHANGE)):
        raise failure
    is_opened = [any(face.IsSame(other) for other in opened) for face, _ in current.names]
    kept = [entry for entry, gone in zip(current.names, is_opened) if not gone]
    side = "outer" if outside else "inner"
    made = [(TopoDS.Face_s(new), f"{step['id']}.{side}.{name}")
            for face, name in kept for new in maker.Generated(face) if new.ShapeType() == TopAbs_FACE]
    lookup = NamedShape(result, made + kept)

    def left_name(face):
        # 남은 면은 연 자리의 벽 두께 면이거나, 둥근 모서리의 면이다.
        is_flat = BRepAdaptor_Surface(face).GetType() == GeomAbs_Plane
        return f"{step['id']}.{'rim' if is_flat or not step['round_corners'] else 'corner'}"

    return finish(step, result, [(face, lookup.name_of(face) or left_name(face)) for face in faces_of(result)])


def glyph_area(font, letter):
    return sum(face_entry(face, "")["area_mm2"] for face in faces_of(font.RenderGlyph(letter)))


def text_shape(step, where):
    """글자의 평평한 면 (xy 평면, 왼쪽 아래에서 시작)"""
    font = StdPrs_BRepFont()
    size, name = step["size_mm"], step["font"]
    aspect = Font_FA_Bold if step["bold"] else Font_FA_Regular
    if name.lower().endswith((".ttf", ".otf", ".ttc")):
        found = font.Init(NCollection_Utf8String(name), size, 0)
    else:
        found = font.FindAndInit(TCollection_AsciiString(name), aspect, size, Font_StrictLevel_Any)
    if not found:
        raise StepError("no_font", f'no font "{name}" on this computer', f"{where}.font", "Give a font name or the path of a .ttf file.")
    # 글꼴에 없는 글자는 엔진이 빈 네모로 그린다. 있을 수 없는 글자의 모양과 넓이가 같으면 그 네모다.
    unknown = glyph_area(font, "\uffff")
    missing = sorted({letter for letter in step["text"] if not letter.isspace() and math.isclose(glyph_area(font, letter), unknown, rel_tol=1e-9)})
    if missing:
        raise StepError("no_letter", f"the font has no letter for {' '.join(missing)}", f"{where}.font",
                        'Give a font that has these letters, for example font = "Malgun Gothic" for Korean on Windows.')
    shape = StdPrs_BRepTextBuilder().Perform(font, NCollection_Utf8String(step["text"]))
    if not faces_of(shape):
        raise StepError("empty_text", "the text has no visible letters", f"{where}.text")
    return shape


def text(step, current, tools):
    """글자를 면에 도드라지게 하거나 새긴다. 부품의 바깥에서 바로 읽힌다."""
    where = f"feature.{step['id']}"
    frame = frame_of(step, current, tools, where)
    letters = text_shape(step, where)
    lower, upper = bounds_of(letters)
    reading = frame.turn * frame.outward  # 바깥에서 볼 때 가로가 왼쪽을 향하면 -1
    outward = gp_Dir(frame.vector(frame.outward))
    across = gp_Dir(*[reading * value for value in frame.across])
    place = gp_Trsf()
    place.SetTransformation(gp_Ax3(frame.point(step["at_mm"]), outward, across), gp_Ax3())
    spin = gp_Trsf()
    spin.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.radians(step["turn_deg"]))
    middle = gp_Trsf()
    middle.SetTranslation(gp_Vec(-(lower[0] + upper[0]) / 2, -(lower[1] + upper[1]) / 2, 0))
    flat = BRepBuilderAPI_Transform(letters, place.Multiplied(spin).Multiplied(middle), True).Shape()
    sign = frame.outward if step["operation"] in ("new", "add") else -frame.outward
    solids = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(solids)
    names = []
    for face in faces_of(flat):
        maker = BRepPrimAPI_MakePrism(face, frame.vector(sign * step["depth_mm"]))
        builder.Add(solids, maker.Shape())
        for made in faces_of(maker.Shape()):
            kind = "start" if made.IsSame(maker.FirstShape()) else "end" if made.IsSame(maker.LastShape()) else "side"
            names.append((made, f"{step['id']}.{kind}"))
    return apply_tool(step, current, step["operation"], NamedShape(solids, names), tools, where, NO_EFFECT)


def closed_solid(shape, where):
    """흩어진 면을 꿰매어 닫힌 입체로 만든다. 새 면마다 원래 면의 번호를 함께 돌려준다."""
    faces = faces_of(shape)
    sewing = BRepBuilderAPI_Sewing(SEWING_MM)
    for face in faces:
        sewing.Add(face)
    sewing.Perform()
    shells = explore(sewing.SewedShape(), TopAbs_SHELL, TopoDS.Shell_s)
    if len(shells) != 1 or not shells[0].Closed():
        raise StepError("loose_faces", "the faces of the STEP file do not form one closed body", where, "Export the part as a solid body.")
    solid = BRepBuilderAPI_MakeSolid(shells[0]).Solid()
    if volume_of(solid) < 0:
        solid.Reverse()
    return solid, [(number, TopoDS.Face_s(sewing.ModifiedSubShape(face))) for number, face in enumerate(faces, start=1)]


def separate_solids(shape):
    """조립품에서 여러 번 놓인 부품은 면을 함께 쓴다. 놓인 자리마다 따로 복사해서 면마다 다른 이름을 붙일 수 있게 한다."""
    placed = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(placed)
    for solid in solids_of(shape):
        transform = solid.Location().Transformation()
        at_origin = solid.Located(TopLoc_Location())
        builder.Add(placed, BRepBuilderAPI_Transform(at_origin, transform, True).Shape())
    return placed


def is_same_face(face, expected, size):
    made = face_entry(face, "")
    same_area = math.isclose(made["area_mm2"], expected["area_mm2"], rel_tol=MATCH)
    return same_area and math.dist(made["center_mm"], expected["center_mm"]) <= MATCH * size


def read_step(path, expected, where):
    """STEP을 읽고 (형상, 면마다 Nuri의 면 번호)를 준다. 번호는 Nuri가 읽은 순서와 같아야 한다."""
    reader = STEPControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone or reader.TransferRoots() == 0:
        raise StepError("step_read", "the shape engine could not read the STEP file", where)
    shape = reader.OneShape()
    if not solids_of(shape):
        shape, numbered = closed_solid(shape, where)
    else:
        shape = separate_solids(shape)
        numbered = list(enumerate(faces_of(shape), start=1))
    size = math.dist(*bounds_of(shape))
    is_same = len(numbered) == len(expected) and all(is_same_face(face, expected[number - 1], size) for number, face in numbered)
    if not is_same:
        raise StepError("import_differs", "the shape engine reads this STEP file differently from Nuri", where,
                        f"The engine found {len(numbered)} faces, Nuri found {len(expected)}. Export the file again from the CAD program.")
    return simplified(shape), numbered


def import_step(step, current, tools):
    """STEP을 읽고, 면마다 "<id>.<번호>"라는 이름을 붙인다."""
    shape, numbered = read_step(step["path"], step["faces"], f"feature.{step['id']}.step")
    lookup = NamedShape(shape, [(face, f"{step['id']}.{number}") for number, face in numbered])
    return finish(step, shape, [(face, lookup.name_of(face)) for face in faces_of(shape)])


def remove(step, current, tools):
    """면을 지우고 둘레의 면을 늘려 메운다."""
    where = f"feature.{step['id']}.faces"
    failure = StepError("remove_failed", "the shape engine could not close the gap after removing the faces", where,
                        "Choose all faces of the hole, pocket or fillet, also the neighbouring fillets.")
    operation = BRepAlgoAPI_Defeaturing()
    operation.SetShape(current.shape)
    for name in step["faces"]:
        for face in current.find(name, where):
            operation.AddFaceToRemove(face)
    operation.Build()
    if not operation.IsDone():
        raise failure
    result = simplified(operation.Shape())
    names = carried_names(operation, current.names, result)
    if any(name in step["faces"] for _, name in names) or not solids_of(result):
        raise failure
    return finish(step, result, names)


def is_coplanar(first, second):
    """두 면이 모두 평평하고 한 평면에 있는지"""
    first, second = BRepAdaptor_Surface(first), BRepAdaptor_Surface(second)
    if first.GetType() != GeomAbs_Plane or second.GetType() != GeomAbs_Plane:
        return False
    first, second = first.Plane(), second.Plane()
    return first.Axis().Direction().IsParallel(second.Axis().Direction(), 1e-9) and first.Distance(second.Location()) <= COPLANAR_MM


def flat_region(face, neighbors):
    """한 평면에서 face와 모서리로 이어진 면의 목록. 한 고리가 여러 면으로 나뉜 STEP이 많다."""
    region = [face]
    for member in region:
        for edge in explore(member, TopAbs_EDGE, TopoDS.Edge_s):
            for other in map(TopoDS.Face_s, neighbors.FindFromKey(edge)):
                if not any(other.IsSame(known) for known in region) and is_coplanar(face, other):
                    region.append(other)
    return region


def border_wires(region, neighbors):
    """이어진 평평한 면들의 테두리. 두 면이 함께 쓰는 모서리는 테두리가 아니다."""
    border = TopTools_HSequenceOfShape()
    for member in region:
        for edge in explore(member, TopAbs_EDGE, TopoDS.Edge_s):
            if sum(any(TopoDS.Face_s(face).IsSame(known) for known in region) for face in neighbors.FindFromKey(edge)) == 1:
                border.Append(edge)
    wires = TopTools_HSequenceOfShape()
    ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(border, COPLANAR_MM, True, wires)
    return [TopoDS.Wire_s(wire) for wire in wires]


def opening_caps(shape, faces):
    """평평한 면 안의 구멍을 막는 면의 목록. faces의 면마다 그 면에 있는 구멍의 뚜껑을 따로 모은다."""
    neighbors = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, neighbors)
    done, groups = [], []
    for face in faces:
        if any(face.IsSame(other) for other in done):
            continue
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() != GeomAbs_Plane:
            continue
        region = flat_region(face, neighbors)
        done += region
        plates = [BRepBuilderAPI_MakeFace(surface.Plane(), wire, True).Face() for wire in border_wires(region, neighbors) if wire.Closed()]
        plates.sort(key=lambda plate: abs(face_entry(plate, "")["area_mm2"]))
        # 가장 큰 테두리는 바깥 둘레다. 면에서 솟은 기둥의 둘레도 안쪽 테두리인데, 그 안은 살이므로 구멍이 아니다.
        groups.append([plate for plate in plates[:-1] if not faces_of(BRepAlgoAPI_Common(plate, shape).Shape())])
    return groups


def closed_spaces(shape, caps):
    """형상과 뚜껑이 가두는 빈 공간의 목록: (입체, 그 공간에 닿는 뚜껑의 번호들). 면의 이력을 묻도록 연산도 돌려준다."""
    maker = BOPAlgo_MakerVolume()
    maker.AddArgument(shape)
    for cap in caps:
        maker.AddArgument(cap)
    maker.SetIntersect(True)
    maker.Perform()
    pieces = [list(maker.Modified(cap)) or [cap] for cap in caps]
    spaces = []
    for solid in solids_of(maker.Shape()):
        faces = faces_of(solid)
        touching = [number for number, cap in enumerate(pieces) if any(piece.IsSame(face) for piece in cap for face in faces)]
        if touching:
            spaces.append((solid, touching))
    return maker, spaces


def inner_space(step, current, tools):
    """열린 끝을 평평하게 막고, 살 대신 그 속의 빈 공간을 형상으로 삼는다."""
    where = f"feature.{step['id']}"
    if step["openings"]:
        chosen = [current.find(name, f"{where}.openings") for name in step["openings"]]
        groups = opening_caps(current.shape, [face for faces in chosen for face in faces])
        for name, faces in zip(step["openings"], chosen):
            if not any(opening_caps(current.shape, faces)):
                raise StepError("no_opening", f'the face "{name}" has no hole to close', f"{where}.openings",
                                "Choose the flat end face around the opening, not the wall inside.")
    else:
        groups = opening_caps(current.shape, [face for face, _ in current.names])
    caps = [cap for group in groups for cap in group]
    if not caps:
        raise StepError("no_opening", "no flat face has a hole to close", f"{where}.openings",
                        "The openings must end in flat faces.")
    maker, spaces = closed_spaces(current.shape, caps)
    if not step["openings"]:
        # 통로 안의 턱에도 뚜껑이 생긴다. 양쪽이 모두 속 공간인 뚜껑은 끝이 아니므로 뺀다.
        shared = {number for number in range(len(caps)) if sum(number in touching for _, touching in spaces) > 1}
        if shared:
            caps = [cap for number, cap in enumerate(caps) if number not in shared]
            maker, spaces = closed_spaces(current.shape, caps)
        spaces = [space for space in spaces if len(space[1]) > 1]
    else:
        ends = [range(sum(map(len, groups[:index])), sum(map(len, groups[:index + 1]))) for index in range(len(groups))]
        spaces = [space for space in spaces if all(any(number in space[1] for number in end) for end in ends)]
    if not spaces:
        raise StepError("space_open", "the chosen openings do not close one inner space", f"{where}.openings",
                        "Choose the end faces of every opening of the passage.")
    space, touching = max(spaces, key=lambda entry: volume_of(entry[0]))
    made = [(TopoDS.Face_s(piece), f"{step['id']}.open.{order}")
            for order, number in enumerate(touching, start=1) for piece in (list(maker.Modified(caps[number])) or [caps[number]])]
    walls = [(TopoDS.Face_s(piece), name) for face, name in current.names for piece in (list(maker.Modified(face)) or [face])]
    lookup = NamedShape(space, made + walls)
    return finish(step, space, [(face, lookup.name_of(face)) for face in faces_of(space)])


def round_edges(step, current, tools):
    return rounded({**step, "name": step["id"]}, step["id"], current, tools, f"feature.{step['id']}")


def rounded(step, owner, current, tools, where):
    """모서리를 둥글게 하거나 깎는다. 새 면의 이름은 step["name"]으로 시작한다. 되풀이와 거울이 다시 하도록 owner의 tools에 적어 둔다."""
    maker = BRepFilletAPI_MakeFillet(current.shape) if step["type"] == "fillet" else BRepFilletAPI_MakeChamfer(current.shape)
    neighbors = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(current.shape, TopAbs_EDGE, TopAbs_FACE, neighbors)
    edges = []
    for index in range(1, neighbors.Extent() + 1):
        touching = {current.name_of(TopoDS.Face_s(face)) for face in neighbors.FindFromIndex(index)}
        edges.append((TopoDS.Edge_s(neighbors.FindKey(index)), touching))
    choices = [(f"{where}.between.{number}", set(pair)) for number, pair in enumerate(step["between"], start=1)]
    choices += [(f"{where}.around.{number}", {name}) for number, name in enumerate(step["around"], start=1)]
    # 접하며 이어지는 모서리는 엔진이 함께 고른다. 그래서 윤곽 (contour)마다 순서 번호를 적어 둔다.
    number_of_contour = {}
    for number, (choice_where, wanted) in enumerate(choices, start=1):
        for name in wanted:
            current.find(name, choice_where)
        chosen = [edge for edge, touching in edges if len(touching) > 1 and wanted <= touching]
        if not chosen:
            raise StepError("no_edge", f"the faces {' and '.join(sorted(wanted))} share no edge", choice_where)
        for edge in chosen:
            if maker.Contour(edge) == 0:
                maker.Add(step["size_mm"], edge)
                number_of_contour[maker.Contour(edge)] = number
    failure = StepError(f"{step['type']}_failed", f"the shape engine could not make a {step['type']} of {step['size_mm']} mm", where,
                        "Use a smaller size, or put this step before the features that touch the edge.")
    try:
        maker.Build()
        if not maker.IsDone():
            raise failure
        result = simplified(maker.Shape())
    except StepError:
        raise
    except Exception as error:
        raise failure from error
    made = []
    for contour, number in number_of_contour.items():
        for index in range(1, maker.NbEdges(contour) + 1):
            made += [(TopoDS.Face_s(face), f"{step['name']}.{number}.face")
                     for face in maker.Generated(maker.Edge(contour, index)) if face.ShapeType() == TopAbs_FACE]
    lookup = NamedShape(result, made)
    names = [(face, name or lookup.name_of(face) or f"{step['name']}.corner")
             for face, name in carried_names(maker, current.names, result)]
    if not BRepCheck_Analyzer(result).IsValid():
        raise StepError("invalid_shape", f"the shape engine made an invalid {step['type']}", where,
                        "Where a round wall meets a flat side smoothly, the engine cannot end the rounding. "
                        "Make the flat part wider, round the edge, then cut the part to its width.")
    known = {name for _, name in current.names}
    tools.setdefault(owner, []).append(("round", {**step, "made": sorted({name for _, name in names} - known)}))
    return finish({"id": owner}, result, names)


BUILDERS = {"sketch": sketch, "import": import_step, "remove": remove, "extrude": extrude, "revolve": revolve, "loft": loft, "sweep": sweep, "plane": plane, "draft": draft, "text": text, "hole": hole, "fillet": round_edges, "chamfer": round_edges,
            "shell": shell, "inner_space": inner_space, "pattern": pattern, "mirror": mirror, "split": split}


def rewrite_names(text, record, names):
    """파일에 적힌 차례대로, 종류가 record인 기록의 이름을 names로 바꾼다."""
    pattern = rf"\b({record})\s*\(\s*'[^']*'"
    if len(re.findall(pattern, text)) != len(names):
        raise StepError("step_write", f"the STEP file does not have {len(names)} records of {record}", "")
    remaining = iter(names)
    return re.sub(pattern, lambda found: f"{found[1]}('{next(remaining)}'", text)


def write_step(name, current, path, solid_names=()):
    """STEP을 쓴 뒤, 면의 이름을 파일에 적는다. solid_names가 있으면 입체의 이름도 적는다.

    OpenCASCADE의 STEP 쓰기는 위치 변환이 붙은 면의 이름을 빠뜨린다. 파일의 ADVANCED_FACE 순서는 형상의 면 순서와 같으므로
    순서대로 적는다. Nuri가 파일을 다시 읽어 면마다 넓이와 중심을 확인한다.
    """
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.product.name", name)
    writer = STEPControl_Writer()
    if writer.Transfer(current.shape, STEPControl_AsIs) != IFSelect_RetDone or writer.Write(path) != IFSelect_RetDone:
        raise StepError("step_write", "the shape engine could not write the STEP file", "")
    with open(path, encoding="utf-8") as file:
        text = file.read()
    text = rewrite_names(text, "ADVANCED_FACE", [current.name_of(face) for face in faces_of(current.shape)])
    if solid_names:
        text = rewrite_names(text, "MANIFOLD_SOLID_BREP|BREP_WITH_VOIDS", solid_names)
    with open(path, "w", encoding="utf-8") as file:
        file.write(text)


def face_entry(face, name):
    properties = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, properties)
    center = properties.CentreOfMass()
    return {"name": name, "area_mm2": properties.Mass(), "center_mm": [center.X(), center.Y(), center.Z()]}


def toml_value(value):
    if isinstance(value, dict):
        return "{ " + ", ".join(f"{key} = {toml_value(entry)}" for key, entry in value.items()) + " }"
    if isinstance(value, list):
        return "[" + ", ".join(toml_value(entry) for entry in value) + "]"
    if isinstance(value, str):
        return json.dumps(value)
    return repr(value)


def write_report(path, report):
    with open(path, "w", encoding="utf-8") as file:
        for key, value in report.items():
            file.write(f"{key} = {toml_value(value)}\n")


def build_part(steps):
    """적힌 순서대로 작업을 해서 부품 하나를 만든다."""
    current = None
    tools = {}  # 작업의 id마다 (더하기 또는 파내기, 입체)의 목록. 스케치이면 평면 (Frame)
    for step in steps:
        try:
            current = BUILDERS[step["type"]](step, current, tools)
        except StepError:
            raise
        except Exception as error:
            raise StepError("engine_error", f"the shape engine failed: {error}", f"feature.{step['id']}") from error
    return current


def placed_part(part):
    """부품의 STEP을 읽어 정한 자리에 놓고, 면마다 "<부품>/<이름>"을 붙인다."""
    shape, numbered = read_step(part["path"], part["faces"], f"part.{part['id']}.file")
    transform = gp_Trsf()
    transform.SetValues(*[value for row, shift in zip(part["turn"], part["shift_mm"]) for value in [*row, shift]])
    return moved(NamedShape(shape, [(face, f"{part['id']}/{part['names'][number - 1]}") for number, face in numbered]), transform)


def boxes_meet(first, second):
    (lower, upper), (other_lower, other_upper) = first, second
    return all(a < d and c < b for a, b, c, d in zip(lower, upper, other_lower, other_upper))


def overlaps_of(parts, placed):
    """서로 파고든 부품의 쌍과 겹친 부피. 닿기만 한 부품은 넣지 않는다."""
    boxes = [bounds_of(shape.shape) for shape in placed]
    volumes = [volume_of(shape.shape) for shape in placed]
    found = []
    for first in range(len(placed)):
        for second in range(first + 1, len(placed)):
            if not boxes_meet(boxes[first], boxes[second]):
                continue
            operation = BRepAlgoAPI_Common(placed[first].shape, placed[second].shape)
            names = [parts[first]["id"], parts[second]["id"]]
            if not operation.IsDone():
                raise StepError("boolean_failed", f"the shape engine could not compare {names[0]} and {names[1]}", f"part.{names[1]}")
            volume = volume_of(operation.Shape())
            if volume > SMALLEST_OVERLAP * min(volumes[first], volumes[second]):
                found.append({"parts": names, "volume_mm3": exact_volume(operation.Shape())})
    return found


def build_assembly(plan):
    """부품을 모두 놓은 묶음과 겹친 쌍"""
    placed = [placed_part(part) for part in plan["parts"]]
    together = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(together)
    for part in placed:
        builder.Add(together, part.shape)
    overlaps = overlaps_of(plan["parts"], placed) if plan["find_overlaps"] else []
    return NamedShape(together, [entry for part in placed for entry in part.names]), overlaps


def main(plan_path, step_path, report_path):
    with open(plan_path, "rb") as file:
        plan = tomllib.load(file)
    try:
        if "parts" in plan:
            current, overlaps = build_assembly(plan)
            write_step(plan["name"], current, step_path, [part["id"] for part in plan["parts"]])
        else:
            current, overlaps = build_part(plan["steps"]), []
            write_step(plan["name"], current, step_path)
    except StepError as error:
        write_report(report_path, {"status": "failed", "code": error.code, "message": error.message,
                                   "where": error.where, "hint": error.hint})
        return
    lower, upper = bounds_of(current.shape)
    write_report(report_path, {
        "status": "ok", "volume_mm3": exact_volume(current.shape), "lower_mm": lower, "upper_mm": upper,
        "solid_count": len(solids_of(current.shape)), "overlaps": overlaps,
        "faces": [face_entry(face, current.name_of(face)) for face in faces_of(current.shape)]})


if __name__ == "__main__":
    main(*sys.argv[1:])
