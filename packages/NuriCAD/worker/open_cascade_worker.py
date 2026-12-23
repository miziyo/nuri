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
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, \
    BRepBuilderAPI_MakeVertex, BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing, BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffset import BRepOffset_Skin
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeThickSolid, BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
from OCP.GC import GC_MakeArcOfCircle
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Intersection, GeomAbs_Plane
from OCP.gp import gp_Ax1, gp_Ax2, gp_Circ, gp_Dir, gp_Elips, gp_Pnt, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Interface import Interface_Static
from OCP.IFSelect import IFSelect_RetDone
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TopTools import TopTools_HSequenceOfShape, TopTools_IndexedDataMapOfShapeListOfShape, TopTools_ListOfShape

# 스케치 평면마다 (가로 축, 세로 축, 법선 축)의 번호. 면 위의 스케치도 법선 축이 같은 평면을 쓴다.
PLANE_AXES = {"xy": (0, 1, 2), "xz": (0, 2, 1), "yz": (1, 2, 0)}
PLANE_OF_NORMAL = {2: "xy", 1: "xz", 0: "yz"}
AXIS_ALIGNED = 1 - 1e-9
COPLANAR_MM = 1e-6
SMALLEST_CHANGE = 1e-12  # 이보다 작은 부피 변화 (앞 부피에 대한 비)는 바뀐 것이 없다고 본다
SMALLEST_OVERLAP = 1e-9  # 이보다 작은 겹침 (작은 부품의 부피에 대한 비)은 닿기만 한 것으로 본다
SEWING_MM = 1e-3  # 흩어진 면을 꿰맬 때 메우는 틈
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


def volume_of(shape):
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
    """스케치 평면: 2D 점 (a, b)를 3D 점 offset·normal + a·across + b·up으로 옮긴다.

    outward는 면의 바깥 방향이다 (normal의 +1 또는 -1, 평면이면 +1).
    """

    def __init__(self, across, up, normal, offset, outward=1):
        self.across, self.up, self.normal = across, up, normal
        self.offset = offset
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

    def point(self, pair, along=0.0):
        height = self.offset + along
        return gp_Pnt(*[pair[0] * a + pair[1] * b + height * c for a, b, c in zip(self.across, self.up, self.normal)])

    def vector(self, length):
        return gp_Vec(*[length * value for value in self.normal])


def frame_on_face(current, name, where):
    """이름이 같은 면들이 한 평면에 있을 때만 스케치를 놓는다."""
    frames = []
    for face in current.find(name, where):
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() != GeomAbs_Plane:
            raise StepError("not_flat", f'"{name}" is not flat', where)
        direction = surface.Plane().Axis().Direction()
        normal = [direction.X(), direction.Y(), direction.Z()]
        if not surface.Plane().Direct():
            normal = [-value for value in normal]
        if face.Orientation() == TopAbs_REVERSED:
            normal = [-value for value in normal]
        location = surface.Plane().Location()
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
    start = loop["edges"][-1]["to"]
    for entry in loop["edges"]:
        end = entry["to"]
        line_where = f"{where}.lines.{entry['id']}"
        if math.dist(start, end) < 1e-6:
            raise StepError("short_line", f'the line "{entry["id"]}" has no length', line_where)
        if "through" in entry:
            arc = GC_MakeArcOfCircle(frame.point(start, along), frame.point(entry["through"], along), frame.point(end, along))
            if not arc.IsDone():
                raise StepError("bad_arc", "the three points of the arc are on one line", line_where)
            edge = BRepBuilderAPI_MakeEdge(arc.Value()).Edge()
        elif "radii_mm" in entry:
            edge = ellipse_edge(entry, start, end, frame, along)
        else:
            edge = BRepBuilderAPI_MakeEdge(frame.point(start, along), frame.point(end, along)).Edge()
        maker.Add(edge)
        if not maker.IsDone():
            raise StepError("open_profile", "the profile does not connect", line_where)
        edges.append((maker.Edge(), entry["id"]))
        start = end
    return maker.Wire(), edges


def profile_face(step, frame, along):
    """윤곽의 면과, 변마다 (모서리, 선 id)를 만든다. inner의 윤곽은 구멍이다."""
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
    return face.Face(), edges


def prism(step, frame, begin, length):
    """begin (법선 방향 자리)에서 length만큼 민 입체와 면 이름"""
    base, edges = profile_face(step, frame, begin)
    maker = BRepPrimAPI_MakePrism(base, frame.vector(length))
    shape = maker.Shape()
    known = [(TopoDS.Face_s(maker.Generated(edge).First()), f"{step['id']}.side.{name}") for edge, name in edges]
    known.append((TopoDS.Face_s(maker.FirstShape()), f"{step['id']}.start"))
    known.append((TopoDS.Face_s(maker.LastShape()), f"{step['id']}.end"))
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


def apply_tool(step, current, operation, tool, tools, where, message, hint="Check the position and direction."):
    """입체 (tool)를 더하거나 파낸다. 되풀이와 거울이 다시 쓰도록 tools에 적어 둔다."""
    tools.setdefault(step["id"], []).append((operation, tool))
    if operation == "new":
        return finish(step, tool.shape, tool.names)
    before = volume_of(current.shape)
    result = combine(BRepAlgoAPI_Fuse if operation == "add" else BRepAlgoAPI_Cut, current, tool, step)
    after = volume_of(result.shape)
    if (after - before if operation == "add" else before - after) <= before * SMALLEST_CHANGE:
        raise StepError("no_effect", message, where, hint)
    return result


def frame_of(step, current, tools, where):
    """스케치를 놓을 평면: 앞의 스케치 작업, 면, 또는 xy, xz, yz 평면"""
    if "sketch" in step:
        return tools[step["sketch"]]
    if "face" in step:
        return frame_on_face(current, step["face"], f"{where}.face")
    return Frame.on_plane(step["plane"], step["offset_mm"])


def sketch(step, current, tools):
    """형상은 그대로 두고, 그린 평면만 적어 둔다."""
    tools[step["id"]] = frame_of(step, current, tools, f"feature.{step['id']}")
    return current


def extrude(step, current, tools):
    where = f"feature.{step['id']}"
    frame = frame_of(step, current, tools, where)
    sign = {"positive": 1, "negative": -1, "outward": frame.outward, "inward": -frame.outward, "both": 1}[step["direction"]]
    if step["through"]:
        reach = past_everything(current.shape) + abs(frame.offset)
        begin, length = (-reach, 2 * reach) if step["direction"] == "both" else (0.0, sign * reach)
    else:
        distance = step["distance_mm"]
        begin, length = (-distance / 2, distance) if step["direction"] == "both" else (0.0, sign * distance)
    tool = prism(step, frame, begin, length)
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
    axis = "xyz".index(step["axis"])
    sideways = [way for way in (frame.across, frame.up) if way != unit_axis(axis)]
    if len(sideways) != 1 or 1.0 not in sideways[0]:
        raise StepError("bad_value", f"the {step['axis']} axis is not in the plane of the sketch", f"{where}.axis")
    across = sideways[0].index(1.0)
    point = [frame.offset * value for value in frame.normal]
    point[across] = step["axis_at_mm"]
    base, edges = profile_face(step, frame, 0.0)
    lower, upper = bounds_of(base)
    if lower[across] < point[across] - COPLANAR_MM and upper[across] > point[across] + COPLANAR_MM:
        raise StepError("crosses_axis", "the profile crosses the axis of rotation", f"{where}.axis_at",
                        f"The profile covers {lower[across]:.6g} to {upper[across]:.6g} mm. The axis is at {point[across]:.6g} mm.")
    angle = step["angle_deg"]
    line = axis_line(axis, point, step["direction"] == "negative")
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
        known.append((TopoDS.Face_s(maker.FirstShape()), f"{step['id']}.start"))
        known.append((TopoDS.Face_s(maker.LastShape()), f"{step['id']}.end"))
    lookup = NamedShape(shape, known)
    tool = NamedShape(shape, [(face, lookup.name_of(face)) for face in faces_of(shape)])
    if volume_of(shape) <= 0:
        raise StepError("invalid_shape", "the revolved shape has no volume", where)
    if step["direction"] == "both":
        tool = moved(tool, rotation(line, -angle / 2))
    return apply_tool(step, current, step["operation"], tool, tools, where, NO_EFFECT)


def loft(step, current, tools):
    """두 스케치의 윤곽을 곧은 선으로 이은 입체. 옆면의 이름은 첫 스케치의 선에서 온다."""
    where = f"feature.{step['id']}"
    maker = BRepOffsetAPI_ThruSections(True, True)
    outlines = []
    for section in step["sections"]:
        frame = tools[section["sketch"]]
        base, edges = profile_face({"id": step["id"], **section}, frame, 0.0)
        maker.AddWire(profile_wire(section, frame, 0.0, where)[0])
        outlines.append((base, edges))
    failure = StepError("loft_failed", "the shape engine could not join the two sketches", f"{where}.profiles",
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
        side = next((name for edge, name in outlines[0][1] if touches(face, middle_of(edge))), None)
        names.append((face, side and f"{step['id']}.side.{side}"))
    return apply_tool(step, current, step["operation"], NamedShape(shape, names), tools, where, NO_EFFECT)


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


def hole(step, current, tools):
    where = f"feature.{step['id']}"
    frame = frame_on_face(current, step["face"], f"{where}.face")
    for number, center in enumerate(step["centers_mm"], start=1):
        length = past_everything(current.shape) if step["through"] else step["depth_mm"]
        name = f"{step['id']}.{number}"
        tool_step = {"id": name, "circle": {"id": "wall", "center_mm": center, "radius_mm": step["radius_mm"]}}
        tool = prism(tool_step, frame, 0.0, -frame.outward * length)
        renamed = {f"{name}.side.wall": f"{name}.wall", f"{name}.end": f"{name}.floor", f"{name}.start": f"{name}.start"}
        tool = NamedShape(tool.shape, [(face, renamed[known]) for face, known in tool.names])
        place, message = f"{where}.at.{number}", f"hole {number} at {center} mm does not touch the part"
        hint = "The two numbers are model coordinates on the face."
        room = head_room(step, frame, center, name)
        if room:
            current = apply_tool(step, current, "cut", room, tools, place, message, hint)
        current = apply_tool(step, current, "cut", tool, tools, place, message, hint)
        if not any(known == f"{name}.wall" for _, known in current.names):
            raise StepError("no_effect", message, place, hint)
    return current


def apply_copies(step, current, tools, transform, prefix, label):
    """앞 작업의 입체를 옮겨 같은 순서로 더하거나 파낸다."""
    where = f"feature.{step['id']}.features"
    for source in step["features"]:
        for operation, tool in list(tools[source]):
            copy = moved(tool, transform, lambda name: f"{prefix}.{name}")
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
    frame = Frame.on_plane(step["plane"], step["offset_mm"])
    transform = gp_Trsf()
    transform.SetMirror(gp_Ax2(frame.point([0.0, 0.0]), gp_Dir(frame.vector(1.0))))
    if step["features"]:
        return apply_copies(step, current, tools, transform, step["id"], "the mirror image")
    image = moved(current, transform, lambda name: f"{step['id']}.{name}")
    return apply_tool(step, current, "add", image, tools, f"feature.{step['id']}.plane", "the mirror image adds nothing",
                      "The shape is already symmetric about this plane.")


def shell(step, current, tools):
    where = f"feature.{step['id']}"
    opened = TopTools_ListOfShape()
    for name in step["open"]:
        for face in current.find(name, f"{where}.open"):
            opened.Append(face)
    failure = StepError("shell_failed", f"the shape engine could not make a wall of {step['thickness_mm']} mm", f"{where}.thickness",
                        "Use a thinner wall, or put this step before the fillets and holes.")
    maker = BRepOffsetAPI_MakeThickSolid()
    try:
        maker.MakeThickSolidByJoin(current.shape, opened, -step["thickness_mm"], 1e-6, BRepOffset_Skin, False, False, GeomAbs_Intersection)
        maker.Build()
        if not maker.IsDone():
            raise failure
        result = simplified(maker.Shape())
    except StepError:
        raise
    except Exception as error:
        raise failure from error
    if not 0 < volume_of(result) < volume_of(current.shape) * (1 - SMALLEST_CHANGE):
        raise failure
    is_opened = [any(face.IsSame(other) for other in opened) for face, _ in current.names]
    kept = [entry for entry, gone in zip(current.names, is_opened) if not gone]
    inner = [(TopoDS.Face_s(made), f"{step['id']}.inner.{name}")
             for face, name in kept for made in maker.Generated(face) if made.ShapeType() == TopAbs_FACE]
    lookup = NamedShape(result, inner + kept)
    # 남은 면은 연 자리의 벽 두께 면이다.
    return finish(step, result, [(face, lookup.name_of(face) or f"{step['id']}.rim") for face in faces_of(result)])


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
    where = f"feature.{step['id']}"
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
            made += [(TopoDS.Face_s(face), f"{step['id']}.{number}.face")
                     for face in maker.Generated(maker.Edge(contour, index)) if face.ShapeType() == TopAbs_FACE]
    lookup = NamedShape(result, made)
    names = [(face, name or lookup.name_of(face) or f"{step['id']}.corner")
             for face, name in carried_names(maker, current.names, result)]
    if not BRepCheck_Analyzer(result).IsValid():
        raise StepError("invalid_shape", f"the shape engine made an invalid {step['type']}", where,
                        "Where a round wall meets a flat side smoothly, the engine cannot end the rounding. "
                        "Make the flat part wider, round the edge, then cut the part to its width.")
    return finish(step, result, names)


BUILDERS = {"sketch": sketch, "import": import_step, "remove": remove, "extrude": extrude, "revolve": revolve, "loft": loft, "hole": hole, "fillet": round_edges, "chamfer": round_edges,
            "shell": shell, "inner_space": inner_space, "pattern": pattern, "mirror": mirror}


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
                found.append({"parts": names, "volume_mm3": volume})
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
        "status": "ok", "volume_mm3": volume_of(current.shape), "lower_mm": lower, "upper_mm": upper,
        "solid_count": len(solids_of(current.shape)), "overlaps": overlaps,
        "faces": [face_entry(face, current.name_of(face)) for face in faces_of(current.shape)]})


if __name__ == "__main__":
    main(*sys.argv[1:])
