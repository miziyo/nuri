"""다른 CAD의 튜토리얼 코드를 그 툴에서 그대로 돌려 부피와 상자를 잰다. 쓰는 법은 README.md.

    python measure_references.py <묶음> <문서 폴더> <결과.json>

묶음: build123d_intro, build123d_steps, hinged_box, cadquery, door, drawn.
drawn은 코드가 없는 튜토리얼 (FreeCAD, SolidWorks)이다. 글에 적힌 순서대로 CadQuery로 만든다. 문서 폴더는 쓰지 않는다.
"""
import json
import math
import os
import re
import sys
import textwrap

# build123d 0.15는 nanocct로, CadQuery는 OCP로 OpenCASCADE를 부른다.
if len(sys.argv) > 1 and sys.argv[1] in ("build123d_intro", "build123d_steps", "hinged_box"):
    from nanocct.BRepBndLib import BRepBndLib
    from nanocct.BRepGProp import BRepGProp
    from nanocct.Bnd import Bnd_Box
    from nanocct.GProp import GProp_GProps
    from nanocct.TopAbs import TopAbs_SOLID
    from nanocct.TopExp import TopExp_Explorer
else:
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepGProp import BRepGProp
    from OCP.Bnd import Bnd_Box
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

RESULTS = {}


def mass_and_center(measure, shape):
    properties = GProp_GProps()
    measure(shape, properties)
    center = properties.CentreOfMass()
    return properties.Mass(), [center.X(), center.Y(), center.Z()]


def keep(name, thing):
    shape = getattr(thing, "wrapped", thing)
    # 기본 설정의 VolumeProperties는 매끈한 곡면에서 0.3%까지 틀린다. 조각마다 오차를 보는 적분을 쓴다 (README.md).
    volume, _ = mass_and_center(lambda *given: BRepGProp.VolumePropertiesGK_s(*given, 1e-6, False, True, False, False, False), shape)
    area, skin_center = mass_and_center(BRepGProp.SurfaceProperties_s, shape)
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    low, high = box.CornerMin(), box.CornerMax()
    explorer, solids = TopExp_Explorer(shape, TopAbs_SOLID), 0
    while explorer.More():
        solids += 1
        explorer.Next()
    RESULTS[name] = {"volume": volume, "area": area, "skin_center": skin_center, "solids": solids,
                     "lower": [low.X(), low.Y(), low.Z()], "upper": [high.X(), high.Y(), high.Z()]}
    print(name, round(volume, 4), solids, flush=True)


def marked_code(path):
    """문서가 쓰는 `# [이름]` 사이의 코드들"""
    return re.findall(r"^# \[([^\]]+)\]\n(.*?)^ *# \[\1\]", open(path).read(), re.S | re.M)


def build123d_intro(docs):
    for name, code in marked_code(os.path.join(docs, "general_examples.py")):
        number = re.fullmatch(r"Ex\. (\d+)", name)
        if number:
            space = {}
            exec("from build123d import *\n" + code, space)
            keep(f"ex{int(number[1]):02d}", space[f"ex{number[1]}"].part)


STEP_PARTS = {"sketch_then_extrude": ["plate"], "drawing_outlines": ["hook", "wire_hook"], "placing_features": ["panel"],
              "selecting_and_finishing": ["pedestal"], "beyond_extrude": ["adapter", "back_half"], "combining_solids": ["knob"],
              "tutorial_design": ["bracket"], "lego_block": ["brick"], "key_cap": ["key_cap"], "spiral_ramp": ["ramp"]}


def build123d_steps(docs):
    for page, wanted in STEP_PARTS.items():
        space = {}
        for name, code in marked_code(os.path.join(docs, "tutorials", page + ".py")):
            if "builder" not in name:
                try:
                    exec(code, space)
                except Exception as error:  # 그림만 그리는 조각은 실패해도 된다
                    print("skipped", page, name, repr(error)[:100])
        for name in wanted:
            keep(f"{page}.{name}", space[name])


def hinged_box(docs):
    space = {}
    for name, code in marked_code(os.path.join(docs, "tutorials", "hinged_box.py")):
        if "builder" in name or name in ("screw", "screws", "limit", "leaf"):
            continue
        if name == "open":
            code = "\n".join(code.split("\n")[:2])  # 뒤의 줄은 나사를 옮긴다
        exec(code, space)
        if name in ("assembly", "open"):
            for part in ("box", "box_leaf", "lid_leaf", "lid", "pin"):
                keep(f"{'open' if name == 'open' else 'closed'}.{part}", space[part])


def cadquery(docs):
    import cadquery as cq

    for section in re.split(r"\n(?=[^\n]+\n[-=]{5,}\n)", open(os.path.join(docs, "examples.rst")).read()):
        title = section.strip().split("\n")[0]
        found = re.finditer(r"\.\. cadquery::\n((?:[ \t]+:[^\n]*\n)*)((?:[ \t]+[^\n]*\n|\s*\n)+)", section)
        for count, block in enumerate(found, start=1):
            space = {"cq": cq, "cadquery": cq}
            exec(textwrap.dedent(block[2]), space)
            chosen = re.search(r":select: (\w+)", block[1])
            result = space[chosen[1] if chosen else "result"]
            shapes = result.vals() if hasattr(result, "vals") else [result]
            keep(f"{title} #{count}", shapes[0] if len(shapes) == 1 else cq.Compound.makeCompound(shapes))


def door(docs):
    import cadquery as cq

    os.chdir(docs)  # 단면 vslot-2020_1.dxf가 여기에 있다
    text = open("assy.rst").read()
    text = text[text.index("Final result"):text.index("Data export")]
    space = {"show_object": lambda *_, **__: None}
    exec(textwrap.dedent(text[text.index("    import cadquery"):]), space)
    to_left = space["door"].objects["left"].loc.inverse
    for child in space["door"].children:
        keep(child.name, child.obj.val().moved(to_left * child.loc))


def bearing_holder(cq):
    """FreeCAD: PartDesign Bearingholder Tutorial I. 기울기를 나중에 주지 않고, 처음부터 기울어진 평면으로 자른다."""
    lean = math.radians(2)

    def arch(radius, length):
        # 호와, 호에 접하며 2도 기운 곧은 옆면. 높이 -3 mm까지 내려간다.
        side, rise = radius * math.cos(lean), radius * math.sin(lean)
        foot = side + (rise + 3) * math.tan(lean)
        return cq.Workplane().moveTo(-foot, -3).lineTo(foot, -3).lineTo(side, rise).threePointArc((0, radius), (-side, rise)).close().extrude(length / 2, both=True)

    def radius_of(half_width):
        return (half_width - 3 * math.tan(lean)) * math.cos(lean)

    def between(back, front):
        # 높이 40 mm에서 z = back, front이고 아래로 갈수록 벌어지는 두 평면 사이
        def edge(height, place, way):
            return place + way * (40 - height) * math.tan(lean)
        corners = [(-10, edge(-10, back, -1)), (60, edge(60, back, -1)), (60, edge(60, front, 1)), (-10, edge(-10, front, 1))]
        return cq.Workplane("YZ").polyline(corners).close().extrude(100, both=True)

    body = arch(50 / math.cos(lean), 200).intersect(between(-22, 22))
    body = body.union(arch(radius_of(39), 200).intersect(between(0, 31))).union(arch(radius_of(32.5), 200).intersect(between(-31, 0)))
    room = arch(radius_of(42), 200).intersect(between(-14, 14))
    room = room.union(arch(radius_of(31), 200).intersect(between(0, 23))).union(arch(radius_of(24.5), 200).intersect(between(-23, 0)))
    foot = 11 + 34 * math.tan(lean)
    post = cq.Workplane(cq.Solid.makeCone(foot, 11, 34, cq.Vector(57, -3, 0), cq.Vector(0, 1, 0)))
    posts = post.union(post.mirror("YZ"))
    solid = body.union(posts).cut(room).cut(arch(22.5, 200))
    yield "bearing_holder until lean_in", solid.val()

    def near(shape, points):
        # 점마다 가장 가까운 모서리
        edges = shape.edges().vals()
        return shape.newObject([min(edges, key=lambda edge: edge.distance(cq.Vertex.makeVertex(*point))) for point in points])

    def top(radius, place, way):
        return (0, radius, place + way * (40 - radius) * math.tan(lean))

    outer, small, large = 50 / math.cos(lean), radius_of(32.5), radius_of(39)
    solid = near(solid, [(68, 31, 0), (-68, 31, 0)]).fillet(4)
    solid = near(solid, [(47.2, 14, 10), (-47.2, 14, 10)]).fillet(6)
    solid = near(solid, [top(outer, 22, 1), top(large, 22, 1), top(large, 31, 1), top(outer, -22, -1), top(small, -22, -1), top(small, -31, -1)]).fillet(3)
    room_top, ring_a, ring_b = radius_of(42), radius_of(31), radius_of(24.5)
    solid = near(solid, [top(room_top, 14, 1), top(ring_a, 14, 1), top(ring_a, 23, 1), top(room_top, -14, -1), top(ring_b, -14, -1)]).fillet(3)
    yield "bearing_holder until round_in", solid.val()

    def rod(radius, start, end):
        return cq.Workplane().workplane(offset=start).circle(radius).extrude(end - start)

    solid = solid.cut(cq.Workplane().box(300, 50, 300).translate((0, -25, 0)))
    for x in (-57, 57):
        for radius, start in ((12, 28), (7, -5)):
            solid = solid.cut(cq.Workplane(cq.Solid.makeCylinder(radius, 60, cq.Vector(x, start, 0), cq.Vector(0, 1, 0))))
    solid = solid.cut(rod(45, -17, 17)).cut(rod(34, 0, 26)).cut(rod(27.5, -26, 0))
    yield "bearing_holder", solid.val()


def slider_crank(cq, crank_angle):
    """FreeCAD: Tutorial KinematicAssembly. 자리는 미끄럼 크랭크의 식으로 셈한다. 부품의 크기는 Nuri가 정했다."""
    def rod(radius, start, end, x=0.0, y=0.0):
        return cq.Workplane().workplane(offset=start).center(x, y).circle(radius).extrude(end - start)

    def along(radius, start, end, z):
        return cq.Workplane("YZ").workplane(offset=start).center(0, z).circle(radius).extrude(end - start)

    base = cq.Workplane().box(160, 70, 10).translate((0, 0, 5)).edges("|Z").fillet(10)
    base = base.union(cq.Workplane().box(25, 16, 25).translate((-57.5, 0, 17.5))).union(along(12, -80, -45, 30)).cut(along(6.1, -90, 90, 30)).union(rod(6, 0, 38, 50))
    slider = along(6, -100, -8, 0).union(cq.Workplane().box(18, 12, 8).translate((-1, 0, 0))).union(rod(4, 4, 16))
    turn = math.acos((12 - 8) / 20)
    ends = [(20 + 8 * math.cos(turn), 8 * math.sin(turn)), (12 * math.cos(turn), 12 * math.sin(turn))]
    plate = cq.Workplane().polyline(ends + [(x, -y) for x, y in reversed(ends)]).close().extrude(8)
    crank = plate.union(rod(12, 0, 8)).union(rod(8, 0, 8, 20)).cut(rod(6.1, 0, 8)).union(rod(4, 8, 16, 20))
    link = cq.Workplane().center(30, 0).slot2D(76, 16).extrude(6).cut(rod(4.1, 0, 6)).cut(rod(4.1, 0, 6, 60))
    height = 20 * math.sin(math.radians(crank_angle))
    place = 50 + 20 * math.cos(math.radians(crank_angle)) - math.sqrt(60**2 - height**2)
    z_axis = ((0, 0, 0), (0, 0, 1))
    yield "slider_crank/base", base.val()
    yield "slider_crank/slider", slider.translate((place, 0, 30)).val()
    yield "slider_crank/crank", crank.rotate(*z_axis, crank_angle).translate((50, 0, 30)).val()
    yield "slider_crank/rod", link.rotate(*z_axis, math.degrees(math.asin(height / 60))).translate((place, 0, 40)).val()


def drawn(_):
    import cadquery as cq

    def block(size, corner=(0, 0, 0)):
        return cq.Workplane().box(*size, centered=False).translate(corner)

    def rod(radius, height, corner):
        return cq.Workplane().circle(radius).extrude(height).translate(corner)

    origin, x_axis, y_axis, z_axis = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
    # FreeCAD: Creating a simple part
    slope = block((60, 30, 30)).rotate(origin, y_axis, -30).translate((0, 0, 50 - 50 * math.tan(math.radians(30))))
    part = block((100, 30, 50)).edges("|Y and >X and >Z").fillet(20).cut(slope).cut(rod(5, 50, (65, 15, 0)))
    keep("simple_part", part.val())
    keep("simple_part_countersunk", part.cut(cq.Workplane(cq.Solid.makeCone(0, 7, 7)).translate((65, 15, 43))).val())
    # FreeCAD: Basic modeling
    keep("basic_modeling", block((50, 50, 750)).cut(block((40, 40, 750), (10, 10, 0))).val())
    # FreeCAD: Toothbrush head stand, 첫 모양
    stand = block((80, 80, 4)).edges("|Z").fillet(20).faces(">Z").edges().chamfer(1).faces("<Z").edges().chamfer(0.5)
    for x in (20, 60):
        for y in (20, 60):
            stand = stand.union(rod(1.5, 29, (x, y, 0)))
    keep("toothbrush_stand_open", stand.edges(cq.selectors.BoxSelector((15, 15, 3.9), (65, 65, 4.1))).chamfer(2).val())
    # FreeCAD: Whiffle ball
    pipe = rod(27.5, 120, (0, 0, -60))
    room = block((80, 80, 80), (-40, -40, -40)).union(pipe).union(pipe.rotate(origin, x_axis, 90)).union(pipe.rotate(origin, y_axis, 90))
    ball = block((90, 90, 90), (-45, -45, -45)).cut(room)
    for angle in (45, -45):
        frame = block((180, 180, 180), (-90, -90, -90)).cut(block((140, 112, 112), (-70, -56, -56)))
        ball = ball.cut(frame.rotate(origin, x_axis, 45).rotate(origin, z_axis, angle))
    keep("whiffle_sharp", ball.val())
    keep("whiffle_ball", ball.edges().fillet(1).val())
    # FreeCAD: Basic Part Design Tutorial 019. 비스듬한 면의 치수는 각으로 센다.
    def wedge(points, plane, length):
        return cq.Workplane(plane).polyline(points).close().extrude(length / 2, both=True)

    lean = math.atan2(26, 21)
    low, high = [(-26 + step * math.cos(lean), step * math.sin(lean)) for step in (7, 24)]
    part = wedge([(0, 0), (-26, 0), (-5, 26), (0, 26)], "YZ", 53)
    for left in (-26.5, 15.5):
        part = part.cut(block((11, 26, 5), (left, -26, 21)))
    for left in (-26.5, 19.5):
        part = part.union(block((7, 26, 16.7), (left, -26, 0)))
    keep("basic_part_design", part.cut(wedge([(0, low[1]), low, high, (0, high[1])], "YZ", 17)).val())
    # FreeCAD: Basic Attachment Tutorial. 네 빗면을 모두 점과 법선으로 잘라 낸다.
    part = block((70, 40, 40), (45, 70, -20))
    for point, normal in (((80, 70, 0), (0, -1, 1)), ((75, 90, 20), (1, 0, 2)), ((75, 70, 0), (1, -2, 0)), ((75, 70, 0), (1, -2, 2))):
        part = part.cut(cq.Workplane(cq.Plane(point, normal=normal)).rect(400, 400).extrude(200))
    keep("attachment", part.val())
    # FreeCAD: PartDesign tutorial
    grip = cq.Workplane().moveTo(0, 0).lineTo(0, 8).lineTo(80, 15).lineTo(90, 20).lineTo(130, 20).radiusArc((150, 0), 20).close().revolve(360, origin, x_axis)
    keep("handle", grip.cut(cq.Workplane("YZ").polygon(6, 10).extrude(200)).val())
    reach = 30 * math.cos(math.pi / 5) + math.sqrt(19**2 - (30 * math.sin(math.pi / 5)) ** 2)
    turns = [math.radians(90 + 72 * number) for number in range(5)]
    corners = []
    for turn in turns:
        corners += [(30 * math.cos(turn), 30 * math.sin(turn)), (reach * math.cos(turn + math.pi / 5), reach * math.sin(turn + math.pi / 5))]
    star = cq.Workplane().polyline(corners).close().extrude(5).union(cq.Workplane().pushPoints(corners[::2]).circle(8).extrude(5))
    star = star.cut(cq.Workplane().pushPoints(corners[1::2]).circle(11).extrude(5))
    holes = [(radius * math.cos(turn), radius * math.sin(turn)) for turn in turns for radius in (20, 30)]
    keep("star", star.cut(cq.Workplane().pushPoints(holes).circle(3).extrude(5)).val())
    for name, shape in bearing_holder(cq):
        keep(name, shape)
    for name, shape in slider_crank(cq, 60):
        keep(name, shape)
    # SolidWorks Teacher Guide: CD 상자와 보관함
    keep("cd_case", block((142, 124, 10)).val())
    keep("cd_storage_box", block((290, 164, 172)).cut(block((270, 144, 162), (10, 10, 10))).val())
    # SolidWorks Design Tutorials: Lesson 1 (tutor1), Lesson 2 (tutor2와 조립품). 조립품의 자리는 tutor1의 좌표다
    tutor1 = block((120, 120, 50)).edges("|Z").fillet(10).union(rod(35, 25, (60, 60, 50))).cut(rod(25, 75, (60, 60, 0)))
    tutor1 = tutor1.faces(">Z").edges().fillet(1.5).edges(cq.selectors.BoxSelector((-1, -1, 49.9), (121, 121, 50.1))).fillet(5).faces("<Z").shell(-2)
    tutor2 = block((120, 120, 90)).edges("|Z").fillet(10).faces(">Z").shell(-4)
    tutor2 = tutor2.cut(block((120, 120, 20), (0, 0, 70)).cut(block((116, 116, 20), (2, 2, 70)).edges("|Z").fillet(8)))
    keep("tutor1", tutor1.val())
    keep("tutor2", tutor2.val())
    keep("tutor/tutor2", tutor2.translate((0, 0, -70)).val())


if __name__ == "__main__":
    kind, docs, target = sys.argv[1], sys.argv[2], os.path.abspath(sys.argv[3])
    {function.__name__: function for function in (build123d_intro, build123d_steps, hinged_box, cadquery, door, drawn)}[kind](docs)
    with open(target, "w") as file:
        json.dump(RESULTS, file, indent=1)
