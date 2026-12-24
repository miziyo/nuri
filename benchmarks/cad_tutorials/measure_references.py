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
