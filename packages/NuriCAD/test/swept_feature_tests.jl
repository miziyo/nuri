# 다른 CAD의 기본 튜토리얼에 필요했던 기능의 시험 (작업 197): 기울인 평면, 길과 나선, 매끈한 곡선, 비틀기, 면 그대로 밀기, 빼기 기울기, 글자, 바깥 껍질.

const TILTED = other_feature("tilted", "plane", "plane = \"xy\"\naxis = \"y\"\nangle = 30")
const PIPE_RING = """
points = {o = [0, 0], a = ["4 mm", 0], b = ["3 mm", 0]}
circles = [{id = "skin", center = "o", radius = "4 mm"}, {id = "bore", center = "o", radius = "3 mm"}]"""
# 곧은 20 mm, 반지름 30 mm의 90도 굽이. 첫 점에서 z를 따라 출발한다.
const BENT_ROAD = """
points = {a = [0, 0], b = [0, "20 mm"], m = ["30 mm", "20 mm"], c = ["30 mm", "50 mm"]}
edges = [{id = "up", from = "a", to = "b"}, {id = "bend", from = "c", to = "b", center = "m"}]"""
const COIL = sketch_feature("wire", "plane = \"xz\""; table="points = {o = [\"10 mm\", 0]}\ncircles = [{id = \"skin\", center = \"o\", radius = \"2 mm\"}]") *
             other_feature("spring", "sweep", "profile = \"wire\"\nhelix = {radius = \"10 mm\", pitch = \"6 mm\", height = \"6 mm\"}")
column(keys) = other_feature("body", "extrude", "plane = \"xy\"\nrectangle = {corner = [\"-9 mm\", \"-9 mm\"], size = [\"18 mm\", \"18 mm\"]}\ndistance = \"10 mm\"\n$(keys)")
const SIDES = "faces = [\"body.side.left\", \"body.side.right\", \"body.side.top\", \"body.side.bottom\"]"

@testset "점을 지나는 매끈한 곡선" begin
    # OpenCASCADE 7.9의 GeomAPI_Interpolate가 준 값. 매개변수는 전체 길이의 비율이다.
    curve = NuriCAD.SmoothCurve([(55, 30), (50, 35), (40, 30), (30, 20), (20, 25), (10, 20), (0, 20)])
    long = curve.places[end]
    @test collect(curve.slopes[1]) ≈ [-0.5641730461, 1.3654032543] atol = 1e-9
    @test collect(NuriCAD.curve_point(curve, 0.13 * long)) ≈ [48.84013976, 35.08043595] atol = 1e-7
    @test collect(NuriCAD.curve_point(curve, 0.5 * long)) ≈ [30.01286514, 19.99879032] atol = 1e-7
    @test collect(NuriCAD.curve_point(curve, 0.77 * long)) ≈ [14.39719862, 22.94268062] atol = 1e-7
    short = NuriCAD.SmoothCurve([(0, 0), (10, 5), (15, 0)])
    @test collect(NuriCAD.curve_point(short, short.places[end] / 2)) ≈ [8.35471529, 5.26699295] atol = 1e-7
end

@testset "화면에 그릴 윤곽" begin
    function curves(profile)
        model = NuriCAD.model_from_text(model_text(other_feature("s", "sketch", "plane = \"xy\"\n$(profile)")))
        return NuriCAD.outline_curves(NuriCAD.add_profile!(Dict{String, Any}(), only(model.features), model))
    end
    distances(curve, center) = [hypot((point .- center)...) for point in curve]
    @test curves("rectangle = {corner = [0, 0], size = [\"3 mm\", \"4 mm\"]}") == [[(0, 0), (3, 0)], [(3, 0), (3, 4)], [(3, 4), (0, 4)], [(0, 4), (0, 0)]]
    round = only(curves("circle = {center = [\"1 mm\", \"2 mm\"], diameter = \"6 mm\"}"))
    @test all(distances(round, (1, 2)) .≈ 3)
    # 원점을 가운데로 하는 반지름 5 mm의 반원 (위쪽을 지난다)과 닫는 선
    half(top) = curves("lines = [{id = \"arc\", to = [\"-5 mm\", 0], through = [0, \"$(top) mm\"]}, {id = \"close\", to = [\"5 mm\", 0]}]")
    for top in (5, -5)
        arc = half(top)[1]
        @test all(distances(arc, (0, 0)) .≈ 5)
        @test all(isapprox.(arc[1], (5, 0); atol=1e-12)) && all(isapprox.(arc[end], (-5, 0); atol=1e-12))
        @test sign(arc[length(arc) ÷ 2][2]) == sign(top)
    end
    # 타원의 호: 모든 점이 타원 위에 있다.
    quarter = curves("lines = [{id = \"arc\", to = [0, \"2 mm\"], ellipse = [0, 0]}, {id = \"a\", to = [0, 0]}, {id = \"b\", to = [\"5 mm\", 0]}]")[1]
    @test all(point -> isapprox((point[1] / 5)^2 + (point[2] / 2)^2, 1; atol=1e-9), quarter)
    # 무게가 cos(45°)인 2차 베지에 곡선은 정확한 1/4 원이다.
    bend = curves("lines = [{id = \"arc\", to = [0, \"5 mm\"], bezier = [[\"5 mm\", \"5 mm\"]], weights = [1, $(cosd(45)), 1]}, {id = \"a\", to = [0, 0]}, {id = \"b\", to = [\"5 mm\", 0]}]")[1]
    @test all(distances(bend, (0, 0)) .≈ 5)
end

@testset "길, 평면, 기울기, 글자의 계획과 오류" begin
    code_and_place(features) = caught_error(() -> plan_text(model_text(features)))
    @test code_and_place(BLOCK * TILTED) == ("no error", "")
    @test code_and_place(BLOCK * replace(TILTED, "angle = 30" => ""))[1] == "missing_key"
    through_points(points, more="") = code_and_place(BLOCK * other_feature("lean", "plane", "points = $(points)\n$(more)"))
    @test through_points("[[0, 0, 0], [\"9 mm\", 0, 0], [0, 0, \"2 mm\"]]", "offset = \"1 mm\"\naxis = \"x\"\nangle = 5") == ("no error", "")
    @test through_points("[[0, 0, 0], [\"9 mm\", 0, 0], [\"-2 mm\", 0, 0]]") == ("bad_value", "feature.lean.points")
    @test through_points("[[0, 0, 0], [0, 0, 0], [\"-2 mm\", 0, 0]]") == ("bad_value", "feature.lean.points")
    @test through_points("[[0, 0, 0], [\"9 mm\", 0, 0]]") == ("bad_value", "feature.lean.points")
    @test through_points("[[0, 0, 0], [9, 0, 0], [0, 0, \"2 mm\"]]") == ("missing_unit", "feature.lean.points[2]")
    @test through_points("[[0, 0, 0], [\"9 mm\", 0, 0], [0, 0, \"2 mm\"]]", "plane = \"xy\"") == ("sketch_plane", "feature.lean.points")
    ring = sketch_feature("ring", "plane = \"xy\""; table=PIPE_RING)
    road = sketch_feature("road", "plane = \"xz\""; table=BENT_ROAD)
    pipe(keys) = other_feature("pipe", "sweep", "profile = \"ring\"\n$(keys)")
    @test code_and_place(ring * road * pipe("path = \"road\"")) == ("no error", "")
    @test code_and_place(ring * road * pipe(""))[1] != "no error"
    @test code_and_place(ring * road * pipe("path = \"road\"\nhelix = {radius = \"9 mm\", pitch = \"3 mm\", height = \"9 mm\"}"))[1] != "no error"
    @test code_and_place(ring * pipe("path = \"road\"")) == ("no_feature", "feature.pipe.path")
    @test code_and_place(COIL) == ("no error", "")

    push_face(keys) = BLOCK * other_feature("more", "extrude", "outline = \"body.end\"\n$(keys)")
    @test code_and_place(push_face("distance = \"3 mm\"")) == ("no error", "")
    @test code_and_place(push_face("distance = \"3 mm\"\nplane = \"xy\""))[1] != "no error"
    @test code_and_place(push_face("distance = \"3 mm\"\ntwist = 10"))[1] != "no error"
    @test code_and_place(push_face("distance = \"3 mm\"\ndirection = \"positive\""))[1] != "no error"
    @test code_and_place(BLOCK * other_feature("pit", "extrude", "operation = \"cut\"\nface = \"body.end\"\ncircle = {center = [0, 0], diameter = \"3 mm\"}\ndistance = \"through\"\ntwist = 10"))[1] != "no error"

    reach(keys) = code_and_place(BLOCK * other_feature("post", "extrude", "face = \"body.end\"\ncircle = {center = [0, 0], diameter = \"3 mm\"}\n$(keys)"))
    @test reach("distance = \"next\"") == ("no error", "")
    @test reach("until = \"body.start\"\ndirection = \"inward\"") == ("no error", "")
    @test reach("") == ("missing_key", "feature.post.distance")
    @test reach("distance = \"3 mm\"\nuntil = \"body.end\"") == ("missing_key", "feature.post.distance")
    @test reach("distance = \"next\"\ndirection = \"both\"") == ("bad_value", "feature.post.direction")
    @test reach("distance = \"next\"\noperation = \"common\"") == ("bad_value", "feature.post.distance")
    @test reach("distance = \"3 mm\"\nwiden_corners = \"sharp\"") == ("missing_key", "feature.post.widen")
    @test reach("distance = \"3 mm\"\nband = \"1 mm\"\nwiden_corners = \"sharp\"") == ("no error", "")
    @test reach("distance = \"3 mm\"\nband = \"0 mm\"") == ("bad_value", "feature.post.band")
    @test code_and_place(replace(BLOCK, "\"20 mm\"" => "\"next\""))[1] == "first_feature"
    @test code_and_place(BLOCK * other_feature("half", "split", "plane = \"xy\"\nkeep = \"inward\"")) == ("bad_value", "feature.half.keep")

    text(keys) = BLOCK * other_feature("name", "text", "face = \"body.end\"\nat = [\"20 mm\", \"15 mm\"]\n$(keys)")
    @test code_and_place(text("text = \"A\"\nsize = \"9 mm\"\ndepth = \"1 mm\"")) == ("no error", "")
    @test code_and_place(text("text = \"\"\nsize = \"9 mm\"\ndepth = \"1 mm\""))[1] != "no error"
    @test code_and_place(text("text = \"A\"\nsize = \"9 mm\"")) == ("missing_key", "feature.name.depth")
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "형상 엔진: 길, 평면, 기울기, 글자" begin
        mktempdir() do directory
            build(features) = build_model(write_model(directory, features); engine=OpenCascade())
            names(built) = sort(unique(face.name for face in built.faces))

            # 기울인 평면의 구멍: 비스듬히 뚫은 길이는 두께 / cos(30)이다.
            bore = other_feature("bore", "extrude", "operation = \"cut\"\nface = \"tilted\"\ndirection = \"both\"\ndistance = \"through\"\ncircle = {center = [\"10 mm\", \"15 mm\"], diameter = \"4 mm\"}")
            @test build(BLOCK * TILTED * bore).volume_mm3 ≈ 24000 - pi * 2^2 * 20 / cosd(30) rtol = 1e-7

            # 파푸스: 부피 = 단면의 넓이 × 단면 가운데가 지난 길이. 관의 단면이 길과 직각이고 가운데가 길 위에 있다.
            pipe = build(sketch_feature("ring", "plane = \"xy\""; table=PIPE_RING) * sketch_feature("road", "plane = \"xz\""; table=BENT_ROAD) *
                         other_feature("pipe", "sweep", "profile = \"ring\"\npath = \"road\""))
            @test pipe.volume_mm3 ≈ pi * (4^2 - 3^2) * (20 + 30 * pi / 2) rtol = 1e-7
            @test names(pipe) == ["pipe.end", "pipe.side.bore", "pipe.side.skin", "pipe.start"]
            # 스프링 한 바퀴: 축을 지나는 평면의 단면이 2πR을 돈다. 오르는 것은 부피를 바꾸지 않는다.
            @test build(COIL).volume_mm3 ≈ pi * 2^2 * 2 * pi * 10 rtol = 1e-3

            # 비틀며 민 입체의 부피는 넓이 × 높이 그대로다 (모든 높이의 단면이 같다).
            @test build(column("twist = 45")).volume_mm3 ≈ 18 * 18 * 10 rtol = 1e-4

            # 면 그대로 밀기
            taller = build(BLOCK * other_feature("more", "extrude", "outline = \"body.end\"\ndistance = \"3 mm\""))
            @test taller.volume_mm3 ≈ 40 * 30 * 23 rtol = 1e-9
            @test "more.end" in names(taller)
            pocket = build(BLOCK * other_feature("more", "extrude", "operation = \"cut\"\noutline = \"body.end\"\ndistance = \"3 mm\""))
            @test pocket.volume_mm3 ≈ 40 * 30 * 17 rtol = 1e-9

            # 빼기 기울기: 바닥을 그대로 두면 위가 h tan(각)씩 줄어든 각뿔대가 된다.
            narrow = 18 - 2 * 10 * tand(15)
            drafted = build(column("") * other_feature("lean", "draft", "$(SIDES)\nfrom = \"body.start\"\nangle = 15"))
            @test drafted.volume_mm3 ≈ 10 * (18^2 + 18 * narrow + narrow^2) / 3 rtol = 1e-9
            @test "body.side.left" in names(drafted)
            wide = 18 + 2 * 10 * tand(15)
            @test build(column("") * other_feature("lean", "draft", "$(SIDES)\nfrom = \"body.start\"\nangle = -15")).volume_mm3 ≈ 10 * (18^2 + 18 * wide + wide^2) / 3 rtol = 1e-9

            # 바깥 껍질과 닫힌 껍질
            shell(keys) = build(BLOCK * other_feature("wall", "shell", keys)).volume_mm3
            @test shell("thickness = \"2 mm\"") ≈ 24000 - 36 * 26 * 16 rtol = 1e-9
            @test shell("thickness = \"2 mm\"\nside = \"outside\"") ≈ 44 * 34 * 24 - 24000 rtol = 1e-9
            # 둥근 모서리: 면 6개의 판 + 모서리의 1/4 원기둥 + 모퉁이의 1/8 공
            @test shell("thickness = \"2 mm\"\nside = \"outside\"\ncorners = \"round\"") ≈ 2 * 2 * (40 * 30 + 30 * 20 + 20 * 40) + pi * 2^2 * (40 + 30 + 20) + 4 / 3 * pi * 2^3 rtol = 1e-6

            # 겹친 곳만 남기기
            common = other_feature("keep", "extrude", "operation = \"common\"\nplane = \"xy\"\ndistance = \"20 mm\"\ncircle = {center = [\"20 mm\", \"15 mm\"], diameter = \"10 mm\"}")
            @test build(BLOCK * common).volume_mm3 ≈ pi * 5^2 * 20 rtol = 1e-7

            # 얇은 판의 접시머리: 원뿔만으로 판이 다 뚫린다. 2 mm 판에서 지름 10 → 6이다 (90도).
            sheet = replace(BLOCK, "distance = \"20 mm\"" => "distance = \"2 mm\"")
            sunk = build(sheet * other_feature("h", "hole", "face = \"body.end\"\nat = [[\"20 mm\", \"15 mm\"]]\ndiameter = \"5 mm\"\ncountersink = \"10 mm\""))
            @test sunk.volume_mm3 ≈ 2400 - pi * 2 / 3 * (25 + 15 + 9) rtol = 1e-9
            @test "h.1.sink" in names(sunk)

            # 글자의 부피는 글꼴마다 다르다. 새긴 만큼과 도드라진 만큼이 같은지 본다.
            letters(keys) = build(BLOCK * other_feature("name", "text", "text = \"Nuri\"\nface = \"body.end\"\nat = [\"20 mm\", \"15 mm\"]\nsize = \"9 mm\"\ndepth = \"1 mm\"\n$(keys)"))
            raised, engraved = letters("").volume_mm3 - 24000, 24000 - letters("operation = \"cut\"").volume_mm3
            @test raised > 20
            @test raised ≈ engraved rtol = 1e-6

            # 축의 밑동을 빙 두른 둥글기. 엔진이 이 면의 경계를 거꾸로 적는다 (NuriGeometry의 turned_faces).
            boss = other_feature("boss", "extrude", "face = \"body.end\"\ncircle = {center = [\"20 mm\", \"15 mm\"], diameter = \"16 mm\"}\ndistance = \"10 mm\"")
            blend = other_feature("blend", "fillet", "between = [[\"boss.side.round\", \"body.end\"]]\nradius = \"3 mm\"")
            ring = pi * (11^2 - 8^2) * 3 - 2 * pi * (pi * 3^2 / 4) * (11 - 4 * 3 / (3 * pi))
            @test build(BLOCK * boss * blend).volume_mm3 ≈ 24000 + pi * 8^2 * 10 + ring rtol = 1e-7
        end
    end

    @testset "형상 엔진: 만나는 데까지 밀기, 윤곽 띄우기, 자르기" begin
        mktempdir() do directory
            build(features) = build_model(write_model(directory, features); engine=OpenCascade())
            names(built) = sort(unique(face.name for face in built.faces))
            code(features) = caught_error(() -> build(features))[1]
            post(keys) = other_feature("post", "extrude", "circle = {center = [\"20 mm\", \"15 mm\"], diameter = \"4 mm\"}\n$(keys)")
            # 몸 (z = 0에서 20 mm) 위에 떠 있는 판 (z = 40에서 45 mm)과 막대 (y 방향, 가운데 z = 50 mm, 반지름 10 mm)
            roof = other_feature("roof", "extrude", "plane = \"xy\"\noffset = \"40 mm\"\ndistance = \"5 mm\"\nrectangle = {corner = [0, 0], size = [\"40 mm\", \"30 mm\"]}")
            rod = other_feature("rod", "extrude", "plane = \"xz\"\ndistance = \"30 mm\"\ncircle = {center = [\"20 mm\", \"50 mm\"], diameter = \"20 mm\"}")
            flat = build(BLOCK * roof * post("face = \"body.end\"\ndistance = \"next\""))
            @test flat.volume_mm3 ≈ 24000 + 6000 + 4 * pi * 20 rtol = 1e-9
            @test isempty(flat.warnings)
            # 막대까지의 높이는 30 - sqrt(100 - x²)이고, 기둥의 반지름은 2 mm다.
            width = 4 / 20000
            under_rod = sum(2 * sqrt(4 - x^2) * (30 - sqrt(100 - x^2)) * width for x in range(-2 + width / 2, 2 - width / 2; length=20000))
            for keys in ("distance = \"next\"", "until = \"rod.side.round\"")
                @test build(BLOCK * rod * post("face = \"body.end\"\n$(keys)")).volume_mm3 ≈ 24000 + pi * 100 * 30 + under_rod rtol = 1e-6
            end
            # 파낼 때는 처음 만나는 살만 뚫는다.
            from_above(keys) = post("operation = \"cut\"\nplane = \"xy\"\noffset = \"60 mm\"\ndirection = \"negative\"\n$(keys)")
            @test build(BLOCK * roof * from_above("distance = \"next\"")).volume_mm3 ≈ 30000 - 4 * pi * 5 rtol = 1e-9
            @test build(BLOCK * roof * from_above("until = \"body.start\"")).volume_mm3 ≈ 30000 - 4 * pi * 25 rtol = 1e-9
            # z = 1.5 x인 평면까지 더한 기둥: 가운데의 높이 (30 - 20 mm) × 넓이
            slope = replace(TILTED, "angle = 30" => "angle = $(-atand(1.5))")
            @test build(BLOCK * slope * post("face = \"body.end\"\nuntil = \"tilted\"")).volume_mm3 ≈ 24000 + 4 * pi * 10 rtol = 1e-9
            @test code(BLOCK * post("face = \"body.end\"\ndistance = \"next\"")) == "not_reached"
            wide = replace(post("face = \"body.end\"\nuntil = \"rod.side.round\""), "\"4 mm\"" => "\"25 mm\"")
            @test code(BLOCK * rod * wide) == "not_reached"

            # 가운데가 빈 관의 옆구리: 앞의 벽만 뚫는다. 관보다 넓은 윤곽은 앞뒤의 벽이 이어져 있어서 정할 수 없다.
            tube = sketch_feature("ring", "plane = \"xy\""; table=PIPE_RING) * other_feature("tube", "extrude", "profile = \"ring\"\ndistance = \"20 mm\"")
            side(diameter, distance) = tube * other_feature("port", "extrude", "operation = \"cut\"\nplane = \"yz\"\noffset = \"9 mm\"\ndirection = \"negative\"\ndistance = \"$(distance)\"\ncircle = {center = [0, \"10 mm\"], diameter = \"$(diameter) mm\"}")
            whole = build(tube).volume_mm3
            # 엔진의 부피 적분은 구멍 뚫린 관에서 전체 부피의 4e-6쯤 어긋난다.
            wall = sum(2 * sqrt(1 - y^2) * (sqrt(16 - y^2) - sqrt(9 - y^2)) * 1e-4 for y in range(-1 + 5e-5, 1 - 5e-5; length=20000))
            @test whole - build(side(2, "next")).volume_mm3 ≈ wall atol = 1e-5 * whole
            @test whole - build(side(2, "through")).volume_mm3 ≈ 2 * wall atol = 1e-5 * whole
            @test code(side(7, "next")) == "not_reached"
            # 턱이 있는 윤곽: 기둥의 일부가 턱에 걸리고 나머지는 지붕까지 간다. 어디까지인지 정할 수 없다.
            shelf = other_feature("shelf", "extrude", "plane = \"xy\"\noffset = \"30 mm\"\ndistance = \"2 mm\"\nrectangle = {corner = [0, 0], size = [\"20 mm\", \"30 mm\"]}")
            @test code(BLOCK * roof * shelf * post("face = \"body.end\"\ndistance = \"next\"")) == "not_reached"

            # 윤곽 띄우기: 한 변이 10 mm인 정사각형
            square_text(keys) = other_feature("body", "extrude", "plane = \"xz\"\ndistance = \"3 mm\"\nrectangle = {corner = [0, 0], size = [\"10 mm\", \"10 mm\"]}\n$(keys)")
            square(keys) = build(square_text(keys))
            grown = square("widen = \"2 mm\"")
            @test grown.volume_mm3 ≈ 3 * (100 + 4 * 10 * 2 + 4 * pi) rtol = 1e-9
            @test names(grown) == ["body.end", "body.side.bottom", "body.side.corner", "body.side.left", "body.side.right", "body.side.top", "body.start"]
            @test square("widen = \"2 mm\"\nwiden_corners = \"sharp\"").volume_mm3 ≈ 3 * 14^2 rtol = 1e-9
            @test square("widen = \"-2 mm\"").volume_mm3 ≈ 3 * 6^2 rtol = 1e-9
            @test caught_error(() -> square("widen = \"-6 mm\"")) == ("bad_profile", "feature.body.widen")
            ring = build(sketch_feature("ring", "plane = \"xy\""; table=PIPE_RING) * other_feature("body", "extrude", "profile = \"ring\"\ndistance = \"3 mm\"\nwiden = \"0.5 mm\""))
            @test ring.volume_mm3 ≈ 3 * pi * (4.5^2 - 2.5^2) rtol = 1e-9
            @test names(ring) == ["body.end", "body.side.bore", "body.side.skin", "body.start"]
            # 반지름 1 mm 이하의 원을 안으로 띄우면 형상 엔진의 함수가 프로그램째 죽었다.
            pin(keys) = build("[[feature]]\nid = \"pin\"\ntype = \"extrude\"\nplane = \"xy\"\ncircle = { center = [0, 0], diameter = \"2 mm\" }\ndistance = \"3 mm\"\n" * keys)
            @test pin("widen = \"-0.4 mm\"").volume_mm3 ≈ 3pi * 0.6^2 rtol = 1e-9
            @test pin("band = \"0.4 mm\"").volume_mm3 ≈ 3pi * (1 - 0.6^2) rtol = 1e-9
            @test caught_error(() -> pin("widen = \"-1 mm\"")) == ("bad_profile", "feature.pin.widen")
            @test caught_error(() -> pin("band = \"1 mm\"")) == ("bad_profile", "feature.pin.band")
            lip = build(BLOCK * other_feature("lip", "extrude", "outline = \"body.end\"\nwiden = \"-5 mm\"\ndistance = \"3 mm\""))
            @test lip.volume_mm3 ≈ 24000 + 30 * 20 * 3 rtol = 1e-9
            @test "lip.side.body.side.left" in names(lip)

            # 테두리의 띠: 안쪽은 양수, 바깥쪽은 음수. 바깥으로 벌어지는 모퉁이는 둥글다.
            @test square("band = \"2 mm\"").volume_mm3 ≈ 3 * (10^2 - 6^2) rtol = 1e-9
            @test square("band = \"-2 mm\"").volume_mm3 ≈ 3 * (4 * 10 * 2 + 4 * pi) rtol = 1e-9
            @test square("band = \"-2 mm\"\nwiden_corners = \"sharp\"").volume_mm3 ≈ 3 * (14^2 - 10^2) rtol = 1e-9
            @test square("widen = \"-1 mm\"\nband = \"2 mm\"").volume_mm3 ≈ 3 * (8^2 - 4^2) rtol = 1e-9
            @test ["body.side.band.left", "body.side.left"] ⊆ names(square("band = \"2 mm\""))
            @test caught_error(() -> square("band = \"5 mm\"")) == ("bad_profile", "feature.body.band")
            # 면의 테두리를 따라 판다. 면 안의 구멍 (지름 6 mm)은 띠에 들어가지 않는다.
            drilled = BLOCK * other_feature("bore", "hole", "face = \"body.end\"\nat = [[\"20 mm\", \"15 mm\"]]\ndiameter = \"6 mm\"")
            step_cut = build(drilled * other_feature("step", "extrude", "operation = \"cut\"\noutline = \"body.end\"\nband = \"4 mm\"\ndistance = \"5 mm\""))
            @test step_cut.volume_mm3 ≈ 24000 - 20 * pi * 9 - 5 * (40 * 30 - 32 * 22) rtol = 1e-9

            # 자르기
            half(keys) = build(BLOCK * TILTED * other_feature("half", "split", keys))
            right = half("plane = \"yz\"\noffset = \"10 mm\"")
            @test right.volume_mm3 ≈ 30 * 30 * 20 rtol = 1e-9
            @test "half.face" in names(right) && !("body.side.left" in names(right))
            @test half("plane = \"yz\"\noffset = \"10 mm\"\nkeep = \"negative\"").volume_mm3 ≈ 10 * 30 * 20 rtol = 1e-9
            @test code(BLOCK * other_feature("half", "split", "plane = \"xy\"\noffset = \"-1 mm\"")) == "no_effect"
            # 몸의 가운데 높이에서 가운데를 지나게 기울인 평면은 부피를 반으로 나눈다.
            leaning = replace(TILTED, "angle = 30" => "through = [\"20 mm\", 0, \"10 mm\"]\nangle = 20\noffset = \"10 mm\"")
            @test build(BLOCK * leaning * other_feature("half", "split", "face = \"tilted\"")).volume_mm3 ≈ 12000 rtol = 1e-9

            # 세 점을 지나는 평면은 모퉁이의 사면체 (10 × 15 × 12 / 6)를 자른다. + 쪽은 세 점이 시계 반대 방향으로 보이는 쪽, 여기서는 모퉁이다.
            corner = other_feature("lean", "plane", "points = [[\"10 mm\", 0, \"20 mm\"], [0, \"15 mm\", \"20 mm\"], [0, 0, \"8 mm\"]]")
            cut(keys) = build(BLOCK * corner * other_feature("half", "split", "face = \"lean\"\n$(keys)")).volume_mm3
            @test cut("keep = \"outward\"") ≈ 300 rtol = 1e-9
            @test cut("") ≈ 24000 - 300 rtol = 1e-9
            # 좌표의 원점은 첫 점이고, 가로는 둘째 점 쪽이다.
            pin = build(corner * other_feature("pin", "extrude", "face = \"lean\"\ncircle = {center = [\"5 mm\", 0], diameter = \"4 mm\"}\ndistance = \"3 mm\""))
            start = only(face for face in pin.faces if face.name == "pin.start")
            @test collect(start.center_mm) ≈ [10, 0, 20] + 5 * [-10, 15, 0] / hypot(10, 15) atol = 1e-9
        end
    end
end

# 떨어진 윤곽 셋: 구멍이 있는 원, 원, 원
islands(far="30 mm") = """
points = {o = [0, 0], p = ["$(far)", 0], q = [0, "30 mm"]}
circles = [{id = "ring", center = "o", radius = "6 mm"}, {id = "bore", center = "o", radius = "2 mm"}, {id = "post", center = "p", radius = "3 mm"}, {id = "pin", center = "q", radius = "1 mm"}]"""
const ISLANDS_AREA = pi * (6^2 - 2^2 + 3^2 + 1^2)

@testset "한 스케치에 떨어진 윤곽 여러 개의 계획" begin
    code_and_place(text) = caught_error(() -> plan_text(model_text(text)))
    drawn(keys="plane = \"xy\"") = sketch_feature("spots", keys; table=islands())
    @test code_and_place(drawn() * other_feature("posts", "extrude", "profile = \"spots\"\ndistance = \"5 mm\"")) == ("no error", "")
    @test code_and_place(drawn() * other_feature("posts", "extrude", "profile = \"spots\"\ndistance = \"5 mm\"\ntwist = 10")) == ("many_outlines", "feature.posts.twist")
    @test code_and_place(drawn() * sketch_feature("top", "plane = \"xy\"\noffset = \"9 mm\""; table=islands()) *
                         other_feature("bridge", "loft", "profiles = [\"spots\", \"top\"]")) == ("many_outlines", "feature.bridge.profiles")
    @test code_and_place(drawn() * sketch_feature("road", "plane = \"xz\""; table=BENT_ROAD) *
                         other_feature("pipe", "sweep", "profile = \"spots\"\npath = \"road\"")) == ("many_outlines", "feature.pipe.profile")
end

if !isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    @testset "형상 엔진: 한 스케치에 떨어진 윤곽 여러 개" begin
        drawn(keys="plane = \"xy\"") = sketch_feature("spots", keys; table=islands())
        mktempdir() do directory
            build(text) = build_model(write_model(directory, text))
            code(text) = caught_error(() -> build(text))[1]
            names(build) = sort(unique(face.name for face in build.faces))
            plate = other_feature("plate", "extrude", "plane = \"xy\"\ndistance = \"10 mm\"\nrectangle = {corner = [\"-20 mm\", \"-20 mm\"], size = [\"60 mm\", \"60 mm\"]}")
            on_plate(keys) = plate * drawn("face = \"plate.end\"") * other_feature("posts", "extrude", "profile = \"spots\"\n$(keys)")
            alone = build(drawn() * other_feature("posts", "extrude", "profile = \"spots\"\ndistance = \"5 mm\""))
            @test alone.volume_mm3 ≈ ISLANDS_AREA * 5 rtol = 1e-9
            @test names(alone) == ["posts.end", "posts.side.bore", "posts.side.pin", "posts.side.post", "posts.side.ring", "posts.start"]
            @test count(face -> face.name == "posts.end", alone.faces) == 3
            @test build(on_plate("distance = \"5 mm\"")).volume_mm3 ≈ 36000 + ISLANDS_AREA * 5 rtol = 1e-9
            @test build(on_plate("operation = \"cut\"\ndistance = \"5 mm\"")).volume_mm3 ≈ 36000 - ISLANDS_AREA * 5 rtol = 1e-9
            @test build(on_plate("operation = \"cut\"\ndistance = \"through\"")).volume_mm3 ≈ 36000 - ISLANDS_AREA * 10 rtol = 1e-9
            # 윤곽마다 1 mm씩 띄운다. 구멍은 줄어든다.
            @test build(on_plate("distance = \"5 mm\"\nwiden = \"-0.5 mm\"")).volume_mm3 ≈ 36000 + pi * (5.5^2 - 2.5^2 + 2.5^2 + 0.5^2) * 5 rtol = 1e-9
            @test build(on_plate("distance = \"5 mm\"\nwiden = \"1 mm\"")).volume_mm3 ≈ 36000 + pi * (7^2 - 1^2 + 4^2 + 2^2) * 5 rtol = 1e-9
            # 띠는 윤곽마다 바깥 테두리를 따라 하나씩이다. 스케치의 구멍은 보지 않는다.
            hoops = pi * (6^2 - 5.5^2 + 3^2 - 2.5^2 + 1^2 - 0.5^2)
            @test build(on_plate("distance = \"5 mm\"\nband = \"0.5 mm\"")).volume_mm3 ≈ 36000 + hoops * 5 rtol = 1e-9
            # 지붕까지 민다. 지붕이 한 윤곽만 덮으면 어디까지인지 정할 수 없다.
            roof(width) = other_feature("roof", "extrude", "plane = \"xy\"\noffset = \"30 mm\"\ndistance = \"2 mm\"\nrectangle = {corner = [\"-20 mm\", \"-20 mm\"], size = [\"$(width) mm\", \"60 mm\"]}")
            under(width, keys) = plate * roof(width) * drawn("face = \"plate.end\"") * other_feature("posts", "extrude", "profile = \"spots\"\n$(keys)")
            for keys in ("distance = \"next\"", "until = \"roof.start\"")
                @test build(under(60, keys)).volume_mm3 ≈ 36000 + 7200 + ISLANDS_AREA * 20 rtol = 1e-9
            end
            @test code(under(40, "distance = \"next\"")) == "not_reached"
            # 돌리기 (파푸스): 넓이 × 무게중심이 도는 길이
            turned(angle) = build(drawn() * other_feature("rings", "revolve", "profile = \"spots\"\naxis = \"up\"\naxis_at = \"-10 mm\"\nangle = $(angle)"))
            way = pi * ((6^2 - 2^2 + 1^2) * 10 + 3^2 * 40)
            @test turned(360).volume_mm3 ≈ 2pi * way rtol = 1e-6
            @test turned(90).volume_mm3 ≈ pi / 2 * way rtol = 1e-6
            # 겹치거나 닿은 윤곽
            for far in ("8 mm", "9 mm")
                @test code(sketch_feature("spots", "plane = \"xy\""; table=islands(far)) * other_feature("posts", "extrude", "profile = \"spots\"\ndistance = \"5 mm\"")) == "bad_profile"
            end
        end
    end
end
