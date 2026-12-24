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
end
