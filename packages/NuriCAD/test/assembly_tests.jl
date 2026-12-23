# 조립품: 파일 검사, 맞춤 풀이 (엔진 없이), 만든 STEP의 자리와 겹친 부피를 손 계산과 비교한다.
using LinearAlgebra: I
using NuriGeometry: read_step_model

const HERE = PartPose([1.0 0 0; 0 1 0; 0 0 1], [0.0, 0, 0])
face(point, direction) = MateFace(Float64.(point), Float64.(direction))
at_position(pose, point) = pose.turn * point + pose.shift_mm

@testset "조립품 파일" begin
    parts = "[assembly]\nname = \"a\"\n[parameters]\ngap = \"2 mm\"\n[[part]]\nid = \"base\"\nfile = \"base.toml\"\n" *
            "[[part]]\nid = \"cover\"\nfile = \"cover.step\"\nat = [\"gap\", 0, 0]\nturn = [0, 0, 90]\n"
    mate(keys) = parts * "[[mate]]\nid = \"m\"\n" * keys
    good = "type = \"contact\"\nfaces = [\"base/body.end\", \"cover/part.1\"]\n"
    assembly = assembly_from_text(mate(good * "distance = \"gap / 2\"\n"))
    @test [part.is_fixed for part in assembly.parts] == [true, false]
    @test assembly.parts[2].at_mm == (2, 0, 0) && assembly.parts[2].turn_deg == (0, 0, 90)
    @test assembly.mates[1].faces == ("body.end", "part.1") && assembly.mates[1].distance_mm == 1
    problem(text) = caught_error(() -> assembly_from_text(text))
    @test problem(mate(replace(good, "contact" => "glue"))) == ("bad_value", "mate.m.type")
    @test problem(mate(replace(good, "cover/" => "lid/"))) == ("no_part", "mate.m.faces.2")
    @test problem(mate(replace(good, "cover/" => "base/"))) == ("same_part", "mate.m.faces")
    @test problem(mate(replace(good, "base/body.end" => "body.end"))) == ("bad_value", "mate.m.faces.1")
    @test problem(mate(good * "angle = 3\n")) == ("unknown_key", "mate.m.angle")
    @test problem(mate(good * "distance = 3\n")) == ("missing_unit", "mate.m.distance")
    @test problem(mate(replace(good, "contact" => "angle"))) == ("missing_key", "mate.m.angle")
    @test problem(replace(mate(good), "id = \"m\"" => "id = \"cover\"")) == ("duplicate_id", "mate.1.id")
    @test problem(replace(parts, "cover.step" => "cover.stl")) == ("bad_value", "part.cover.file")
end

@testset "맞춤 풀이" begin
    block(id; fixed=false, start=HERE) = MatePart(id, fixed, [0.0, 0, 0], 50.0, start)
    solve(type, first, second; start=HERE, distance=0.0, angle=0.0) =
        solve_mates([block("a"; fixed=true), block("b"; start=start)], [MateEquation("m", type, (1, 2), (first, second), distance, angle)])

    # 맞대기: 옆으로는 움직이지 않는다. 남은 움직임은 미끄러짐 둘과 회전 하나다.
    top, bottom = face([0, 0, 10], [0, 0, 1]), face([5, 5, 0], [0, 0, -1])
    away = PartPose(HERE.turn, [7.0, -3, 40])
    poses, freedoms = solve("contact", top, bottom; start=away, distance=2.0)
    @test poses[2].turn ≈ I && poses[2].shift_mm ≈ [7, -3, 12]
    @test freedoms == [0, 3]
    # 같은 쪽을 보던 면도 뒤집어 맞댄다.
    poses, _ = solve("contact", top, face([5, 5, 20], [0, 0, 1]))
    @test poses[2].turn * [0, 0, 1] ≈ [0, 0, -1]
    @test at_position(poses[2], [5, 5, 20])[3] ≈ 10
    poses, _ = solve("flush", top, face([5, 5, 0], [0, 0, 1]); distance=-4.0)
    @test poses[2].turn ≈ I && poses[2].shift_mm ≈ [0, 0, 6]

    # 축 맞추기: 축을 따라 미끄러지고 돌 수 있다.
    poses, freedoms = solve("coaxial", face([30, 20, 0], [0, 0, 1]), face([0, 0, 0], [1, 0, 0]))
    @test abs((poses[2].turn * [1, 0, 0])[3]) ≈ 1
    @test at_position(poses[2], [0, 0, 0])[1:2] ≈ [30, 20]
    @test freedoms == [0, 2]

    for angle in (0, 1, 60, 90, 179, 180)
        poses, freedoms = solve("angle", top, face([0, 0, 0], [0.6, 0, 0.8]); angle=angle)
        turned = poses[2].turn * [0.6, 0, 0.8]
        @test turned[3] ≈ cosd(angle) atol = 1e-12
        @test freedoms[2] == (angle in (0, 180) ? 4 : 5)
    end
end

@testset "여러 맞춤" begin
    # 볼트 구멍 두 개와 맞대기는 자리를 다 정한다. 남는 조건이 있어도 서로 맞으면 풀린다.
    holes = [face([10, 10, 0], [0, 0, 1]), face([90, 30, 0], [0, 0, 1])]
    top, bottom = face([0, 0, 8], [0, 0, 1]), face([50, 20, 0], [0, 0, -1])
    turned = NuriCAD.start_pose((-30, 200, 70), (20, 100, -140))
    parts = [MatePart("lower", true, [50.0, 20, 4], 54.0, HERE), MatePart("upper", false, [50.0, 20, 4], 54.0, turned)]
    equation(id, type, first, second; distance=0.0) = MateEquation(id, type, (1, 2), (first, second), distance, 0.0)
    mates = [equation("left", "coaxial", holes[1], holes[1]), equation("right", "coaxial", holes[2], holes[2]), equation("faces", "contact", top, bottom)]
    for order in ([1, 2, 3], [3, 1, 2], [2, 3, 1])
        poses, freedoms = solve_mates(parts, mates[order])
        @test maximum(abs, at_position(poses[2], [10, 10, 0]) - [10, 10, 8]) < 1e-9
        @test maximum(abs, at_position(poses[2], [90, 30, 5]) - [90, 30, 13]) < 1e-9
        @test freedoms == [0, 0]
    end
    # 간격이 0.1 mm 다른 구멍은 맞출 수 없다. 어느 맞춤과 어긋나는지 알린다.
    wrong = equation("right", "coaxial", face([90.1, 30, 0], [0, 0, 1]), holes[2])
    try
        solve_mates(parts, [mates[1], mates[3], wrong])
        @test false
    catch error
        @test error isa ModelError && error.code == "mate_conflict" && error.where == "mate.right"
        @test occursin("left", error.message) && !occursin("faces", error.message)
    end
    @test caught_error(() -> solve_mates([parts[1], MatePart("upper", true, zeros(3), 54.0, HERE)], mates[3:3]))[1] == "mate_conflict"
    # 부품 셋을 차례로 쌓는다. 맞춤이 없는 부품은 움직이지 않는다.
    stack = [parts[1]; [MatePart("p$(number)", false, [50.0, 20, 4], 54.0, HERE) for number in 1:3]]
    poses, freedoms = solve_mates(stack, [MateEquation("a", "contact", (1, 2), (top, bottom), 0.0, 0.0), MateEquation("b", "contact", (2, 3), (top, bottom), 0.0, 0.0)])
    @test [round(pose.shift_mm[3]; digits=9) for pose in poses] == [0, 8, 16, 0]
    @test freedoms == [0, 3, 3, 6]
end

if isempty(get(ENV, "NURI_CAD_PYTHON", ""))
    println("assembly engine tests not run: NURI_CAD_PYTHON is not set (docs/cad.md)")
else
    @testset "조립품 만들기" begin
        mktempdir() do directory
            path(name) = joinpath(directory, name)
            find_file(name, where) = NuriCAD.find_part_file(path(name), where)
            build(; options...) = build_assembly(path("stack.toml"); find_file=find_file, options...)
            block(height) = model_text(replace(BLOCK, "20 mm" => height))
            write(path("block.toml"), block("20 mm"))
            pin = model_text("[[feature]]\nid = \"body\"\ntype = \"extrude\"\nplane = \"xy\"\ncircle = { center = [0, 0], diameter = \"10 mm\" }\ndistance = \"30 mm\"\n")
            write(path("pin.toml"), pin)
            cp(build_model(path("pin.toml")).step_path, path("pin_copy.step"))
            text = "[assembly]\nname = \"stack\"\n[[part]]\nid = \"base\"\nfile = \"block.toml\"\nat = [\"5 mm\", 0, 0]\nturn = [90, 0, 30]\n" *
                   "[[part]]\nid = \"top\"\nfile = \"block.toml\"\n[[part]]\nid = \"pin\"\nfile = \"pin_copy.step\"\nat = [\"37 mm\", \"-16 mm\", \"4 mm\"]\n" *
                   "[[mate]]\nid = \"m1\"\ntype = \"contact\"\nfaces = [\"base/body.end\", \"top/body.start\"]\n" *
                   "[[mate]]\nid = \"m2\"\ntype = \"flush\"\nfaces = [\"base/body.side.left\", \"top/body.side.left\"]\n" *
                   "[[mate]]\nid = \"m3\"\ntype = \"flush\"\nfaces = [\"base/body.side.bottom\", \"top/body.side.bottom\"]\ndistance = \"-4 mm\"\n" *
                   "[[mate]]\nid = \"m4\"\ntype = \"contact\"\nfaces = [\"top/body.end\", \"pin/part.2\"]\ndistance = \"-6 mm\"\n"
            write(path("stack.toml"), text)
            made = build()
            # x축으로 90도, z축으로 30도: (x, y, z) ↦ (x cos 30 + z sin 30 + 5, x sin 30 − z cos 30, y)
            place(x, y, z) = [x * cosd(30) + z * sind(30) + 5, x * sind(30) - z * cosd(30), y]
            center(name) = collect(only(face.center_mm for face in made.faces if face.name == name))
            @test maximum(abs, center("base/body.end") - place(20, 15, 20)) < 1e-6
            @test maximum(abs, center("top/body.end") - place(20, 19, 40)) < 1e-6
            @test [part.freedom for part in made.plan.parts] == [0, 0, 3]
            @test made.volume_mm3 ≈ 2 * 40 * 30 * 20 + pi * 25 * 30 rtol = 1e-9
            # 핀이 윗 블록 속으로 6 mm 들어갔다.
            overlap = only(made.overlaps)
            @test overlap.parts == ("top", "pin")
            @test overlap.volume_mm3 ≈ pi * 25 * 6 rtol = 1e-6
            @test build(find_overlaps=false).overlaps === nothing
            @test [solid.solid.name for solid in read_step_model(made.step_path).solids] == ["base", "top", "pin"]

            # 부품의 치수를 바꾸면 STEP을 다시 만들고, 자리도 바뀐다.
            sleep(0.05)
            write(path("block.toml"), block("25 mm"))
            made = build(find_overlaps=false)
            @test maximum(abs, center("top/body.end") - place(20, 19, 50)) < 1e-6
            # 꺼 둔 가져오기의 STEP은 없어도 된다.
            unused = "[[feature]]\nid = \"old\"\ntype = \"import\"\nstep = \"gone.step\"\noff = true\n[[feature]]"
            write(path("block.toml"), replace(block("25 mm"), "[[feature]]" => unused; count=1))
            @test build(find_overlaps=false).volume_mm3 ≈ made.volume_mm3 rtol = 1e-12

            problem(before, after) = (write(path("stack.toml"), replace(text, before => after)); caught_error(build))
            @test problem("top/body.end", "top/body.lid") == ("no_face", "mate.m4.faces.1")
            @test problem("top/body.end", "pin/part.1")[1] == "same_part"
            @test problem("id = \"m2\"\ntype = \"flush\"", "id = \"m2\"\ntype = \"coaxial\"") == ("not_round", "mate.m2.faces.1")
            @test problem("pin_copy.step", "none.step") == ("no_file", "part.pin.file")
            cp(made.step_path, path("two.step"); force=true)
            @test problem("pin_copy.step", "two.step") == ("not_one_solid", "part.pin.file")
            write(path("block.toml"), replace(block("25 mm"), "distance" => "distanse"))
            @test problem("", "") == ("unknown_key", "part.base.file")
        end
    end
end
