# 관의 속 공간 뽑기 (inner_space): 부피를 식으로 낸 값과 비교하고, 막을 수 없는 형상에서 까닭을 말하는지 본다. OpenCASCADE가 있을 때만 돈다.

@testset "속 공간 뽑기" begin
    mktempdir() do directory
        engine = OpenCascade()
        feature(id, type, keys="") = "[[feature]]\nid = \"$(id)\"\ntype = \"$(type)\"\n$(keys)\n"
        circle(diameter, x=0, y=0) = "circle = {center = [\"$(x) mm\", \"$(y) mm\"], diameter = \"$(diameter) mm\"}"
        build(features) = build_model(write_model(directory, features); engine=engine, find_file=(path, where) -> path)
        space(openings...) = feature("space", "inner_space", isempty(openings) ? "" : "openings = $(repr(collect(String, openings)))")
        names(result) = Set(face.name for face in result.faces)

        # 바깥지름 30, 안지름 20, 길이 100인 관
        tube = feature("tube", "extrude", "plane = \"xy\"\n$(circle(30))\ndistance = \"100 mm\"")
        bore = feature("bore", "hole", "face = \"tube.end\"\nat = [[0, 0]]\ndiameter = \"20 mm\"")
        straight = pi * 10^2 * 100
        for openings in ((), ("tube.start", "tube.end"))
            found = build(tube * bore * space(openings...))
            @test found.volume_mm3 ≈ straight rtol = 1e-9
            @test names(found) == Set(["bore.1.wall", "space.open.1", "space.open.2"])
        end

        # 양 끝에 원판과 볼트 구멍 네 개, 들어가는 곳에 턱이 있다. 볼트 구멍과 턱의 안쪽이 아니라 통로 전체를 고른다.
        plates = feature("low", "extrude", "plane = \"xy\"\n$(circle(70))\ndistance = \"8 mm\"") *
                 feature("high", "extrude", "plane = \"xy\"\noffset = \"92 mm\"\n$(circle(70))\ndistance = \"8 mm\"")
        stepped = feature("bore", "hole", "face = \"high.end\"\nat = [[0, 0]]\ndiameter = \"20 mm\"\ncounterbore = \"24 mm\"\ncounterbore_depth = \"5 mm\"")
        bolts = feature("bolt", "extrude", "operation = \"cut\"\nplane = \"xy\"\n$(circle(8, 25))\ndistance = \"through\"") *
                feature("bolts", "pattern", "features = [\"bolt\"]\ncount = 4\naxis = \"z\"")
        flanged = build(tube * plates * stepped * bolts * space())
        @test flanged.volume_mm3 ≈ pi * 10^2 * 95 + pi * 12^2 * 5 rtol = 1e-9
        @test length(flanged.faces) == 5

        # 90도로 굽은 관 (굽은 반지름 50): 파푸스의 정리
        bend(id, diameter, more="") = feature(id, "revolve", "$(more)plane = \"xy\"\n$(circle(diameter, 50))\naxis = \"y\"\nangle = 90")
        elbow = build(bend("outer", 30) * bend("inner", 20, "operation = \"cut\"\n") * space())
        @test elbow.volume_mm3 ≈ pi * 10^2 * (pi / 2 * 50) rtol = 1e-8

        # T자 관: 겹치는 곳은 지름이 같은 두 원기둥이 만나는 입체의 절반 (8 r³ / 3)이다.
        main(id, diameter, more="") = feature(id, "extrude", "$(more)plane = \"yz\"\n$(circle(diameter))\ndistance = \"100 mm\"\ndirection = \"both\"")
        branch(id, diameter, more="") = feature(id, "extrude", "$(more)plane = \"xy\"\n$(circle(diameter))\ndistance = \"50 mm\"")
        cut = "operation = \"cut\"\n"
        walls = main("main", 30) * branch("branch", 30) * main("main_bore", 20, cut) * branch("branch_bore", 20, cut)
        tee = build(walls * space())
        @test tee.volume_mm3 ≈ pi * 10^2 * 150 - 8 * 10^3 / 3 rtol = 1e-7
        @test issubset(["space.open.1", "space.open.2", "space.open.3"], names(tee))
        # 끝을 하나 빠뜨리면 닫히지 않는다.
        @test caught_error(() -> build(walls * space("main.start", "main.end"))) == ("space_open", "feature.space.openings")

        # 끝의 고리가 두 면으로 나뉜 관
        half = feature("half", "extrude", "plane = \"xy\"\ndistance = \"100 mm\"\nlines = [{id = \"right\", to = [\"15 mm\", 0]}, " *
                       "{id = \"outer\", to = [\"-15 mm\", 0], through = [0, \"15 mm\"]}, {id = \"left\", to = [\"-10 mm\", 0]}, " *
                       "{id = \"inner\", to = [\"10 mm\", 0], through = [0, \"10 mm\"]}]")
        halves = half * feature("copy", "mirror", "plane = \"xz\"")
        @test build(halves * space()).volume_mm3 ≈ straight rtol = 1e-9
        @test build(halves * space("half.start", "half.end")).volume_mm3 ≈ straight rtol = 1e-9

        # 막을 구멍이 없는 형상: 기둥이 솟은 판, 막힌 구멍, 끝 면이 아닌 벽
        block = feature("block", "extrude", "plane = \"xy\"\nrectangle = {corner = [0, 0], size = [\"50 mm\", \"50 mm\"]}\ndistance = \"10 mm\"")
        boss = feature("boss", "extrude", "face = \"block.end\"\n$(circle(10, 25, 25))\ndistance = \"10 mm\"")
        blind = feature("blind", "hole", "face = \"block.end\"\nat = [[\"10 mm\", \"10 mm\"]]\ndiameter = \"5 mm\"\ndepth = \"5 mm\"")
        @test caught_error(() -> build(block * boss * space())) == ("no_opening", "feature.space.openings")
        @test caught_error(() -> build(block * boss * blind * space())) == ("space_open", "feature.space.openings")
        @test caught_error(() -> build(tube * bore * space("bore.1.wall"))) == ("no_opening", "feature.space.openings")
        @test caught_error(() -> build(tube * bore * space("tube.end", "tube.end"))) == ("bad_value", "feature.space.openings")
    end
end
