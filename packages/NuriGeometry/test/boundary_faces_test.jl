# 면 번호 매기기 시험 (작업 111): 번호, 종류, 넓이, 법선, 이름, 오류, 면 영역.
@testset "면 번호와 면 영역" begin
    data(name) = joinpath(@__DIR__, "data", name)
    plate = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step"))
    catalog = boundary_faces(plate)

    @testset "구멍 뚫린 판의 면 7개" begin
        @test [face.number for face in catalog.faces] == 1:7
        hole = only(face for face in catalog.faces if face.kind == "cylinder")
        @test hole.is_hole
        @test hole.radius_m ≈ 0.008 rtol=1e-12
        @test abs(hole.direction[3]) ≈ 1 atol=1e-12
        @test hole.area_m2 ≈ 2pi * 0.008 * 0.01 rtol=1e-3
        top = only(face for face in catalog.faces if face.kind == "plane" && face.direction[3] > 0.5)
        @test top.center[3] ≈ 0.005 atol=1e-12
        @test top.area_m2 ≈ 0.1 * 0.06 - pi * 0.008^2 rtol=1e-4
        # 닫힌 표면이므로 평면의 넓이 벡터 합은 0이다 (구멍은 대칭).
        total = [sum(face.area_m2 * face.direction[axis] for face in catalog.faces if face.kind == "plane") for axis in 1:3]
        @test maximum(abs, total) < 1e-15
        text = face_table(catalog)
        @test occursin("cylinder hole", text)
        @test occursin("R 8", text)
        @test faces_text(catalog, [7]) == "cylinder hole 1개, 넓이 합 $(round(1e6 * hole.area_m2; sigdigits=5)) mm²"
    end

    @testset "여러 입체, 옮긴 입체, 뺀 입체" begin
        assembly = boundary_faces(read_step(data("assembly.step")))
        @test length(assembly.faces) == 12
        @test length(unique(face.solid for face in assembly.faces)) == 2
        moved = boundary_faces(Translated(plate, (1.0, 2.0, 3.0)))
        for (face, shifted) in zip(catalog.faces, moved.faces)
            @test all(isapprox.(shifted.center, face.center .+ (1.0, 2.0, 3.0); atol=1e-12))
            @test shifted.area_m2 ≈ face.area_m2 rtol=1e-10
        end
        # 큰 상자에서 STEP 판을 빼면 판 면의 법선이 뒤집히고, 상자는 번호 없는 도형이 된다.
        removed = boundary_faces(ShapeDifference(Box((0.0, 0.0, 0.0), (0.2, 0.2, 0.2)), plate))
        @test length(removed.faces) == 7
        @test length(removed.other_shapes) == 1
        @test all(isapprox.(removed.faces[1].direction, .-catalog.faces[1].direction; atol=1e-12))
        @test removed.faces[7].is_hole == !catalog.faces[7].is_hole
    end

    @testset "STL은 꺾인 곳에서 면을 나눈다" begin
        faces = boundary_faces(box_triangle_mesh((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))).faces
        @test length(faces) == 6
        @test all(face -> face.kind == "plane", faces)
        @test sort([face.area_m2 for face in faces]) ≈ [2.0, 2.0, 3.0, 3.0, 6.0, 6.0]
    end

    @testset "번호와 이름 고르기" begin
        @test face_numbers(catalog, [3, 5, 3]) == [3, 5]
        @test face_numbers(catalog, 7) == [7]
        @test_throws ArgumentError face_numbers(catalog, [8])
        @test_throws ArgumentError face_numbers(catalog, [0])
        @test_throws ArgumentError face_numbers(catalog, [])
        @test_throws ArgumentError face_numbers(catalog, ["inlet"])
        @test_throws ArgumentError face_numbers(catalog, [""])
        @test_throws ArgumentError face_numbers(catalog, [1.5])
        @test_throws ArgumentError face_numbers(catalog, [true])
        @test_throws ArgumentError boundary_faces(Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)))
        # 파일에 적힌 면 이름을 읽는다.
        text = read(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step"), String)
        named = joinpath(mktempdir(), "named.step")
        write(named, replace(text, "ADVANCED_FACE(''" => "ADVANCED_FACE('inlet'"; count=2))
        named_catalog = boundary_faces(read_step(named))
        @test face_numbers(named_catalog, "inlet") == [1, 2]
        @test face_numbers(named_catalog, ["inlet", 7]) == [1, 2, 7]
    end

    @testset "면 영역의 부호" begin
        region = FaceRegion(catalog, [7])
        @test signed_distance(region, (-0.012, 0.005, 0.0)) < 0
        # 윗면 위에서 구멍 가장자리까지 1 mm: 부호 거리 +1 mm
        @test signed_distance(region, (-0.011, 0.005, 0.005)) ≈ 0.001 atol=2e-5
        # 구멍 벽에서 윗면까지 2 mm: −2 mm
        @test signed_distance(region, (-0.012, 0.005, 0.003)) ≈ -0.002 atol=2e-5
        near = NuriGeometry.FaceNeighborhood(region)
        @test signed_distance(near, (-0.002, 0.005, 0.0)) ≈ 0.01 atol=2e-5
        # 번호 없는 도형의 표면은 나머지 면이다.
        cut = ShapeDifference(plate, Box((0.05, 0.0, 0.0), (0.02, 1.0, 1.0)))
        top = only(face.number for face in catalog.faces if face.kind == "plane" && face.direction[3] > 0.5)
        @test signed_distance(FaceRegion(boundary_faces(cut), [top]), (0.04, 0.0, 0.001)) > 0
    end

    @testset "명령 nuri.jl faces" begin
        root = normpath(joinpath(@__DIR__, "..", "..", ".."))
        command(path) = `$(Base.julia_cmd()) --startup-file=no --project=$root $(joinpath(root, "bin", "nuri.jl")) faces $path`
        listed = read(command(joinpath(root, "examples", "step", "plate_hole.step")), String)
        @test occursin("Faces: 7", listed)
        @test occursin("cylinder hole", listed)
        # 케이스 파일을 주면 [geometry]의 형상을 읽는다 (경로는 실행하는 폴더 기준).
        case_path = joinpath(root, "examples", "heat3d", "plate_hole_step.toml")
        @test read(setenv(command(case_path); dir=root), String) == listed
        @test !success(pipeline(command("part.obj"); stdout=devnull, stderr=devnull))
    end
end
