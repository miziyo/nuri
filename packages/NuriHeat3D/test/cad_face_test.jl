# CAD 면 번호로 주는 열전도 경계 조건 시험 (작업 111): 면마다 넓이, 영역으로 준 해와 비교, 케이스 파일 오류.

# 면마다 조건 하나를 주고, 경계 적분점이 면마다 모은 넓이를 돌려준다.
function selected_face_areas(shape, catalog, root_size_m, level)
    conditions = [ConvectionBC(RegionSelector(FaceRegion(catalog, face.number); tolerance_cells=0.0), 1.0, 300.0)
                  for face in catalog.faces]
    problem = HeatProblem3D(shape; conductivity_W_mK=1.0, boundary_conditions=conditions)
    tree = heat_octree(shape; root_size_m=root_size_m, interior_level=0, surface_level=level, max_level=level)
    space = Q1Space(problem, tree)
    areas = zeros(length(catalog.faces))
    unselected_m2 = 0.0
    for (quadrature, numbers) in zip(space.quadratures, NuriHeat3D.surface_condition_numbers(problem, space))
        for (weight, number) in zip(quadrature.surface_weights, numbers)
            if number == 0
                unselected_m2 += weight
            else
                areas[number] += weight
            end
        end
    end
    return areas, unselected_m2
end

@testset "CAD 면 번호 경계 조건" begin
    root = joinpath(@__DIR__, "..", "..", "..")
    plate_path = joinpath(root, "examples", "step", "plate_hole.step")

    @testset "면마다 모은 넓이" begin
        plate = read_step(plate_path)
        catalog = boundary_faces(plate)
        areas, unselected_m2 = selected_face_areas(plate, catalog, 0.0125, 2)
        @test unselected_m2 == 0
        for face in catalog.faces
            @test areas[face.number] ≈ face.area_m2 rtol=(face.kind == "plane" ? 2e-3 : 1e-2)
        end
        # 모서리를 둥글린 상자: 접하는 면끼리도 넓이가 맞게 나뉜다.
        rounded = read_step(joinpath(STEP_TEST_DATA, "fillet_box.step"))
        catalog = boundary_faces(rounded)
        areas, unselected_m2 = selected_face_areas(rounded, catalog, 0.008, 2)
        @test unselected_m2 == 0
        @test sum(areas) ≈ sum(face.area_m2 for face in catalog.faces) rtol=1e-2
        for face in catalog.faces
            if face.kind == "plane"
                @test areas[face.number] ≈ face.area_m2 rtol=2e-2
            end
        end
        # 가장 작은 면 (모서리 여덟 곳의 구 조각)도 모두 잡힌다.
        spheres = [face for face in catalog.faces if face.kind == "sphere"]
        @test length(spheres) == 8
        @test sum(areas[face.number] for face in spheres) ≈ sum(face.area_m2 for face in spheres) rtol=0.05
    end

    case(conditions) = Dict{String, Any}(
        "geometry" => Dict{String, Any}("step" => plate_path),
        "material" => Dict{String, Any}("conductivity" => 200.0),
        "boundary" => Any[merge(Dict{String, Any}(first(condition)), last(condition)) for condition in conditions],
        "mesh" => Dict{String, Any}("root_cells" => 8, "surface_level" => 2, "interior_level" => 1, "max_level" => 3),
        "defeaturing" => Dict{String, Any}("mode" => "off"),
        "probe" => Any[Dict{String, Any}("name" => "A", "point" => [0.03, 0.0, 0.0]),
                       Dict{String, Any}("name" => "D", "point" => [-0.02, -0.02, -0.004])])
    hot = Dict("kind" => "temperature", "temperature" => 400.0)
    cool = Dict("kind" => "convection", "h" => 200.0, "ambient" => 300.0)

    @testset "같은 자리를 영역으로 준 해와 1e-6 K 안에서 같다" begin
        by_number = NuriHeat3D.run_heat3d_case(case([hot => Dict{String, Any}("faces" => [7]),
                                                     cool => Dict{String, Any}("faces" => [3, 5])]))
        # 구멍 벽만 고르도록 원기둥 길이를 판 두께보다 아주 조금 짧게 한다 (길면 윗면의 0.1 mm 고리도 고른다).
        slab(z) = Dict{String, Any}("region" => Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, z], "size" => [1.0, 1.0, 1e-9]))
        wall = Dict{String, Any}("region" => Dict{String, Any}("type" => "cylinder", "center" => [-0.02, 0.005, 0.0],
            "axis" => [0.0, 0.0, 1.0], "radius" => 0.0081, "length" => 0.01 * (1 - 1e-6)))
        by_region = NuriHeat3D.run_heat3d_case(case([hot => wall, cool => slab(0.005), cool => slab(-0.005)]))
        difference_K = by_number.probe_values_K .- by_region.probe_values_K
        @test maximum(abs, difference_K) < 1e-6
        report = NuriHeat3D.heat3d_summary(by_number)
        @test occursin("boundary.1.faces = [7]", report)
        @test occursin("cylinder hole 1개", report)
    end

    @testset "잘못된 faces는 오류" begin
        build(conditions) = NuriHeat3D.heat3d_problem_from_case(case(conditions))
        @test_throws ArgumentError build([hot => Dict{String, Any}("faces" => [8])])
        @test_throws ArgumentError build([hot => Dict{String, Any}("faces" => ["inlet"])])
        both = Dict{String, Any}("faces" => [7], "region" => Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.0], "radius" => 1.0))
        @test_throws ArgumentError build([hot => both])
        box = case([hot => Dict{String, Any}("faces" => [1])])
        box["geometry"] = Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [1.0, 1.0, 1.0])
        @test_throws ArgumentError NuriHeat3D.heat3d_problem_from_case(box)
    end
end
