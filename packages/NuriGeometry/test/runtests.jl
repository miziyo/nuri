# 부호 거리 도형, CSG, STL, 표본 거리, 특징 찾기와 보호 규칙을 검증한다.

using Test
using NuriGeometry
using NuriCore

@testset "NuriGeometry" begin
    @testset "기본 도형의 정확한 거리" begin
        sphere = Sphere((0.1, 0.0, 0.0), 0.5)
        @test signed_distance(sphere, (0.1, 0.0, 0.0)) ≈ -0.5 atol=1e-15
        @test signed_distance(sphere, (1.1, 0.0, 0.0)) ≈ 0.5 atol=1e-15
        box = Box((0.0, 0.0, 0.0), (2.0, 1.0, 0.5))
        @test signed_distance(box, (0.0, 0.0, 0.0)) ≈ -0.25 atol=1e-15
        @test signed_distance(box, (2.0, 0.0, 0.0)) ≈ 1.0 atol=1e-15
        # 모서리 밖: (1, 0.5, 0.25)에서 (1, 1, 1) 방향으로 0.1씩 → 거리 0.1√3
        @test signed_distance(box, (1.1, 0.6, 0.35)) ≈ 0.1 * sqrt(3.0) atol=1e-14
        cylinder = Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 2.0), 0.2, 1.0)
        @test signed_distance(cylinder, (0.0, 0.0, 0.0)) ≈ -0.2 atol=1e-15
        @test signed_distance(cylinder, (0.5, 0.0, 0.0)) ≈ 0.3 atol=1e-15
        @test signed_distance(cylinder, (0.0, 0.0, 0.7)) ≈ 0.2 atol=1e-15
        tilted = Cylinder((0.0, 0.0, 0.0), (1.0, 1.0, 0.0), 0.1, 2.0)
        @test signed_distance(tilted, (0.5, 0.5, 0.0)) ≈ -0.1 atol=1e-14
        box_of_tilted = bounding_box(tilted)
        @test box_of_tilted.hi[3] ≈ 0.1 atol=1e-14
        moved = Translated(sphere, (1.0, 0.0, 0.0))
        @test signed_distance(moved, (1.1, 0.0, 0.0)) ≈ -0.5 atol=1e-15
        @test_throws ArgumentError Sphere((0, 0, 0), 0.0)
        @test_throws ArgumentError Box((0, 0, 0), (1.0, -1.0, 1.0))
        @test_throws ArgumentError Cylinder((0, 0, 0), (0, 0, 0), 0.1, 1.0)
        @test_throws ArgumentError point3((1.0, 2.0))
        @test_throws ArgumentError BoundingBox((1, 0, 0), (0, 1, 1))
    end

    @testset "CSG 부호" begin
        plate = Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2))
        hole = Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, 1.0)
        plate_with_hole = ShapeDifference(plate, hole)
        @test signed_distance(plate_with_hole, (0.0, 0.0, 0.0)) > 0
        @test signed_distance(plate_with_hole, (0.3, 0.0, 0.0)) < 0
        both = ShapeUnion(plate, Sphere((0.0, 0.0, 0.5), 0.2))
        @test signed_distance(both, (0.0, 0.0, 0.5)) ≈ -0.2 atol=1e-15
        common = ShapeIntersection(plate, Sphere((0.5, 0.0, 0.0), 0.2))
        @test signed_distance(common, (0.45, 0.0, 0.0)) < 0
        @test signed_distance(common, (0.65, 0.0, 0.0)) > 0
    end

    @testset "표면 조각 수와 조각 곡률" begin
        plate = Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2))
        hole = Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, 1.0)
        part = ShapeDifference(plate, hole)
        # 판 윗면 가운데: 조각 1, 평면 곡률 0
        @test surface_patch_count(part, (0.3, 0.3, 0.1), 0.01) == 1
        @test patch_curvature(part, (0.3, 0.3, 0.1), 0.01) == 0.0
        # 구멍 벽 가운데: 조각 1, 곡률 1/R = 10
        @test surface_patch_count(part, (0.1, 0.0, 0.0), 0.01) == 1
        @test patch_curvature(part, (0.1, 0.0, 0.0), 0.01) ≈ 10.0
        # 구멍 테두리 (벽과 윗면이 만남): 조각 2
        @test surface_patch_count(part, (0.1, 0.0, 0.1), 0.01) == 2
        # 상자 꼭짓점: 조각 3, 구멍 안 (판 밖 축 위)은 조각 0
        @test surface_patch_count(plate, (0.5, 0.5, 0.1), 0.01) == 3
        @test surface_patch_count(part, (0.0, 0.0, 0.0), 0.01) == 0
        @test patch_curvature(Sphere((0, 0, 0), 0.5), (0.5, 0.0, 0.0), 0.01) ≈ 4.0
        @test patch_curvature(box_triangle_mesh((0, 0, 0), (1, 1, 1)), (0.5, 0.0, 0.0), 0.01) === nothing
    end

    @testset "삼각형 표면의 안팎: 법선과 감김수" begin
        joined(first, second) = TriangleMesh(vcat(first.vertices, second.vertices),
                                             vcat(first.triangles, [triangle .+ length(first.vertices) for triangle in second.triangles]))
        flipped(mesh) = TriangleMesh(mesh.vertices, [(a, c, b) for (a, b, c) in mesh.triangles])
        outer = box_triangle_mesh((0, 0, 0), (1, 1, 1))
        hollow = joined(outer, flipped(box_triangle_mesh((0, 0, 0), (0.4, 0.4, 0.4))))
        overlapping = joined(outer, box_triangle_mesh((0.5, 0.1, 0.0), (0.6, 0.6, 0.6)))
        # 어느 삼각형의 가운데도 겹친 곳에 있지 않은 껍데기 두 개, 면이 닿은 껍데기 두 개, 떨어진 껍데기 두 개
        corner_overlap = joined(outer, box_triangle_mesh((0.9, 0.9, 0.9), (1, 1, 1)))
        touching = joined(outer, box_triangle_mesh((1.0, 0.0, 0.0), (1, 1, 1)))
        separate = joined(outer, box_triangle_mesh((1.3, 0.2, 0.0), (1, 1, 1)))
        # 꼭짓점 번호 하나를 함께 쓰는 껍데기 두 개: 둘 다 바깥을 보는 것과 하나가 뒤집힌 것
        function sharing_corner(first, second)
            mesh = joined(first, second)
            pair = findall(vertex -> all(isapprox.(vertex, 0.5; atol=1e-12)), mesh.vertices)
            return TriangleMesh(mesh.vertices, [map(vertex -> vertex == pair[2] ? pair[1] : vertex, triangle) for triangle in mesh.triangles])
        end
        diagonal = box_triangle_mesh((1, 1, 1), (1, 1, 1))
        # 오목한 모서리와 꼭짓점이 있는 ㄱ자 기둥
        corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.3), (0.3, 0.3), (0.3, 1.0), (0.0, 1.0)]
        caps = [(1, 2, 3), (1, 3, 4), (1, 4, 5), (1, 5, 6)]
        prism = TriangleMesh([(x, y, z) for z in (0.0, 0.5) for (x, y) in corners],
                             vcat([(a, c, b) for (a, b, c) in caps], [triangle .+ 6 for triangle in caps],
                                  [triangle for k in 1:6 for next in mod1(k + 1, 6) for triangle in ((k, next, next + 6), (k, next + 6, k + 6))]))
        @test outer.normals !== nothing
        @test hollow.normals !== nothing
        @test prism.normals !== nothing
        # 겹친 껍데기, 열린 표면, 뒤집힌 표면은 법선으로 정하지 않는다.
        @test overlapping.normals === nothing
        @test corner_overlap.normals === nothing
        @test touching.normals === nothing
        @test separate.normals !== nothing
        @test sharing_corner(outer, diagonal).normals === nothing
        @test sharing_corner(outer, flipped(diagonal)).normals === nothing
        @test flipped(outer).normals === nothing
        @test TriangleMesh(outer.vertices, outer.triangles[1:11]).normals === nothing
        for mesh in (outer, hollow, prism, overlapping, corner_overlap, touching, separate)
            points = [(x, y, z) for x in -0.93:0.17:1.3 for y in -0.91:0.17:1.3 for z in -0.83:0.17:0.9]
            @test all(point -> (signed_distance(mesh, point) < 0) == (winding_number(mesh, point) > 0.5), points)
        end
        solid = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "bracket.step"))
        @test solid.mesh.normals !== nothing
        box = bounding_box(solid)
        points = [box.lo .+ (box.hi .- box.lo) .* (x, y, z) for x in -0.1:0.083:1.1 for y in -0.1:0.083:1.1 for z in -0.1:0.083:1.1]
        @test all(point -> (signed_distance(solid, point) < 0) == (winding_number(solid.mesh, point) > 0.5), points)
    end

    @testset "STL 읽기와 거리" begin
        mesh = box_triangle_mesh((0.1, 0.2, 0.3), (1.0, 0.6, 0.4))
        exact = Box((0.1, 0.2, 0.3), (1.0, 0.6, 0.4))
        # 감김수: 안 1, 밖 0
        @test winding_number(mesh, (0.1, 0.2, 0.3)) ≈ 1.0 atol=1e-12
        @test winding_number(mesh, (2.0, 0.2, 0.3)) ≈ 0.0 atol=1e-12
        mktempdir() do directory
            path = joinpath(directory, "box.stl")
            write_stl(path, mesh)
            loaded = read_stl(path)
            @test length(loaded.vertices) == 8
            @test length(loaded.triangles) == 12
            # 기준: 정확한 Box 거리. 허용 오차 1e-12 (ASCII 왕복의 반올림 수준)
            for point in ((0.1, 0.2, 0.3), (0.5, 0.4, 0.4), (1.0, 0.9, -0.2), (-0.7, 0.2, 0.3), (0.55, 0.45, 0.45))
                @test signed_distance(loaded, point) ≈ signed_distance(exact, point) atol=1e-12
            end
            scaled = read_stl(path; scale=1e-3)
            @test bounding_box(scaled).hi[1] ≈ 0.6e-3 atol=1e-15
            # 이진 STL: 머리 80바이트, 삼각형 수, 삼각형마다 50바이트
            binary_path = joinpath(directory, "box_binary.stl")
            open(binary_path, "w") do io
                write(io, zeros(UInt8, 80))
                write(io, UInt32(length(mesh.triangles)))
                for triangle in mesh.triangles
                    write(io, zeros(Float32, 3))
                    for vertex_index in triangle
                        write(io, Float32.(collect(mesh.vertices[vertex_index])))
                    end
                    write(io, UInt16(0))
                end
            end
            binary = read_stl(binary_path)
            @test length(binary.triangles) == 12
            # Float32 좌표이므로 허용 오차 1e-6
            @test signed_distance(binary, (0.5, 0.4, 0.4)) ≈ signed_distance(exact, (0.5, 0.4, 0.4)) atol=1e-6
            empty_path = joinpath(directory, "empty.stl")
            write(empty_path, "solid empty\nendsolid empty\n")
            @test_throws ArgumentError read_stl(empty_path)
        end
    end

    @testset "거리 변환과 표본 도형" begin
        mask = falses(9, 9, 9)
        mask[5, 5, 5] = true
        distances = distance_to_set(mask, 0.5)
        # 기준: 격자 거리 h √(Δi² + Δj² + Δk²)
        @test distances[5, 5, 5] == 0.0
        @test distances[1, 5, 5] ≈ 2.0 atol=1e-14
        @test distances[1, 1, 1] ≈ 0.5 * sqrt(48.0) atol=1e-14
        @test all(isinf, distance_to_set(falses(3, 3, 3), 1.0))
        sphere = Sphere((0.0, 0.0, 0.0), 0.3)
        grid = SampleGrid(BoundingBox((-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)), 0.02)
        sampled = shape_from_mask(grid, sample_signed_distance(sphere, grid) .<= 0)
        # 경계 위치 오차는 격자 간격 수준 (허용 2h)
        for point in ((0.3, 0.0, 0.0), (0.0, 0.0, -0.3), (0.2, 0.2, 0.1))
            @test abs(signed_distance(sampled, point) - signed_distance(sphere, point)) <= 2 * 0.02
        end
        @test signed_distance(sampled, (2.0, 0.0, 0.0)) > 1.0
        @test_throws ArgumentError SampleGrid(BoundingBox((0, 0, 0), (1, 1, 1)), 1e-3; max_points=1000)
    end

    @testset "특징 찾기, 보호, 지우기" begin
        plate = Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2))
        small_hole = Cylinder((0.3, 0.0, 0.0), (0.0, 0.0, 1.0), 0.02, 1.0)
        large_hole = Cylinder((-0.2, 0.0, 0.0), (0.0, 0.0, 1.0), 0.15, 1.0)
        boss = Cylinder((0.0, 0.3, 0.15), (0.0, 0.0, 1.0), 0.02, 0.2)
        part = ShapeUnion(ShapeDifference(ShapeDifference(plate, small_hole), large_hole), boss)
        scan = detect_features(part; feature_radius_m=0.05, spacing_m=0.0125)
        # 기대: 작은 구멍 (cavity) 하나와 작은 돌기 (protrusion) 하나. 큰 구멍과 판 모서리는 특징이 아니다.
        @test length(scan.features) == 2
        kinds = Dict(feature.kind => feature for feature in scan.features)
        @test haskey(kinds, :cavity)
        @test haskey(kinds, :protrusion)
        @test all(abs.(kinds[:cavity].centroid .- (0.3, 0.0, 0.0)) .<= 0.02)
        @test all(abs.(kinds[:protrusion].centroid[1:2] .- (0.0, 0.3)) .<= 0.02)
        @test !any(feature.protected for feature in scan.features)

        # 지우기: 구멍을 메우면 구멍 중심이 안, 돌기를 깎으면 돌기 위가 밖이 된다.
        defeatured = defeature(scan, [feature.id for feature in scan.features])
        @test signed_distance(defeatured, (0.3, 0.0, 0.0)) < 0
        @test signed_distance(defeatured, (0.0, 0.3, 0.2)) > 0
        @test signed_distance(defeatured, (0.3, 0.3, 0.0)) < 0
        @test signed_distance(defeatured, (-0.2, 0.0, 0.0)) > 0

        # 돌기의 겉면이 표본 점 사이에 있어도, 깎은 자리에 떠 있는 조각이 남지 않는다.
        slab = Box((0.0, 0.0, -0.05), (0.2, 0.2, 0.1))
        for shift in (0.0, 0.001, 0.002, 0.003)
            tab = Box((shift, 0.0, 0.0125), (0.008, 0.008, 0.025))
            tab_scan = detect_features(ShapeUnion(slab, tab); feature_radius_m=0.012)
            without_tab = defeature(tab_scan, [feature.id for feature in tab_scan.features])
            @test length(tab_scan.features) == 1
            @test all(signed_distance(without_tab, (shift + x, y, z)) > 0
                      for x in -0.004:0.0005:0.004, y in -0.004:0.0005:0.004, z in 0.003:0.002:0.027)
        end

        # 보호: 작은 구멍 옆에 하중 면이 있으면 그 구멍은 지우지 않는다 (함정 경우).
        load_face = ProtectedRegion("하중 면", Box((0.35, 0.0, 0.1), (0.05, 0.1, 0.01)))
        protected_scan = detect_features(part; feature_radius_m=0.05, spacing_m=0.0125, protected=[load_face])
        cavity = only(filter(feature -> feature.kind == :cavity, protected_scan.features))
        protrusion = only(filter(feature -> feature.kind == :protrusion, protected_scan.features))
        @test cavity.protected
        @test occursin("하중 면", cavity.protection_reason)
        @test !protrusion.protected
        @test_throws ArgumentError defeature(protected_scan, [cavity.id])

        # 정책: auto는 함정 벤치마크 통과 전 (validated = false)에는 추천만 한다.
        log = DecisionLog()
        removed = NuriGeometry.decide_defeaturing!(log, protected_scan, "auto", Dict{Int, FeatureImpact}(), 0.01, false)
        @test isempty(removed)
        modes = Dict(decision.name => decision for decision in log)
        @test modes["defeaturing.mode"].value == "suggest"
        @test modes["feature.$(cavity.id)"].value == "keep"
        @test modes["feature.$(protrusion.id)"].mode == :suggest
        # 영향 추정 없이 auto: 깃발과 상관없이 추천만 (이유는 영향 추정 없음)
        no_impact_log = DecisionLog()
        @test isempty(plan_defeaturing!(no_impact_log, protected_scan, "auto"))
        @test occursin("영향 추정이 없어", no_impact_log.decisions[1].reason)
        # 영향 추정이 있어도 함정 벤치마크 통과 전에는 추천만. 추정 영향은 기록된다.
        impacts = Dict(protrusion.id => FeatureImpact(0.001, true), cavity.id => FeatureImpact(0.5, true))
        impact_log = DecisionLog()
        @test isempty(NuriGeometry.decide_defeaturing!(impact_log, protected_scan, "auto", impacts, 0.01, false))
        impact_decisions = Dict(decision.name => decision for decision in impact_log)
        @test occursin("함정 벤치마크", impact_decisions["defeaturing.mode"].reason)
        @test impact_decisions["feature.$(protrusion.id)"].estimate == 0.001
        # 검증된 뒤의 auto (내부 경로로 시험): 보호 특징은 남기고, 작은 영향만 지우고, 큰 영향·불신·추정 없음은 남김
        free_scan = detect_features(part; feature_radius_m=0.05, spacing_m=0.0125)
        free_cavity = only(filter(feature -> feature.kind == :cavity, free_scan.features))
        free_protrusion = only(filter(feature -> feature.kind == :protrusion, free_scan.features))
        cases = (
            (Dict(free_protrusion.id => FeatureImpact(0.001, true), free_cavity.id => FeatureImpact(0.5, true)), [free_protrusion.id]),
            (Dict(free_protrusion.id => FeatureImpact(0.001, false)), Int[]),
            (Dict{Int, FeatureImpact}(), Int[]),
        )
        for (case_impacts, expected) in cases
            @test NuriGeometry.decide_defeaturing!(DecisionLog(), free_scan, "auto", case_impacts, 0.01, true) == expected
        end
        # 공개 경로: 작업 102의 함정 벤치마크를 통과하여 깃발이 켜져 있다.
        @test AUTO_DEFEATURING_VALIDATED
        @test plan_defeaturing!(DecisionLog(), protected_scan, "auto"; impacts=impacts) == [protrusion.id]
        validated_log = DecisionLog()
        @test !isempty(NuriGeometry.decide_defeaturing!(validated_log, protected_scan, "auto", impacts, 0.01, true))
        validated_decisions = Dict(decision.name => decision for decision in validated_log)
        @test validated_decisions["feature.$(cavity.id)"].value == "keep"
        @test validated_decisions["feature.$(protrusion.id)"].value == "remove"
        @test_throws ArgumentError FeatureImpact(-0.1, true)
        @test_throws ArgumentError plan_defeaturing!(DecisionLog(), protected_scan, "suggest"; impact_threshold=0.0)
        @test isempty(plan_defeaturing!(DecisionLog(), protected_scan, "off"))
        @test_throws ArgumentError plan_defeaturing!(DecisionLog(), protected_scan, "maybe")
        @test_throws ArgumentError detect_features(part; feature_radius_m=0.05, spacing_m=0.1)

        # 매끄러운 도형 (구)과 상자에는 특징이 없다.
        @test isempty(detect_features(Sphere((0, 0, 0), 0.3); feature_radius_m=0.05).features)
        @test isempty(detect_features(Box((0, 0, 0), (0.5, 0.4, 0.3)); feature_radius_m=0.05).features)
    end

    @testset "케이스 형상 표" begin
        geometry = Dict{String, Any}("shapes" => Any[
            Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [1.0, 1.0, 0.2]),
            Dict{String, Any}("type" => "cylinder", "center" => [0.0, 0.0, 0.0], "axis" => [0, 0, 1],
                              "radius" => 0.1, "length" => 1.0, "operation" => "difference"),
            Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.5], "radius" => 0.1,
                              "operation" => "union"),
        ])
        shape = shape_from_table(geometry)
        @test signed_distance(shape, (0.0, 0.0, 0.0)) > 0
        @test signed_distance(shape, (0.3, 0.0, 0.0)) < 0
        @test signed_distance(shape, (0.0, 0.0, 0.5)) < 0
        @test_throws ArgumentError shape_from_table(Dict{String, Any}())
        bad = Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "cone")])
        @test_throws ArgumentError shape_from_table(bad)
    end
end

include("step_test.jl")
include("boundary_faces_test.jl")
