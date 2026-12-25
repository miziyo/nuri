# 옥트리, 형상 기준 세분화, 잘린 칸, 작은 조각 합치기, VTK, 케이스 실행을 검증한다.

using Test
using NuriGrid3D
using NuriGeometry
using NuriCore
import NuriGrid3D: ImplicitRegion, cut_signature, element_quadrature, surface_measure

@testset "NuriGrid3D" begin
    @testset "옥트리 이웃과 2:1 균형" begin
        tree = Octree((0.0, 0.0, 0.0), 1.0, (2, 1, 1))
        @test length(tree.leaves) == 2
        first_cell = OctreeKey(0, 0, 0, 0)
        @test face_neighbors(tree, first_cell, 1, 1) == [OctreeKey(0, 1, 0, 0)]
        @test isempty(face_neighbors(tree, first_cell, 1, -1))
        # 오른쪽 뿌리 칸을 두 번 나누면 왼쪽 칸의 +x 이웃은 단계 2의 잎 16개가 아니라 면에 닿는 것만이다.
        refine!(tree, (tree, key) -> key.i / 2.0^key.level >= 1.0 && key.level < 2; max_level=2)
        neighbors = face_neighbors(tree, first_cell, 1, 1)
        @test length(neighbors) == 16
        @test all(key -> key.level == 2 && key.i == 4, neighbors)
        balance!(tree)
        # 균형 뒤: 단계 2 잎과 맞닿은 왼쪽 칸은 단계 1 이상이어야 한다.
        @test !(first_cell in tree.leaves)
        for key in tree.leaves
            for axis in 1:3
                for side in (-1, 1)
                    for neighbor in face_neighbors(tree, key, axis, side)
                        @test abs(neighbor.level - key.level) <= 1
                    end
                end
            end
        end
        @test containing_leaf(tree, 3, 0, 0, 0) == OctreeKey(1, 0, 0, 0)
        @test containing_leaf(tree, 0, 5, 0, 0) === nothing
        @test cell_center(tree, OctreeKey(1, 1, 0, 0)) == (0.75, 0.25, 0.25)
        @test_throws ArgumentError Octree((0, 0, 0), 0.0, (1, 1, 1))
    end

    @testset "평평한 면은 표면 단계에서 멈춤, 곡면만 더 나눔" begin
        domain = BoundingBox((-0.6, -0.6, -0.6), (0.6, 0.6, 0.6))
        # 축 정렬 상자: 면이 칸 경계와 맞지 않게 두고, 모서리를 제외하면 κ = 0이다.
        box = Box((0.013, 0.007, 0.011), (0.8, 0.8, 0.8))
        box_tree = build_octree(box, domain, 0.3; surface_level=2, max_level=5)
        box_levels = [key.level for key in box_tree.leaves]
        sphere = Sphere((0.0, 0.0, 0.0), 0.4)
        sphere_tree = build_octree(sphere, domain, 0.3; surface_level=2, max_level=5, curvature_tolerance=0.5)
        sphere_levels = [key.level for key in sphere_tree.leaves]
        # 구: κ = 2/R = 5 1/m, h κ ≤ 0.5 → h ≤ 0.1 → 단계 2 (h = 0.075)에서 이미 만족, 더 나누지 않음
        @test maximum(sphere_levels) == 2
        tight = build_octree(sphere, domain, 0.3; surface_level=2, max_level=5, curvature_tolerance=0.2)
        # h κ ≤ 0.2 → h ≤ 0.04 → 단계 3 (h = 0.0375)
        @test maximum(key.level for key in tight.leaves) == 3
        # 상자의 면 중앙 칸은 단계 2, 단계 5 칸은 모서리 근처에만 있다.
        for key in box_tree.leaves
            if key.level >= 4
                center = cell_center(box_tree, key)
                offsets = abs.(center .- (0.013, 0.007, 0.011))
                near_faces = count(axis -> abs(offsets[axis] - 0.4) < 0.1, 1:3)
                @test near_faces >= 2
            end
        end
        @test count(==(5), box_levels) < count(==(2), box_levels)
    end

    @testset "부피 비율과 형상 부피" begin
        sphere = Sphere((0.0, 0.0, 0.0), 0.3)
        domain = BoundingBox((-0.4, -0.4, -0.4), (0.4, 0.4, 0.4))
        exact_m3 = 4 / 3 * pi * 0.3^3
        errors = Float64[]
        for level in 2:4
            tree = build_octree(sphere, domain, 0.2; surface_level=level, max_level=level)
            grid = cut_cell_grid(sphere, tree)
            push!(errors, abs(active_volume(grid) - exact_m3) / exact_m3)
        end
        # 기준: 구 부피 4πR³/3. 허용: 상대 오차 1e-3 이하이고 가장 고운 격자가 가장 거친 격자보다 작음
        @test all(errors .<= 1e-3)
        @test errors[end] < errors[1]
        tree = Octree((0.0, 0.0, 0.0), 1.0, (1, 1, 1))
        half_space_box = Box((0.0, 0.5, 0.5), (1.0, 2.0, 2.0))
        # 상자가 칸의 x < 0.5 절반을 덮는다: 부분 칸 중점 규칙으로 정확히 0.5
        @test cell_volume_fraction(half_space_box, tree, OctreeKey(0, 0, 0, 0)) == 0.5
    end

    @testset "작은 조각 합치기" begin
        sphere = Sphere((0.013, -0.021, 0.007), 0.31)
        tree = build_octree(sphere, BoundingBox((-0.4, -0.4, -0.4), (0.4, 0.4, 0.4)), 0.2;
                            surface_level=3, max_level=3)
        grid = cut_cell_grid(sphere, tree; aggregation_threshold=0.25)
        counts = count_states(grid)
        @test counts.small > 0
        @test counts.isolated == 0
        for cell_number in eachindex(grid.cells)
            state = grid.state[cell_number]
            root = grid.aggregate_root[cell_number]
            if state == :outside
                @test root == 0
            elseif state == :inside || grid.volume_fraction[cell_number] >= 0.25
                @test root == cell_number
            else
                # 작은 조각의 뿌리는 큰 칸이다.
                @test root != cell_number
                @test grid.aggregate_root[root] == root
                @test grid.volume_fraction[root] >= 0.25
            end
        end
        @test_throws ArgumentError cut_cell_grid(sphere, tree; aggregation_threshold=1.0)
    end

    @testset "형상 준비 API, 케이스 파일, VTK" begin
        plate = ShapeDifference(Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2)),
                                Cylinder((0.3, 0.0, 0.0), (0.0, 0.0, 1.0), 0.02, 1.0))
        result = prepare_grid3d(plate)
        decisions = Dict(decision.name => decision for decision in result.decisions)
        @test decisions["grid.root_cells"].mode == :auto
        @test decisions["grid.surface_level"].value == 2
        # 자동 특징 반지름 = 경계 칸 크기 1/32 m. 지름 0.04 m 구멍은 후보로 추천된다 (지우지는 않는다).
        @test decisions["defeaturing.feature_radius"].value ≈ 1 / 32
        @test any(decision -> decision.mode == :suggest && startswith(decision.name, "feature."), result.decisions)
        @test isempty(result.removed_features)
        user = prepare_grid3d(plate; grid=Dict{String, Any}("max_level" => 3), defeaturing=Dict{String, Any}("mode" => "off"))
        user_decisions = Dict(decision.name => decision for decision in user.decisions)
        @test user_decisions["grid.max_level"].mode == :user
        @test maximum(key.level for key in user.grid.cells) == 3
        @test user.feature_scan === nothing

        root = normpath(joinpath(@__DIR__, "..", "..", ".."))
        mktempdir() do directory
            vtk_path = joinpath(directory, "plate.vtk")
            case_path = joinpath(directory, "plate.toml")
            write(case_path, """
            [case]
            name = "plate_hole"
            solver = "grid3d_prepare"

            [[geometry.shapes]]
            type = "box"
            center = [0.0, 0.0, 0.0]
            size = [1.0, 1.0, 0.2]

            [[geometry.shapes]]
            type = "cylinder"
            center = [0.3, 0.0, 0.0]
            axis = [0.0, 0.0, 1.0]
            radius = 0.02
            length = 1.0
            operation = "difference"

            [[protect]]
            name = "load face"
            type = "box"
            center = [0.35, 0.0, 0.1]
            size = [0.05, 0.1, 0.01]

            [grid]
            max_level = 3

            [defeaturing]
            mode = "auto"

            [output]
            vtk = "$(escape_string(vtk_path))"
            """)
            case = load_case(case_path)
            case_result = run_case(case)
            summary = result_summary(case, case_result)
            @test occursin("Cells:", summary)
            @test occursin("[user] grid.max_level = 3", summary)
            @test occursin("영향 추정이 없어 자동으로 지우지 않고 추천만", summary)
            @test occursin("load face", summary)
            @test isfile(vtk_path)
            vtk_text = read(vtk_path, String)
            @test startswith(vtk_text, "# vtk DataFile Version 3.0")
            @test occursin("SCALARS aggregate_root int 1", vtk_text)
            cli = joinpath(root, "bin", "nuri.jl")
            output = IOBuffer()
            process = run(pipeline(ignorestatus(`$(Base.julia_cmd()) --startup-file=no --project=$root $cli run $case_path`),
                                   stdout=output, stderr=output))
            text = String(take!(output))
            @test process.exitcode == 0
            @test occursin("grid3d_prepare", text)
            @test occursin("Volume:", text)
        end
    end
end

@testset "경계 조건 영역으로 나누는 적분점" begin
    # 칸 [0, 1]³의 아래 반이 형상이다. 윗면 z = 0.5와 옆면을 영역이 나눈다.
    region = ImplicitRegion(Box((0.5, 0.5, 0.25), (1.0, 1.0, 0.5)))
    whole = element_quadrature(region, (0.0, 0.0, 0.0), 1.0)
    # 경계 전체를 덮는 영역은 적분점을 바꾸지 않는다.
    covering = ImplicitRegion(Box((0.5, 0.5, 0.5), (3.0, 3.0, 3.0)))
    covered = element_quadrature(region, (0.0, 0.0, 0.0), 1.0; partitions=[covering])
    @test covered.surface_points == whole.surface_points
    @test covered.surface_weights == whole.surface_weights
    # 영역 경계가 칸을 지나면 영역 안의 넓이가 정확하다: 윗면의 0.3 × 1과 옆면의 두께 5e-10인 띠 (둘레 1.6).
    part = Box((0.0, 0.5, 0.5), (0.6, 3.0, 1e-9))
    divided = element_quadrature(region, (0.0, 0.0, 0.0), 1.0; partitions=[ImplicitRegion(part)])
    chosen = [signed_distance(part, point) <= 1e-12 for point in divided.surface_points]
    @test sum(divided.surface_weights[chosen]) ≈ 0.3 + 1.6 * 5e-10 atol=1e-12
    @test surface_measure(divided) ≈ surface_measure(whole) atol=1e-12
    # 칸 면의 가운데만 덮는 둥근 영역: 면의 꼭짓점은 모두 밖이지만 넓이가 0이 되면 안 된다 (참 넓이 0.283).
    disk = Cylinder((0.5, 0.5, 0.5), (0.0, 0.0, 1.0), 0.3, 0.2)
    rounded = element_quadrature(region, (0.0, 0.0, 0.0), 1.0; partitions=[ImplicitRegion(disk)])
    is_top = [normal[3] > 0.5 for normal in rounded.surface_normals]
    in_disk = [signed_distance(disk, point) <= 0 for point in rounded.surface_points]
    @test 0.15 < sum(rounded.surface_weights[is_top .& in_disk]) < 0.35
    # 조각이 영역의 어느 쪽에 있는지: 안, 밖, 걸침, 경계에 닿음 (걸침으로 본다)
    side(points) = NuriGrid3D.side_of_points(ImplicitRegion(Box((0.0, 0.0, 0.0), (2.0, 2.0, 2.0))), points, 1e-12)
    @test side(((0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.0, 0.5, 0.0))) == :inside
    @test side(((1.5, 0.0, 0.0), (2.5, 0.0, 0.0), (1.5, 0.5, 0.0))) == :outside
    @test side(((0.5, 0.0, 0.0), (1.5, 0.0, 0.0), (0.5, 0.5, 0.0))) == :mixed
    @test side(((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.5, 0.5, 0.0))) == :mixed
end

@testset "맞닿은 면만 잘라 내기" begin
    # 한 칸의 윗면 z = 0.5에 칸보다 작은 물체가 놓인다. 맞닿은 넓이는 물체의 바닥 넓이다.
    own = Box((0.5, 0.5, 0.25), (2.0, 2.0, 0.5))
    on_top(shape, gap_m) = begin
        piece = touching_region(own, shape, gap_m)
        rule = element_quadrature(ImplicitRegion(own), (0.0, 0.0, 0.0), 1.0; partitions=[ImplicitRegion(piece)])
        sum(rule.surface_weights[[signed_distance(piece, point) <= 0 for point in rule.surface_points]]; init=0.0)
    end
    gap_m = 1e-9
    @test on_top(Box((0.4, 0.55, 0.6), (0.3, 0.17, 0.2)), gap_m) ≈ 0.3 * 0.17 rtol = 1e-6
    @test on_top(Box((0.4, 0.55, 0.7), (0.3, 0.17, 0.2)), gap_m) == 0 # 떠 있다.
    # 상자와 원통이 아닌 형상은 틈을 재서 자른다. 두 형상을 뺀 도형도 테두리를 찾는다.
    notched = ShapeDifference(Box((0.4, 0.55, 0.75), (0.8, 0.9, 0.5)), Box((0.8, 1.0, 0.75), (0.4, 0.6, 1.0)))
    @test touching_region(own, notched, gap_m) isa NuriGrid3D.TouchingShape
    @test on_top(notched, gap_m) ≈ 0.8 * 0.9 - 0.2 * 0.3 rtol = 0.05
    for shape in (Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.3, 0.2), ShapeUnion([Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), Box((1.0, 0.0, 0.0), (1.0, 1.0, 1.0))]))
        grown = touching_region(own, NuriGeometry.Translated(shape, (0.1, 0.0, 0.0)), 0.01)
        @test !isa(grown, NuriGrid3D.TouchingShape)
        @test signed_distance(grown, (0.1, 0.0, 0.0)) ≈ signed_distance(shape, (0.0, 0.0, 0.0)) - 0.01
    end
end

@testset "잘린 모양이 같은 칸 찾기" begin
    h = 0.1
    signature(shape, corner) = cut_signature(ImplicitRegion(shape), corner, h)
    shaft = Cylinder((0.0, 0.0, 1.0), (0.0, 0.0, 1.0), 0.25, 2.0)
    @test signature(shaft, (0.2, 0.0, 0.31)) == signature(shaft, (0.2, 0.0, 1.27))
    # 단면의 다른 자리와, 끝면이 지나는 칸은 다르다.
    @test signature(shaft, (0.2, 0.0, 0.31)) != signature(shaft, (0.2, 0.01, 0.31))
    @test signature(shaft, (0.2, 0.0, 0.31)) != signature(shaft, (0.2, 0.0, 1.95))
    notched = ShapeDifference(shaft, Box((0.25, 0.05, 1.0), (0.04, 0.04, 0.1)))
    @test signature(notched, (0.2, 0.0, 0.31)) == signature(shaft, (0.2, 0.0, 0.31))
    @test signature(notched, (0.2, 0.0, 1.0)) != signature(shaft, (0.2, 0.0, 1.0))
    # 평면만 있는 삼각형 도형은 평면으로 적고, 구처럼 나눌 수 없는 도형은 적지 않는다.
    corners = [(x, y, z) for z in (0.0, 2.0) for (x, y) in ((0.0, 0.0), (0.25, 0.0), (0.0, 0.25))]
    bar = TriangleMesh(corners, [(1, 3, 2), (4, 5, 6), (1, 2, 5), (1, 5, 4), (2, 3, 6), (2, 6, 5), (3, 1, 4), (3, 4, 6)])
    @test signature(bar, (0.1, 0.1, 0.31)) !== nothing
    @test signature(bar, (0.1, 0.1, 0.31)) == signature(bar, (0.1, 0.1, 1.27))
    @test signature(Sphere((0.0, 0.0, 0.0), 0.25), (0.2, 0.0, 0.0)) === nothing
end

@testset "파낸 면이 격자선과 겹칠 때의 표면 넓이" begin
    corners_box(low, high) = Box((low .+ high) ./ 2, high .- low)
    outer = corners_box((0.0, 0.0, 0.0), (4.0, 4.0, 4.0))
    # (형상, 넓이). 한 면에 놓인 평면이 여럿이거나 상자의 일부만 닿아도 한 번만 센다.
    shapes = [ShapeDifference(outer, corners_box((1.0, 1.0, 1.0), (3.0, 3.0, 3.0))) => 96.0 + 24.0,
              ShapeDifference(outer, corners_box((1.0, 1.0, 1.0), (3.0, 3.0, 5.0))) => 96.0 + 4 * 6.0,
              ShapeDifference(outer, corners_box((1.0, 1.0, 1.0), (2.5, 2.5, 2.5))) => 96.0 + 13.5,
              ShapeDifference(corners_box((0.0, 0.0, 0.0), (4.0, 4.0, 3.7)), corners_box((1.0, 1.0, 3.0), (3.0, 3.0, 5.0))) => 32.0 + 16 * 3.7 + 8 * 0.7,
              ShapeDifference(ShapeDifference(outer, corners_box((1.0, 1.0, 1.0), (2.0, 3.0, 3.0))), corners_box((2.0, 1.0, 1.0), (3.0, 3.0, 3.0))) => 96.0 + 24.0,
              ShapeUnion(corners_box((0.0, 0.0, 0.0), (2.0, 4.0, 4.0)), corners_box((2.0, 1.0, 0.0), (4.0, 3.0, 4.0))) => 64.0 + 40.0 - 2 * 8.0]
    for (shape, area_m2) in shapes
        region = ImplicitRegion(shape)
        cells = [(Float64(i), Float64(j), Float64(k)) for i in 0:3, j in 0:3, k in 0:3]
        @test sum(corner -> NuriGrid3D.surface_measure(NuriGrid3D.element_quadrature(region, corner, 1.0)), cells) ≈ area_m2 rtol = 1e-9
    end
end

@testset "축에 나란한 면만 지나는 칸의 가우스 점" begin
    # 방향마다 5차까지의 다항식을 정확히 적분한다. 남는 상자 [0, a] × [0, b] × [0, c]에서 ∫ xⁱ yʲ zᵏ = aⁱ⁺¹ bʲ⁺¹ cᵏ⁺¹ / ((i+1)(j+1)(k+1)).
    slab = Box((0.0, 0.0, 0.0), (1.2, 4.0, 4.0))
    corner_part = ShapeDifference(Box((0.0, 0.0, 0.0), (1.2, 1.4, 1.6)), Box((3.0, 0.0, 0.0), (1.0, 1.0, 1.0)))
    for (shape, sizes) in ((slab, (0.6, 1.0, 1.0)), (corner_part, (0.6, 0.7, 0.8)))
        region = ImplicitRegion(shape)
        rule = element_quadrature(region, (0.0, 0.0, 0.0), 1.0; box_gauss=3)
        @test length(rule.volume_weights) == 27
        for powers in ((0, 0, 0), (2, 3, 0), (0, 0, 4), (1, 1, 1), (5, 0, 5))
            @test sum(rule.volume_weights .* [prod(point .^ powers) for point in rule.volume_points]) ≈ prod(sizes .^ (powers .+ 1) ./ (powers .+ 1)) rtol = 1e-12
        end
        # 면의 적분점은 칸을 사면체로 나눠 얻은 넓이와 같다.
        @test surface_measure(rule) ≈ surface_measure(element_quadrature(region, (0.0, 0.0, 0.0), 1.0)) rtol = 1e-9
    end
    # 상자가 남지 않는 칸 (모서리를 파낸 칸, 굽은 면)은 나눠서 자른다.
    notched = ImplicitRegion(ShapeDifference(slab, Box((0.6, 0.0, 0.0), (0.6, 1.0, 5.0))))
    round = ImplicitRegion(Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.8, 5.0))
    for region in (notched, round)
        @test NuriGrid3D.box_quadrature(region, (0.0, 0.0, 0.0), 1.0; box_gauss=3) === nothing
    end
    @test sum(element_quadrature(notched, (0.0, 0.0, 0.0), 1.0; box_gauss=3).volume_weights) ≈ 0.6 - 0.3 * 0.5 rtol = 1e-9
    @test_throws ArgumentError element_quadrature(notched, (0.0, 0.0, 0.0), 1.0; box_gauss=1)
end
