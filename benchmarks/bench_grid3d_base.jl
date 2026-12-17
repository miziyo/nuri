# 101. 3D 공통 기반: 형상 거리, 잘린 칸 부피, 과도한 세분화 방지, 특징 찾기 함정 경우를 검사한다.
module Grid3DBaseBenchmark

using NuriGeometry
using NuriGrid3D
using NuriCore: DecisionLog
using Printf
using Test

@testset "101. 3D 공통 기반" begin
    # G1. STL 상자의 부호 거리 = 정확한 Box 거리 (해석해). 허용 1e-12.
    mesh = box_triangle_mesh((0.1, 0.2, 0.3), (1.0, 0.6, 0.4))
    exact_box = Box((0.1, 0.2, 0.3), (1.0, 0.6, 0.4))
    worst = 0.0
    for i in 0:6
        for j in 0:6
            for k in 0:6
                point = (-0.6 + 0.233 * i, -0.3 + 0.137 * j, -0.1 + 0.121 * k)
                worst = max(worst, abs(signed_distance(mesh, point) - signed_distance(exact_box, point)))
            end
        end
    end
    @printf("GRID3D G1 stl_box max_distance_error=%.3e\n", worst)
    @test worst <= 1e-12

    # G2. 구 (R = 0.3 m)의 잘린 칸 부피 Σθh³와 해석해 4πR³/3. 허용 상대 오차 1e-3.
    sphere = Sphere((0.0, 0.0, 0.0), 0.3)
    exact_m3 = 4 / 3 * pi * 0.3^3
    domain = BoundingBox((-0.4, -0.4, -0.4), (0.4, 0.4, 0.4))
    for level in 2:5
        tree = build_octree(sphere, domain, 0.2; surface_level=level, max_level=level)
        grid = cut_cell_grid(sphere, tree)
        relative_error = abs(active_volume(grid) - exact_m3) / exact_m3
        counts = count_states(grid)
        @printf("GRID3D G2 sphere_volume level=%d cells=%d cut=%d small=%d isolated=%d relative_error=%.3e\n",
            level, length(grid.cells), counts.cut, counts.small, counts.isolated, relative_error)
        @test relative_error <= 1e-3
        @test counts.isolated == 0
    end

    # G3. 과도한 세분화 방지: 판 (평평한 면) + 구멍. 형상 기준 세분화와 균일 최대 단계의 경계 칸 수 비교.
    # 기준: 형상 기준 칸 수가 균일 격자 칸 수의 1/2 이하.
    plate = ShapeDifference(Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2)), Cylinder((0.3, 0.0, 0.0), (0.0, 0.0, 1.0), 0.05, 1.0))
    plate_domain = BoundingBox((-0.55, -0.55, -0.15), (0.55, 0.55, 0.15))
    adaptive = build_octree(plate, plate_domain, 0.125; surface_level=1, max_level=4)
    uniform = build_octree(plate, plate_domain, 0.125; surface_level=4, max_level=4)
    ratio = length(adaptive.leaves) / length(uniform.leaves)
    @printf("GRID3D G3 plate_hole adaptive_cells=%d uniform_cells=%d ratio=%.3f\n",
        length(adaptive.leaves), length(uniform.leaves), ratio)
    @test ratio <= 0.5

    # G4. 특징 찾기 함정 경우 (r = 0.05 m, h = 0.0125 m).
    # 판에 작은 구멍 두 개 (하나는 하중 면 옆), 큰 구멍 하나, 작은 돌기 하나.
    # 기대: 작은 구멍 2 + 돌기 1을 찾음, 큰 구멍은 특징 아님, 하중 면 옆 구멍은 보호, 보호 특징은 지우지 않음.
    base = Box((0.0, 0.0, 0.0), (1.0, 1.0, 0.2))
    part = ShapeDifference(base, Cylinder((0.3, 0.0, 0.0), (0.0, 0.0, 1.0), 0.02, 1.0))
    part = ShapeDifference(part, Cylinder((0.3, 0.3, 0.0), (0.0, 0.0, 1.0), 0.02, 1.0))
    part = ShapeDifference(part, Cylinder((-0.2, 0.0, 0.0), (0.0, 0.0, 1.0), 0.15, 1.0))
    part = ShapeUnion(part, Cylinder((0.0, -0.3, 0.15), (0.0, 0.0, 1.0), 0.02, 0.2))
    load_face = ProtectedRegion("load", Box((0.35, 0.3, 0.1), (0.05, 0.1, 0.01)))
    scan = detect_features(part; feature_radius_m=0.05, spacing_m=0.0125, protected=[load_face])
    cavities = filter(feature -> feature.kind == :cavity, scan.features)
    protrusions = filter(feature -> feature.kind == :protrusion, scan.features)
    protected_count = count(feature -> feature.protected, scan.features)
    @printf("GRID3D G4 features cavities=%d protrusions=%d protected=%d\n",
        length(cavities), length(protrusions), protected_count)
    @test length(cavities) == 2
    @test length(protrusions) == 1
    @test protected_count == 1
    protected_feature = only(filter(feature -> feature.protected, scan.features))
    @test all(abs.(protected_feature.centroid[1:2] .- (0.3, 0.3)) .<= 0.02)
    log = DecisionLog()
    removed = plan_defeaturing!(log, scan, "auto")
    @test isempty(removed)
    @test !any(decision -> decision.name == "feature.$(protected_feature.id)" && decision.value == "remove", log)
end

end
