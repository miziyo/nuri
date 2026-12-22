# 잘린 칸 적분이 STL·STEP과 기본 도형의 모서리를 깎지 않는지 검증한다: 뾰족한 모서리, 오목한 모서리, 속 빈 입체, 굽은 면, 조립품.

const STEP_TEST_DATA = joinpath(@__DIR__, "..", "..", "NuriGeometry", "test", "data")

# 격자를 형상에 맞추지 않고 (shift) 전체 부피, 넓이, 바깥 법선의 넓이 합을 잰다. 닫힌 표면이면 Σ w n = 0이다.
function cut_measures(shape, cells; shift=0.137)
    box = bounding_box(shape)
    extent = box.hi .- box.lo
    h = maximum(extent) / cells
    lo = box.lo .- shift * h
    counts = ceil.(Int, (extent .+ 2 * shift * h) ./ h)
    region = ImplicitRegion(shape)
    volume = 0.0
    area = 0.0
    normal_sum = (0.0, 0.0, 0.0)
    for i in 1:counts[1], j in 1:counts[2], k in 1:counts[3]
        quadrature = NuriHeat3D.element_quadrature(region, lo .+ h .* (i - 1, j - 1, k - 1), h)
        volume += volume_measure(quadrature)
        area += surface_measure(quadrature)
        for (weight, normal) in zip(quadrature.surface_weights, quadrature.surface_normals)
            normal_sum = normal_sum .+ weight .* normal
        end
    end
    return volume, area, maximum(abs, normal_sum)
end

# L자 기둥 (오목한 모서리): (x, y) 다각형을 z로 1만큼 밀어낸 표면. 부피 3, 넓이 2·3 + 8 = 14
function l_prism_mesh()
    outline = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 2.0)]
    vertices = Point3[(x, y, z) for z in (0.0, 1.0) for (x, y) in outline]
    triangles = NTuple{3, Int}[]
    for (a, b, c) in ((1, 2, 3), (1, 3, 4), (1, 4, 5), (1, 5, 6))
        push!(triangles, (a, c, b), (a + 6, b + 6, c + 6))
    end
    for a in 1:6
        b = mod1(a + 1, 6)
        push!(triangles, (a, b, b + 6), (a, b + 6, a + 6))
    end
    return TriangleMesh(vertices, triangles)
end

@testset "STL·STEP 모서리 자르기" begin
    @testset "평면 형상은 정확하다" begin
        # 이름, 부피 (m³), 넓이 (m²)
        for (shape, volume, area) in (
            (l_prism_mesh(), 3.0, 14.0),
            # 상자 위의 작은 상자: 격자와 맞은 윗면의 일부만 경계다.
            (ShapeUnion([Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), Box((0.0, 0.0, 0.75), (0.3, 0.3, 0.5))]), 1.045, 6.6),
            (Translated(l_prism_mesh(), (0.3, -0.2, 0.1)), 3.0, 14.0),
            (read_step(joinpath(STEP_TEST_DATA, "box_inch.step")), 0.1 * 0.06 * 0.04, 2 * (0.006 + 0.004 + 0.0024)),
            (read_step(joinpath(STEP_TEST_DATA, "shell_void.step")), 0.04^3 - 0.02^3, 6 * (0.04^2 + 0.02^2)))
            for (cells, shift) in ((3, 0.137), (7, 0.291), (6, 0.0))
                measured = cut_measures(shape, cells; shift=shift)
                @test measured[1] ≈ volume rtol = 1e-9
                @test measured[2] ≈ area rtol = 1e-9
                @test measured[3] <= 1e-9 * area
            end
        end
    end

    @testset "굽은 면은 격자를 줄이면 2차로 준다" begin
        # 구멍 뚫린 구, 원뿔 조각, 조립품: 삼각형 표면의 부피가 기준이다. 칸을 반으로 줄이면 오차가 2.5배 넘게 준다.
        for name in ("cone_cut", "fillet_box", "assembly")
            model = read_step_model(joinpath(STEP_TEST_DATA, name * ".step"))
            volume = sum(enclosed_volume, model.solids)
            errors = [abs(cut_measures(step_shape(model), cells)[1] / volume - 1) for cells in (6, 12)]
            @test errors[1] <= 2e-2
            @test errors[2] <= errors[1] / 2.5
        end
    end

    @testset "조각이 너무 많으면 거리 함수로 자른다" begin
        # 칸 하나가 형상 전체를 담는다. 나사산 표면은 삼각형이 한도보다 많다.
        solid = read_step(joinpath(STEP_TEST_DATA, "helix_thread.step"))
        box = bounding_box(solid)
        size_m = 1.1 * maximum(box.hi .- box.lo)
        region = ImplicitRegion(solid)
        localized = NuriHeat3D.localize_region(region, box.lo .- 0.01 * size_m, size_m)
        @test localized.formula isa NuriHeat3D.NuriGrid3D.FormulaAtom
        @test localized.atoms[1] isa NuriHeat3D.NuriGrid3D.MeshAtom
    end

    @testset "다른 도형과 섞기" begin
        # STEP 상자 (100×60×40 mm)에서 기본 도형 상자로 모서리를 뺀다.
        box = read_step(joinpath(STEP_TEST_DATA, "box_inch.step"))
        notched = ShapeDifference(box, Box((0.1, 0.06, 0.02), (0.04, 0.02, 1.0)))
        volume, _, closure = cut_measures(notched, 7)
        @test volume ≈ 0.1 * 0.06 * 0.04 - 0.02 * 0.01 * 0.04 rtol = 1e-9
        @test closure <= 1e-11
    end
end
