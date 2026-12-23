# 109. STEP CAD 가져오기: 판의 부피와 거리 (해석해), 허용 오차 수렴, OpenCASCADE 기준값, 잘린 칸 부피를 검사한다.
module StepImportBenchmark

using NuriGeometry
using NuriGrid3D
using Printf
using Test

const PLATE_STEP = joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")
const REFERENCE_DIRECTORY = joinpath(@__DIR__, "..", "packages", "NuriGeometry", "test", "data")
# 100×60×10 mm 판, 구멍 반지름 8 mm: V = abc − πR²c
const PLATE_VOLUME_M3 = 0.1 * 0.06 * 0.01 - pi * 0.008^2 * 0.01

@testset "109. STEP 가져오기" begin
    exact_plate = ShapeDifference(Box((0.0, 0.0, 0.0), (0.1, 0.06, 0.01)),
                                  Cylinder((-0.02, 0.005, 0.0), (0.0, 0.0, 1.0), 0.008, 0.02))

    # C1. 판 안쪽 점의 거리 = 해석해 (안쪽에서는 CSG 거리가 정확하다). 허용: 정한 허용 오차.
    # C2. 부피 오차는 허용 오차에 비례해서 준다: 4배 줄이면 오차가 2.5배 넘게 준다.
    # (4e-5보다 크면 원을 나누는 각도 상한이 먼저 걸려 삼각형 수가 더 줄지 않는다.)
    errors = Float64[]
    for tolerance_m in (1e-5, 2.5e-6, 6.25e-7)
        model = read_step_model(PLATE_STEP; tolerance_m=tolerance_m)
        plate = step_shape(model)
        worst_m = 0.0
        for i in 0:20, j in 0:12, k in 0:4
            point = (-0.0499 + 0.00499 * i, -0.0299 + 0.00498 * j, -0.0049 + 0.00245 * k)
            exact_m = signed_distance(exact_plate, point)
            if exact_m < 0
                worst_m = max(worst_m, abs(signed_distance(plate, point) - exact_m))
            end
        end
        volume_error = abs(sum(enclosed_volume, model.solids) / PLATE_VOLUME_M3 - 1)
        push!(errors, volume_error)
        @printf("STEP C1 plate tolerance=%.1e triangles=%d max_distance_error=%.3e volume_error=%.3e\n",
            tolerance_m, length(model.solids[1].solid.mesh.triangles), worst_m, volume_error)
        @test worst_m <= tolerance_m
    end
    @printf("STEP C2 volume_error_ratio=%.2f %.2f\n", errors[1] / errors[2], errors[2] / errors[3])
    @test errors[1] / errors[2] > 2.5
    @test errors[2] / errors[3] > 2.5

    # C3. OpenCASCADE 7.9.3 기준값 (benchmarks/opencascade/step_reference.py).
    # 허용: 부피 상대 오차 5e-3, 거리 차이는 허용 오차의 3배, 안·밖 틀림 없음.
    for line in eachline(joinpath(REFERENCE_DIRECTORY, "step_reference.txt"))
        name, numbers = split(line, " | ")
        values = parse.(Float64, split(numbers))
        model = read_step_model(joinpath(REFERENCE_DIRECTORY, name * ".step"))
        shape = step_shape(model)
        tolerance_m = maximum(placed.solid.tolerance_m for placed in model.solids)
        volume_error = abs(sum(enclosed_volume, model.solids) / values[1] - 1)
        samples = reshape(values[2:end], 4, :)
        worst_m = 0.0
        wrong_signs = 0
        for (x, y, z, reference_m) in eachcol(samples)
            distance_m = signed_distance(shape, (x, y, z))
            worst_m = max(worst_m, abs(abs(distance_m) - abs(reference_m)))
            if abs(reference_m) > 2 * tolerance_m && sign(distance_m) != sign(reference_m)
                wrong_signs += 1
            end
        end
        @printf("STEP C3 %s volume_error=%.2e distance_error/tolerance=%.2f wrong_signs=%d\n",
            name, volume_error, worst_m / tolerance_m, wrong_signs)
        @test volume_error <= 5e-3
        @test worst_m <= 3 * tolerance_m
        @test wrong_signs == 0
    end

    # C5. 거울 배치 모형과 면만 있는 모형: 부피와 넓이가 OpenCASCADE와 0.1 % 안 (작업 118).
    # OpenCASCADE는 직접 만든 파일의 거울 복사본을 읽지 못한다. 그래서 파일을 만들 때 쓴 형상의 값을 쓴다 (거울 복사는 넓이가 같다).
    for (name, volume_m3, area_m2) in (("mirrored_pair", 2.82230262445639e-5, 2 * 4.179207695358861e-3),
                                       ("loose_faces", 1.36315131222816e-5, 4.555207695358861e-3))
        model = read_step_model(joinpath(REFERENCE_DIRECTORY, name * ".step"))
        volume_error = abs(sum(enclosed_volume, model.solids) / volume_m3 - 1)
        area_error = abs(sum(placed -> surface_area(placed.solid), model.solids) / area_m2 - 1)
        @printf("STEP C5 %s volume_error=%.2e area_error=%.2e\n", name, volume_error, area_error)
        @test volume_error <= 1e-3
        @test area_error <= 1e-3
    end

    # C4. STEP 판의 옥트리 잘린 칸 부피와 해석해. 허용 상대 오차 5e-3.
    plate = read_step(PLATE_STEP)
    domain = BoundingBox((-0.06, -0.04, -0.01), (0.06, 0.04, 0.01))
    tree = build_octree(plate, domain, 0.01; surface_level=2, max_level=2)
    volume_error = abs(active_volume(cut_cell_grid(plate, tree)) / PLATE_VOLUME_M3 - 1)
    @printf("STEP C4 cut_cell_volume cells=%d relative_error=%.3e\n", length(tree.leaves), volume_error)
    @test volume_error <= 5e-3
end

end
