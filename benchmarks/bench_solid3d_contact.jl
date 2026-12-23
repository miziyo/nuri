# 103d. 부품의 접촉: 억지 끼운 고리의 라메 식 (격자 3개, 기본 도형과 STEP), 공과 판의 헤르츠 식, 붙인 외팔보, 틈이 닫히는 막대를 검사한다.
# 103f. 마찰: 미끄러지기 시작하는 힘, 마찰로 버티는 막대, 눌러서 옆으로 미는 공 (카타네오-민들린 식)을 검사한다.
module Solid3DContactBenchmark

using LinearAlgebra
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const E = 200e9
const NU = 0.3
const STEEL = LinearElastic(E, NU)

symmetry(mesh, axes, value_m=0.0) = [FixedSupport(face_quadrature(mesh, FaceSelector(axis, value_m)), [axis], (0.0, 0.0, 0.0)) for axis in axes]

# 접촉 압력의 넓이 평균과, 평균에서 벗어난 정도 (넓이 평균 제곱근 / 평균)
function pressure_statistics(summary)
    weights = reduce(vcat, [patch.weights_m2 for patch in summary.pair.patches])
    pressures = reduce(vcat, summary.pressures_pa)
    mean_pa = dot(weights, pressures) / sum(weights)
    return mean_pa, sqrt(dot(weights, (pressures .- mean_pa) .^ 2) / sum(weights)) / mean_pa
end

# V1. 1/4 고리 두 개: r₁ = 20, r₂ = 30, r₃ = 45 mm, 겹침 δ = 0.03 mm, 길이 10 mm.
const RADII_M = (0.02, 0.03, 0.045)
const OVERLAP_M = 30e-6
const RING_LENGTH_M = 0.01

# 라메 식: p = δ E / [r₂ ((r₃² + r₂²)/(r₃² − r₂²) + (r₂² + r₁²)/(r₂² − r₁²))] (두 고리의 재료가 같으면 ν가 지워진다).
function lame_pressure()
    r1, r2, r3 = RADII_M
    return OVERLAP_M * E / (r2 * ((r3^2 + r2^2) / (r3^2 - r2^2) + (r2^2 + r1^2) / (r2^2 - r1^2)))
end

function quarter_ring(inner_m, outer_m)
    middle = (0.0, 0.0, RING_LENGTH_M / 2)
    ring = ShapeDifference(Cylinder(middle, (0.0, 0.0, 1.0), outer_m, RING_LENGTH_M),
                           Cylinder(middle, (0.0, 0.0, 1.0), inner_m, 2 * RING_LENGTH_M))
    return ShapeIntersection(ring, Box((outer_m, outer_m, RING_LENGTH_M / 2), (2 * outer_m, 2 * outer_m, 2 * RING_LENGTH_M)))
end

function press_fit(inner, outer, h)
    parts = map((("inner", inner, h), ("outer", outer, 1.2 * h))) do (name, shape, size_m)
        mesh = solid_mesh(shape, size_m)
        return SolidPart(name, SolidProblem(mesh, STEEL; supports=symmetry(mesh, 1:3)))
    end
    parts = collect(SolidPart, parts)
    return solve_contact(parts, [find_contact(parts, 1, 2; search_distance_m=h / 2)])
end

# V2. 공 (R = 10 mm)을 판에 누른다 (1/4 대칭). 접촉점 둘레의 요소를 `level`번 나눈다.
const SPHERE_RADIUS_M = 0.01
const CONTACT_RADIUS_M = 6e-4

# 요소 2 mm에서 시작해 접촉점 (원점) 둘레의 요소를 `level`번 나눈다.
function graded_mesh(shape, origin, level)
    mesh = solid_mesh(shape, 0.002; origin=origin)
    for step in 1:level
        radius_m = max(1.6, 3 / 2.0^(step - 2)) * CONTACT_RADIUS_M
        distance(element) = norm(max.(0.0, abs.(reference_to_physical(mesh, element, (0.0, 0.0, 0.0))) .- element_size(mesh, element) / 2))
        mesh = refine_elements(mesh, [element for element in mesh.active_elements if distance(element) < radius_m])
    end
    return mesh
end

function hertz(level)
    reduced_pa = E / (2 * (1 - NU^2))
    force_n = 4 * reduced_pa * CONTACT_RADIUS_M^3 / (3 * SPHERE_RADIUS_M)
    peak_pa = 3 * force_n / (2 * pi * CONTACT_RADIUS_M^2)
    R = SPHERE_RADIUS_M
    ball = ShapeIntersection(Sphere((0.0, 0.0, R), R), Box((R / 2, R / 2, R / 2), (R, R, R)))
    side_m = 0.008
    plate = Box((side_m / 2, side_m / 2, -side_m / 2), (side_m, side_m, side_m))
    ball_mesh = graded_mesh(ball, (0.0, 0.0, 0.0), level)
    plate_mesh = graded_mesh(plate, (0.0, 0.0, -side_m), level)
    push = surface_load_from_force(face_quadrature(ball_mesh, FaceSelector(3, R)), (0.0, 0.0, -force_n / 4))
    parts = [SolidPart("ball", SolidProblem(ball_mesh, STEEL; supports=symmetry(ball_mesh, 1:2), loads=[push])),
             SolidPart("plate", SolidProblem(plate_mesh, STEEL; supports=vcat(symmetry(plate_mesh, 1:2), symmetry(plate_mesh, 3, -side_m))))]
    solution = solve_contact(parts, [find_contact(parts, 1, 2; search_distance_m=2e-4)])
    summary = solution.contacts[1]
    # 이론: p(r) = p₀ √(1 − (r/a)²). 넓이로 잰 상대 L2 오차.
    error_square = 0.0
    exact_square = 0.0
    for (patch, pressures) in zip(summary.pair.patches, summary.pressures_pa), k in eachindex(pressures)
        ratio = hypot(patch.points[k][1], patch.points[k][2]) / CONTACT_RADIUS_M
        exact_pa = peak_pa * sqrt(max(0.0, 1 - ratio^2))
        error_square += (pressures[k] - exact_pa)^2 * patch.weights_m2[k]
        exact_square += exact_pa^2 * patch.weights_m2[k]
    end
    return (pressure_error=sqrt(error_square / exact_square), radius_ratio=sqrt(4 * summary.area_m2 / pi) / CONTACT_RADIUS_M,
            peak_ratio=summary.max_pressure_pa / peak_pa, force_ratio=4 * abs(summary.force_n[3]) / force_n)
end

# V3. 외팔보 (길이 1, 단면 0.1 × 0.1 m)를 x = 0.4에서 잘라 붙인다. 기준: 자르지 않은 보의 같은 요소 해.
function bonded_error(h)
    whole = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
    root = Box((0.2, 0.05, 0.05), (0.4, 0.1, 0.1))
    tip = Box((0.7, 0.05, 0.05), (0.6, 0.1, 0.1))
    clamp(mesh, shape) = [FixedSupport(face_quadrature(mesh, bounding_face(shape, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))]
    load(mesh, shape) = [surface_load_from_force(face_quadrature(mesh, bounding_face(shape, "x_max")), (0.0, 0.0, -1000.0))]
    whole_mesh = solid_mesh(whole, h)
    reference, _ = solve_linear(SolidProblem(whole_mesh, STEEL; supports=clamp(whole_mesh, whole), loads=load(whole_mesh, whole)))
    root_mesh = solid_mesh(root, h)
    tip_mesh = solid_mesh(tip, 0.8 * h; origin=(0.4 - 0.2 * h, -0.26 * h, -0.14 * h))
    parts = [SolidPart("root", SolidProblem(root_mesh, STEEL; supports=clamp(root_mesh, root))),
             SolidPart("tip", SolidProblem(tip_mesh, STEEL; loads=load(tip_mesh, tip), allow_free=true))]
    solution = solve_contact(parts, [find_contact(parts, 1, 2; kind=:bonded, search_distance_m=0.02 * h)])
    end_point = (1.0, 0.05, 0.1)
    return abs(displacement_at(solution.solutions[2], end_point)[3] / displacement_at(reference, end_point)[3] - 1)
end

# V4. 틈 g를 둔 두 막대 (길이 L, ν = 0)의 왼쪽 끝을 d만큼 민다. 기준: 압력 max(d − g, 0) / (2L/E + 1/ε) (벌칙 강성 ε를 넣은 정확한 해).
function gap_bar_error(displacement_m)
    gap_m = 1e-4
    length_m = 0.1
    left = Box((0.05, 0.01, 0.01), (length_m, 0.02, 0.02))
    right = Box((0.15 + gap_m, 0.01, 0.01), (length_m, 0.02, 0.02))
    parts = map((("left", left, "x_min", displacement_m), ("right", right, "x_max", 0.0))) do (name, shape, face, moved_m)
        mesh = solid_mesh(shape, 0.01)
        support = FixedSupport(face_quadrature(mesh, bounding_face(shape, face)), [1, 2, 3], (moved_m, 0.0, 0.0))
        return SolidPart(name, SolidProblem(mesh, LinearElastic(E, 0.0); supports=[support], penalty_factor=1e8))
    end
    parts = collect(SolidPart, parts)
    pair = find_contact(parts, 1, 2; search_distance_m=0.005)
    summary = solve_contact(parts, [pair]).contacts[1]
    exact_pa = max(displacement_m - gap_m, 0.0) / (2 * length_m / E + 1 / pair.stiffness_pa_m)
    return exact_pa == 0 ? summary.max_pressure_pa : abs(summary.max_pressure_pa / exact_pa - 1)
end

# V5. 1000 N으로 누른 블록을 정한 거리만큼 끈다. 기준: 마찰력 = μN. 힘으로 밀 때는 μN의 0.99배에서 버티고 1.01배에서 미끄러진다.
function pushed_block(friction_coefficient; force_ratio=0.0, moved_m=nothing)
    normal_n = 1000.0
    plate = Box((0.1, 0.05, 0.025), (0.2, 0.1, 0.05))
    block = Box((0.1, 0.05, 0.07), (0.1, 0.06, 0.04))
    plate_mesh = solid_mesh(plate, 0.02)
    block_mesh = solid_mesh(block, 0.016; origin=(0.047, 0.017, 0.05))
    top = face_quadrature(block_mesh, bounding_face(block, "z_max"))
    load = surface_load_from_force(top, (force_ratio * friction_coefficient * normal_n, 0.0, -normal_n))
    drag = moved_m === nothing ? FixedSupport[] : [FixedSupport(top, [1], (moved_m, 0.0, 0.0))]
    parts = [SolidPart("plate", SolidProblem(plate_mesh, STEEL; supports=clamped(plate_mesh, plate, "z_min"))),
             SolidPart("block", SolidProblem(block_mesh, STEEL; supports=drag, loads=[load], allow_free=true))]
    pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=friction_coefficient, search_distance_m=0.01, gap_tolerance_m=1e-9)
    solution = solve_contact(parts, [pair])
    return (shear_ratio=abs(solution.contacts[1].force_n[1]) / (friction_coefficient * normal_n), spring_ratio=maximum(solution.spring_force_ratio))
end

clamped(mesh, shape, face) = [FixedSupport(face_quadrature(mesh, bounding_face(shape, face)), [1, 2, 3], (0.0, 0.0, 0.0))]

# V6. 단단한 판에 고르게 누른 막대 (ν = 0, 높이 H, 폭 w)의 끝을 당긴다. 마찰 응력 τ = μp가 끝에서 길이 ℓ = F / (τ w)까지 일어난다.
# 기준 (1차원 이론): 끝의 평균 변위 τ ℓ² / (2 E H). H ≪ ℓ의 근사다 (오차 (H/ℓ)² 정도, 여기서 H/ℓ = 0.05).
function sliding_bar_error(h)
    friction_coefficient, pressure_pa, slip_length_m = 0.05, 1e8, 0.2
    length_m, height_m, width_m = 0.3, 0.01, 0.01
    shear_pa = friction_coefficient * pressure_pa
    bar = Box((length_m / 2, width_m / 2, height_m / 2), (length_m, width_m, height_m))
    base = Box((length_m / 2, width_m / 2, -0.01), (length_m + 0.04, width_m + 0.02, 0.02))
    bar_mesh = solid_mesh(bar, h)
    base_mesh = solid_mesh(base, 0.02)
    loads = [surface_load_from_pressure(face_quadrature(bar_mesh, bounding_face(bar, "z_max")), pressure_pa),
             surface_load_from_force(face_quadrature(bar_mesh, bounding_face(bar, "x_max")), (shear_pa * width_m * slip_length_m, 0.0, 0.0))]
    parts = [SolidPart("bar", SolidProblem(bar_mesh, LinearElastic(E, 0.0); supports=symmetry(bar_mesh, [2]), loads=loads, allow_free=true)),
             SolidPart("base", SolidProblem(base_mesh, LinearElastic(1e5 * E, 0.0); supports=clamped(base_mesh, base, "z_min")))]
    pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=friction_coefficient, search_distance_m=0.002)
    solution = solve_contact(parts, [pair])
    end_displacement(z) = displacement_at(solution.solutions[1], (length_m, width_m / 2, z))[1]
    mean_m = (end_displacement(0.0) + 4 * end_displacement(height_m / 2) + end_displacement(height_m)) / 6
    return abs(mean_m / (shear_pa * slip_length_m^2 / (2 * E * height_m)) - 1)
end

# V7. 공을 판에 누른 채 옆으로 민다 (1/2 대칭). 공의 가운데 면을 아래로 0.045 mm, 옆으로 0.012 mm 옮긴다.
# 기준 (카타네오-민들린, 두 재료가 같을 때): 누르는 힘 P와 옆으로 미는 힘 Q에서 반지름 c = a (1 − Q/(μP))^(1/3) 안은 붙어 있고,
# 접선 응력은 μ p₀ [√(1 − r²/a²) − (c/a) √(1 − r²/c²)]다. P와 Q는 계산한 힘을 쓴다.
function sideways_ball(level)
    friction_coefficient = 0.3
    R = SPHERE_RADIUS_M
    side_m = 0.008
    ball = ShapeIntersection(Sphere((0.0, 0.0, R), R), Box((0.0, R / 2, R / 2), (2 * R, R, R)))
    plate = Box((0.0, side_m / 2, -side_m / 2), (2 * side_m, side_m, side_m))
    ball_mesh = graded_mesh(ball, (-R, 0.0, 0.0), level)
    plate_mesh = graded_mesh(plate, (-side_m, 0.0, -side_m), level)
    held(mesh, z, moved_m) = FixedSupport(face_quadrature(mesh, FaceSelector(3, z)), [1, 2, 3], moved_m)
    parts = [SolidPart("ball", SolidProblem(ball_mesh, STEEL; supports=vcat(symmetry(ball_mesh, [2]), held(ball_mesh, R, (1.2e-5, 0.0, -4.5e-5))))),
             SolidPart("plate", SolidProblem(plate_mesh, STEEL; supports=vcat(symmetry(plate_mesh, [2]), held(plate_mesh, -side_m, (0.0, 0.0, 0.0)))))]
    pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=friction_coefficient, search_distance_m=2e-4)
    summary = solve_contact(parts, [pair]).contacts[1]
    normal_n = 2 * abs(summary.force_n[3])
    side_n = 2 * abs(summary.force_n[1])
    contact_m = cbrt(3 * normal_n * R / (4 * E / (2 * (1 - NU^2))))
    stick_m = contact_m * cbrt(1 - side_n / (friction_coefficient * normal_n))
    peak_pa = 3 * normal_n / (2 * pi * contact_m^2)
    dome(r, radius_m) = sqrt(max(0.0, 1 - (r / radius_m)^2))
    error_square = 0.0
    exact_square = 0.0
    for (patch, shears) in zip(pair.patches, summary.shear_pa), (point, shear_pa, weight_m2) in zip(patch.points, shears, patch.weights_m2)
        r = hypot(point[1], point[2])
        exact_pa = sign(summary.force_n[1]) * friction_coefficient * peak_pa * (dome(r, contact_m) - stick_m / contact_m * dome(r, stick_m))
        error_square += norm(shear_pa .- (exact_pa, 0.0, 0.0))^2 * weight_m2
        exact_square += exact_pa^2 * weight_m2
    end
    computed_stick_m = sqrt(2 * (summary.area_m2 - summary.slipping_area_m2) / pi)
    return (shear_error=sqrt(error_square / exact_square), stick_ratio=computed_stick_m / stick_m, side_ratio=side_n / (friction_coefficient * normal_n))
end

# V8. 판 위의 블록을 누르면서 옆으로 밀어 바닥의 한쪽이 들리는 문제 (마찰 계수 0.5, y = 0에서 자른 절반).
# 기준: CalculiX 2.24 C3D20R, 칸 3.33 mm (benchmarks/calculix/solid3d_contact.jl). 칸 10, 5, 3.33 mm에서 첫 값이 4.778, 4.914, 4.950 µm다.
# 블록의 점 (m), 방향, 변위 (m)
const TILTED_BLOCK_REFERENCE = (((-0.02, 0.0, 0.04), 1, 4.94952e-6), ((0.02, 0.0, 0.04), 1, 5.70868e-6),
                                ((0.02, 0.0, 0.04), 3, -5.54354e-6), ((-0.02, 0.0, 0.02), 1, 2.10553e-6))

function tilted_block(h)
    block = Box((0.0, 0.01, 0.02), (0.04, 0.02, 0.04))
    plate = Box((0.0, 0.02, -0.01), (0.12, 0.04, 0.02))
    block_mesh = solid_mesh(block, h)
    plate_mesh = solid_mesh(plate, 1.25 * h)
    load = surface_load_from_force(face_quadrature(block_mesh, bounding_face(block, "z_max")), (2000.0, 0.0, -10000.0))
    parts = [SolidPart("block", SolidProblem(block_mesh, STEEL; supports=symmetry(block_mesh, [2]), loads=[load], allow_free=true)),
             SolidPart("plate", SolidProblem(plate_mesh, STEEL; supports=vcat(symmetry(plate_mesh, [2]), clamped(plate_mesh, plate, "z_min"))))]
    pair = find_contact(parts, 1, 2; kind=:friction, friction_coefficient=0.5, search_distance_m=h, gap_tolerance_m=1e-9)
    solution = solve_contact(parts, [pair])
    errors = [displacement_at(solution.solutions[1], point)[axis] / value - 1 for (point, axis, value) in TILTED_BLOCK_REFERENCE]
    return errors, solution.contacts[1].area_m2 / 8e-4
end

@testset "103d, 103f. 3D 접촉과 마찰" begin
    # V1. 평균 접촉 압력. 벌칙 강성이 h에 비례해 단단해지므로 이론 차수는 1이다. 허용: 가장 고운 격자 2e-3, 관측 차수 0.8 이상.
    r1, r2, r3 = RADII_M
    sizes_m = [0.005, 0.0033, 0.0022]
    fits = [press_fit(quarter_ring(r1, r2 + OVERLAP_M), quarter_ring(r2, r3), h) for h in sizes_m]
    errors = [abs(pressure_statistics(fit.contacts[1])[1] / lame_pressure() - 1) for fit in fits]
    orders = [log(errors[n] / errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    scatter = pressure_statistics(fits[end].contacts[1])[2]
    @printf("SOLID3D_CONTACT V1 press_fit errors=%.2e,%.2e,%.2e observed_order=%.2f,%.2f scatter=%.2e\n", errors..., orders..., scatter)
    @test errors[3] <= 2e-3
    @test all(>=(0.8), orders)
    @test scatter <= 0.02
    # 같은 고리를 STEP 조립품으로 읽는다. 삼각형이 아니라 CAD 곡면에서 틈을 재지 않으면 압력이 100% 넘게 흔들린다.
    solids = read_step(joinpath(@__DIR__, "..", "examples", "step", "press_fit.step")).shapes
    mean_pa, step_scatter = pressure_statistics(press_fit(solids[1], solids[2], sizes_m[2]).contacts[1])
    @printf("SOLID3D_CONTACT V1 press_fit_step error=%.2e scatter=%.2e\n", abs(mean_pa / lame_pressure() - 1), step_scatter)
    @test mean_pa ≈ lame_pressure() rtol = 3e-3
    @test step_scatter <= 0.02

    # V2. 헤르츠: a = 0.6 mm, 접촉점의 가장 작은 요소 0.5, 0.25, 0.125 mm. 허용: 압력의 L2 오차가 매번 줄고 마지막 0.13,
    # 최대 압력과 접촉 반지름 3%. 헤르츠 식은 a ≪ R의 근사이고 여기서 a/R = 0.06이다.
    results = [hertz(level) for level in 2:4]
    pressure_errors = [result.pressure_error for result in results]
    @printf("SOLID3D_CONTACT V2 hertz pressure_l2=%.3f,%.3f,%.3f peak=%.4f radius=%.4f force=%.8f\n",
            pressure_errors..., results[end].peak_ratio, results[end].radius_ratio, results[end].force_ratio)
    @test issorted(pressure_errors; rev=true)
    @test pressure_errors[end] <= 0.13
    @test results[end].peak_ratio ≈ 1 rtol = 0.03
    @test results[end].radius_ratio ≈ 1 rtol = 0.03
    @test results[end].force_ratio ≈ 1 rtol = 1e-5

    # V3. 붙인 외팔보의 끝 처짐. 허용 1e-3 (모든 격자).
    bonded_errors = [bonded_error(h) for h in (0.1, 0.05, 0.033)]
    @printf("SOLID3D_CONTACT V3 bonded_cantilever errors=%.2e,%.2e,%.2e\n", bonded_errors...)
    @test all(<=(1e-3), bonded_errors)

    # V4. 틈이 닫히는 막대. 허용 1e-6. 틈보다 적게 밀면 압력이 정확히 0이다.
    @test gap_bar_error(0.5e-4) == 0
    closed_error = gap_bar_error(3e-4)
    @printf("SOLID3D_CONTACT V4 closing_gap error=%.2e\n", closed_error)
    @test closed_error <= 1e-6

    # V5. 끌 때 마찰력 / (μN), 허용 1e-3. 미끄러지기 시작하는 힘은 μN의 0.99배와 1.01배 사이에 있다.
    dragged = [pushed_block(friction_coefficient; moved_m=1e-4).shear_ratio for friction_coefficient in (0.1, 0.3, 0.8)]
    held, slipped = [pushed_block(0.3; force_ratio=ratio).spring_ratio for ratio in (0.99, 1.01)]
    @printf("SOLID3D_CONTACT V5 block shear_ratio=%.6f,%.6f,%.6f spring_ratio_at_0.99=%.1e at_1.01=%.1e\n", dragged..., held, slipped)
    @test all(ratio -> abs(ratio - 1) <= 1e-3, dragged)
    @test held < 1e-5
    @test slipped > 1e-3

    # V6. 마찰로 버티는 막대의 끝 변위. 허용 5e-3 (1차원 이론의 오차가 약 3e-3이다).
    bar_errors = [sliding_bar_error(h) for h in (0.01, 0.005, 0.0033)]
    @printf("SOLID3D_CONTACT V6 sliding_bar errors=%.2e,%.2e,%.2e\n", bar_errors...)
    @test all(<=(5e-3), bar_errors)

    # V7. 접선 응력 분포의 L2 오차가 매번 줄고 마지막 0.3, 붙어 있는 반지름 5 % (가장 작은 요소 0.5, 0.25, 0.125 mm, 접촉 반지름 0.68 mm).
    balls = [sideways_ball(level) for level in 2:4]
    shear_errors = [ball.shear_error for ball in balls]
    ball_orders = [log2(shear_errors[n] / shear_errors[n + 1]) for n in 1:2]
    @printf("SOLID3D_CONTACT V7 sideways_ball shear_l2=%.3f,%.3f,%.3f observed_order=%.2f,%.2f stick_radius=%.3f,%.3f,%.3f Q/muP=%.3f\n",
            shear_errors..., ball_orders..., [ball.stick_ratio for ball in balls]..., balls[end].side_ratio)
    @test issorted(shear_errors; rev=true)
    @test shear_errors[end] <= 0.3
    @test balls[end].stick_ratio ≈ 1 rtol = 0.05

    # V8. CalculiX와 비교: 네 변위의 차이 2 % (칸 4 mm). 바닥의 일부만 닿아 있어야 한다.
    tilt_errors, contact_share = tilted_block(0.004)
    @printf("SOLID3D_CONTACT V8 tilted_block calculix=%.2e,%.2e,%.2e,%.2e contact_share=%.3f\n", tilt_errors..., contact_share)
    @test maximum(abs, tilt_errors) <= 0.02
    @test 0.8 <= contact_share <= 0.98
end

end
