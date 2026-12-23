# 103. 3D 정적 구조 해석과 큰 변형 자동 판단: 해석해, CalculiX, 자동 판단 함정 경우를 검사한다.
module Solid3DBenchmark

using NuriGeometry
using NuriSolid3D
using Printf
using Test

function beam_problem(shape, element_size_m, fixed_faces, load_face, force_n; youngs_modulus_pa, poisson_ratio)
    mesh = solid_mesh(shape, element_size_m)
    supports = FixedSupport[]
    for face_name in fixed_faces
        push!(supports, FixedSupport(face_quadrature(mesh, bounding_face(shape, face_name)), [1, 2, 3], (0.0, 0.0, 0.0)))
    end
    load = surface_load_from_force(face_quadrature(mesh, bounding_face(shape, load_face)), force_n)
    return SolidProblem(mesh, LinearElastic(youngs_modulus_pa, poisson_ratio); supports=supports, loads=[load])
end

# 끝에 수직 하중을 받는 외팔보의 elastica (보존 하중). EI θ'' + P cos θ = 0, θ(0) = 0, θ'(L) = 0.
# k = PL²/EI. 사격법 (RK4, 4000단계, 이분법)으로 θ'(0)을 찾고 x, y를 적분한다. 반환: (끝 수평 이동/L, 끝 처짐/L).
function elastica_tip(k)
    function shoot(initial_curvature)
        steps = 4000
        ds = 1.0 / steps
        angle = 0.0
        curvature = initial_curvature
        x = 0.0
        y = 0.0
        for step in 1:steps
            slope(a, c) = (c, -k * cos(a))
            k1 = slope(angle, curvature)
            k2 = slope(angle + ds / 2 * k1[1], curvature + ds / 2 * k1[2])
            k3 = slope(angle + ds / 2 * k2[1], curvature + ds / 2 * k2[2])
            k4 = slope(angle + ds * k3[1], curvature + ds * k3[2])
            new_angle = angle + ds / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            curvature += ds / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
            x += ds * cos((angle + new_angle) / 2)
            y += ds * sin((angle + new_angle) / 2)
            angle = new_angle
        end
        return curvature, x, y
    end
    lower = 0.0
    upper = k
    for iteration in 1:80
        middle = (lower + upper) / 2
        if shoot(middle)[1] > 0
            upper = middle
        else
            lower = middle
        end
    end
    _, x, y = shoot((lower + upper) / 2)
    return 1 - x, y
end

@testset "103. 3D 구조 해석" begin
    # S1. 외팔보 끝 하중, 선형 (ν = 0). Timoshenko 보: δ = PL³/(3EI) + PL/(κGA), κ = 5/6.
    # L = 1, 단면 0.1 × 0.1 m, E = 200 GPa, P = 1 kN, h = 0.025 m. 허용 상대 오차 1e-3.
    beam = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
    problem = beam_problem(beam, 0.025, ["x_min"], "x_max", (0.0, 0.0, -1000.0); youngs_modulus_pa=200e9, poisson_ratio=0.0)
    solution, _ = solve_linear(problem)
    inertia_m4 = 0.1^4 / 12
    exact_m = 1000.0 / (3 * 200e9 * inertia_m4) + 1000.0 / (5 / 6 * 100e9 * 0.01)
    computed_m = -displacement_at(solution, (1.0, 0.05, 0.05))[3]
    @printf("SOLID3D S1 cantilever_linear rel_error=%.3e\n", computed_m / exact_m - 1)
    @test computed_m ≈ exact_m rtol = 1e-3

    # S2. 둥근 막대 외팔보 (잘린 요소, 격자가 곡면에 맞지 않음). R = 0.05, L = 1, ν = 0, κ = 6/7.
    # 격자 3개 (h = R, R/1.5, R/2)의 오차가 모두 ≤ 2e-4. 기준식 (끝단 효과를 뺀 보 이론)과 형상 밖 가중치 α의 오차가
    # 각각 약 1e-4라서 그보다 작은 곳에서는 격자를 줄여도 오차가 고르게 줄지 않는다 (작업 112).
    rod = Cylinder((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.05, 1.0)
    rod_inertia_m4 = pi * 0.05^4 / 4
    rod_area_m2 = pi * 0.05^2
    rod_exact_m = 1000.0 / (3 * 200e9 * rod_inertia_m4) + 1000.0 / (6 / 7 * 100e9 * rod_area_m2)
    sizes_m = [0.05, 0.05 / 1.5, 0.025]
    errors = Float64[]
    for h in sizes_m
        rod_problem = beam_problem(rod, h, ["x_min"], "x_max", (0.0, 0.0, -1000.0); youngs_modulus_pa=200e9, poisson_ratio=0.0)
        rod_solution, _ = solve_linear(rod_problem)
        push!(errors, -displacement_at(rod_solution, (1.0, 0.0, 0.0))[3] / rod_exact_m - 1)
    end
    @printf("SOLID3D S2 cut_rod rel_errors=%+.3e,%+.3e,%+.3e\n", errors...)
    @test maximum(abs, errors) <= 2e-4

    # S3. 큰 처짐 외팔보 (elastica). L = 1, 단면 0.05 × 0.05 m (L/t = 20), E = 1 GPa, ν = 0, h = 0.025 m.
    # k = PL²/EI = 1, 3. 기준: elastica_tip (Mattiasson 1981 표: k = 1 → 0.05643, 0.30172; k = 3 → 0.25442, 0.60325).
    # 허용 상대 오차 1e-2 (3D 보의 전단·단면 변형 포함).
    slender = Box((0.5, 0.025, 0.025), (1.0, 0.05, 0.05))
    slender_inertia_m4 = 0.05^4 / 12
    for k in (1.0, 3.0)
        force_n = k * 1e9 * slender_inertia_m4
        large_problem = beam_problem(slender, 0.025, ["x_min"], "x_max", (0.0, 0.0, -force_n); youngs_modulus_pa=1e9, poisson_ratio=0.0)
        result = solve_static(large_problem)
        tip = displacement_at(result.solution, (1.0, 0.025, 0.025))
        reference_shortening, reference_deflection = elastica_tip(k)
        @printf("SOLID3D S3 elastica k=%.0f shortening=%.5f (ref %.5f) deflection=%.5f (ref %.5f) steps=%d iterations=%d\n",
                k, -tip[1], reference_shortening, -tip[3], reference_deflection,
                result.solution.load_steps, result.solution.newton_iterations)
        @test result.solution.nonlinear
        @test -tip[1] ≈ reference_shortening rtol = 1e-2
        @test -tip[3] ≈ reference_deflection rtol = 1e-2
    end

    # S4–S6. CalculiX 2.24 (conda-forge), C3D20 구조 격자 40 × (4 또는 2) × (4 또는 2), 같은 절점 힘.
    # 생성: benchmarks/calculix/solid3d_beams.jl. 기준값은 그 출력이다 (2026-12-17). 허용 상대 오차 5e-3.
    # S4: 선형 외팔보 (ν = 0.3), 0.1 × 0.1 단면, 1 kN. 끝 중심 처짐.
    linear_problem = beam_problem(beam, 0.025, ["x_min"], "x_max", (0.0, 0.0, -1000.0); youngs_modulus_pa=200e9, poisson_ratio=0.3)
    linear_solution, _ = solve_linear(linear_problem)
    calculix_linear_m = -1.999273e-4
    computed_linear_m = displacement_at(linear_solution, (1.0, 0.05, 0.05))[3]
    @printf("SOLID3D S4 calculix_cantilever_linear rel_error=%.3e\n", computed_linear_m / calculix_linear_m - 1)
    @test computed_linear_m ≈ calculix_linear_m rtol = 5e-3
    # S5: 큰 처짐 외팔보 (ν = 0.3, NLGEOM), PL²/EI = 2.
    large_problem = beam_problem(slender, 0.025, ["x_min"], "x_max", (0.0, 0.0, -2 * 1e9 * slender_inertia_m4);
                                 youngs_modulus_pa=1e9, poisson_ratio=0.3)
    large_tip = displacement_at(solve_large_deformation(large_problem), (1.0, 0.025, 0.025))
    calculix_large_m = (-1.603407e-1, -4.928579e-1)
    @printf("SOLID3D S5 calculix_cantilever_large rel_error_x=%.3e rel_error_z=%.3e\n",
            large_tip[1] / calculix_large_m[1] - 1, large_tip[3] / calculix_large_m[2] - 1)
    @test large_tip[1] ≈ calculix_large_m[1] rtol = 5e-3
    @test large_tip[3] ≈ calculix_large_m[2] rtol = 5e-3
    # S6: 양끝 고정 보, 윗면 고른 하중 (선형 처짐 = 두께의 절반). 막 응력 강화로 처짐이 선형보다 작다.
    membrane_force_n = 0.5 * 0.05 * 384 * 1e9 * slender_inertia_m4
    membrane_problem = beam_problem(slender, 0.025, ["x_min", "x_max"], "z_max", (0.0, 0.0, -membrane_force_n);
                                    youngs_modulus_pa=1e9, poisson_ratio=0.3)
    membrane_m = displacement_at(solve_large_deformation(membrane_problem), (0.5, 0.025, 0.025))[3]
    calculix_membrane_m = -2.225161e-2
    @printf("SOLID3D S6 calculix_clamped_membrane rel_error=%.3e\n", membrane_m / calculix_membrane_m - 1)
    @test membrane_m ≈ calculix_membrane_m rtol = 5e-3

    # S7. 자동 판단 함정 경우. 참값 = 큰 변형 해와 선형 해의 차이 max|u_NL − u_lin| / max|u_lin|.
    # 문턱 1%. 경우마다 참값이 문턱에서 2배 이상 떨어지게 골랐다 (애매한 경우는 넣지 않는다).
    # 합격: 판단이 모두 맞고, 추정/참값 비가 [0.3, 3] 안.
    # 함정: 회전이 작은데 큰 변형이 필요한 경우 (양끝 고정 보: 회전 1.8°), 응력은 크지만 선형으로 충분한 경우 (짧은 블록 압축).
    tolerance = 0.01
    block = Box((0.05, 0.05, 0.05), (0.1, 0.1, 0.1))
    bar = Box((0.25, 0.025, 0.025), (0.5, 0.05, 0.05))
    slender_force(deflection_ratio) = deflection_ratio * 3 * 1e9 * slender_inertia_m4
    clamped_force(deflection_over_thickness) = deflection_over_thickness * 0.05 * 384 * 1e9 * slender_inertia_m4
    trap_cases = [
        ("cantilever d/L=0.001", slender, 0.025, ["x_min"], "x_max", (0.0, 0.0, -slender_force(0.001))),
        ("cantilever d/L=0.005", slender, 0.025, ["x_min"], "x_max", (0.0, 0.0, -slender_force(0.005))),
        ("cantilever d/L=0.1", slender, 0.025, ["x_min"], "x_max", (0.0, 0.0, -slender_force(0.1))),
        ("clamped d/t=0.05", slender, 0.025, ["x_min", "x_max"], "z_max", (0.0, 0.0, -clamped_force(0.05))),
        ("clamped d/t=0.2 (rotation 1.8 deg)", slender, 0.025, ["x_min", "x_max"], "z_max", (0.0, 0.0, -clamped_force(0.2))),
        ("clamped d/t=0.5", slender, 0.025, ["x_min", "x_max"], "z_max", (0.0, 0.0, -clamped_force(0.5))),
        ("block compression strain 0.1%", block, 0.05, ["z_min"], "z_max", (0.0, 0.0, -1e-3 * 1e9 * 0.01)),
        ("bar tension strain 2%", bar, 0.025, ["x_min"], "x_max", (2e-2 * 1e9 * 0.0025, 0.0, 0.0)),
    ]
    for (name, shape, h, fixed_faces, load_face, force_n) in trap_cases
        trap_problem = beam_problem(shape, h, fixed_faces, load_face, force_n; youngs_modulus_pa=1e9, poisson_ratio=0.3)
        result = solve_static(trap_problem; geometric_nonlinearity="on", tolerance=tolerance)
        difference = nodal_displacements(result.solution) .- nodal_displacements(result.linear_solution)
        truth = maximum(sqrt.(sum(difference .^ 2; dims=2))) / max_displacement(result.linear_solution)[1]
        truly_needed = truth > tolerance
        @printf("SOLID3D S7 %-36s truth=%.3f%% estimate=%.3f%% rotation=%.2f deg decision=%s\n",
                name, 100 * truth, 100 * result.assessment.estimate, rad2deg(result.assessment.max_rotation_rad),
                result.assessment.needed ? "on" : "off")
        @test truth > 2 * tolerance || truth < tolerance / 2
        @test result.assessment.needed == truly_needed
        @test 0.3 <= result.assessment.estimate / truth <= 3
    end

    # S8. 좌굴 하중을 넘은 압축 기둥 (완전한 기둥이라 선형·큰 변형 해 모두 곧은 상태로 남는 함정).
    # 고정-자유 기둥, Euler 하중 P_cr = π²EI/(4L²). 1.5 P_cr에서는 접선 강성이 양의 정부호를 잃어 켜야 하고,
    # 0.3 P_cr에서는 선형으로 충분하다.
    column = Box((0.025, 0.025, 0.5), (0.05, 0.05, 1.0))
    critical_force_n = pi^2 * 1e9 * slender_inertia_m4 / 4
    for (load_ratio, expected) in ((0.3, false), (1.5, true))
        column_problem = beam_problem(column, 0.025, ["z_min"], "z_max", (0.0, 0.0, -load_ratio * critical_force_n);
                                      youngs_modulus_pa=1e9, poisson_ratio=0.3)
        column_linear, _ = solve_linear(column_problem)
        assessment = assess_geometric_nonlinearity(column_linear)
        @printf("SOLID3D S8 column P/Pcr=%.1f decision=%s\n", load_ratio, assessment.needed ? "on" : "off")
        @test assessment.needed == expected
    end
end

@testset "S9 구멍 뚫린 STEP 판 당기기 (CalculiX)" begin
    # 기준: benchmarks/calculix/solid3d_plate_hole/README.md (C3D10, 두 격자가 0.05 % 안에서 같음)
    reference_stress_pa = 3.1995e8
    reference_corner_m = (5.53255e-5, -9.04196e-6, -1.49804e-6)
    plate = read_step(joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step"))
    catalog = boundary_faces(plate)
    for (h, stress_tolerance) in ((0.005, 0.06), (0.002, 0.03))
        mesh = solid_mesh(plate, h)
        face(numbers) = face_quadrature(mesh, CadFaceSelector(catalog, numbers))
        problem = SolidProblem(mesh, LinearElastic(200e9, 0.3);
            supports=[FixedSupport(face([number]), [axis], (0.0, 0.0, 0.0)) for (number, axis) in ((1, 1), (2, 2), (5, 3))],
            loads=[surface_load_from_pressure(face([6]), -100e6)])
        solution, _ = solve_linear(problem)
        stress_pa, point = largest_von_mises(solution)
        corner = displacement_at(solution, (0.05, 0.03, 0.005))
        displacement_error = maximum(abs, corner .- reference_corner_m) / reference_corner_m[1]
        stress_error = stress_pa / reference_stress_pa - 1
        @printf("SOLID3D S9 plate_hole h=%.4f displacement_error=%.2e stress_error=%+.3f r=%.5f\n", h, displacement_error,
                stress_error, hypot(point[1] + 0.02, point[2] - 0.005))
        @test displacement_error <= 1e-3
        @test abs(stress_error) <= stress_tolerance
    end
end

@testset "S10 응력 기준 요소 나누기 (CalculiX)" begin
    # 기준은 S9와 같다. 시작 격자를 바꿔도 최대 응력이 3 % 안이고, 자유도는 균일 2 mm 격자 (S9)의 1/3보다 적다.
    # STEP 허용 오차를 줄인다: 거친 다각형 구멍은 꼭짓점에 응력이 몰린다.
    plate = read_step(joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step"); tolerance_m=1.2e-6)
    catalog = boundary_faces(plate)
    face(mesh, number) = face_quadrature(mesh, CadFaceSelector(catalog, [number]))
    problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
        supports=[FixedSupport(face(mesh, number), [axis], (0.0, 0.0, 0.0)) for (number, axis) in ((1, 1), (2, 2), (5, 3))],
        loads=[surface_load_from_pressure(face(mesh, 6), -100e6)])
    for h in (0.008, 0.005)
        solution, refinement = solve_stress_refined(problem_for, solid_mesh(plate, h))
        final = refinement.steps[end]
        stress_error = final.stress_pa / 3.1995e8 - 1
        displacement_error = displacement_at(solution, (0.05, 0.03, 0.005))[1] / 5.53255e-5 - 1
        @printf("SOLID3D S10 refined h=%.4f refinements=%d dof=%d stress_error=%+.4f displacement_error=%+.2e status=%s\n", h,
                length(refinement.steps) - 1, final.dof_count, stress_error, displacement_error, refinement.status)
        @test refinement.status == :converged
        @test abs(stress_error) <= 0.03
        @test abs(displacement_error) <= 2e-3
        @test final.dof_count < 65_000
    end
end

@testset "S11 응력이 무한대인 모서리를 빼고 최대 응력 찾기 (CalculiX)" begin
    # 기준: benchmarks/calculix/solid3d_stepped_plate/README.md. 오목한 모서리의 응력은 요소를 줄일수록 커진다.
    # 진짜 최대 응력은 구멍 벽에 있다 (C3D10, 두 격자가 0.3 % 안에서 같음).
    plate = read_step(joinpath(@__DIR__, "..", "examples", "step", "stepped_plate.step"); tolerance_m=1.35e-6)
    catalog = boundary_faces(plate)
    face(mesh, number) = face_quadrature(mesh, CadFaceSelector(catalog, [number]))
    problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
        supports=[FixedSupport(face(mesh, 2), [1, 2, 3], (0.0, 0.0, 0.0))],
        loads=[surface_load_from_pressure(face(mesh, 9), -100e6)])
    for h in (0.006, 0.005)
        solution, refinement = solve_stress_refined(problem_for, solid_mesh(plate, h))
        final = refinement.steps[end]
        spot = refinement.exclusion.spots[1]
        stress_error = final.stress_pa / 2.144e8 - 1
        displacement_error = displacement_at(solution, (0.06, 0.015, 0.005))[1] / 5.4145e-5 - 1
        @printf("SOLID3D S11 stepped h=%.4f refinements=%d dof=%d stress_error=%+.4f displacement_error=%+.2e excluded=%.4g Pa status=%s\n",
                h, length(refinement.steps) - 1, final.dof_count, stress_error, displacement_error, spot.stress_pa, refinement.status)
        @test refinement.status == :converged
        @test abs(stress_error) <= 0.03
        # 모서리 근처는 나누지 않으므로 처음 격자의 변위 오차가 남는다.
        @test abs(displacement_error) <= 1e-2
        @test hypot(final.point[1] + 0.03, final.point[2] - 0.005) ≈ 0.008 rtol = 1e-2
        @test length(refinement.exclusion.spots) == 1 && refinement.exclusion.sharp_corners
        @test spot.stress_pa > final.stress_pa
    end
end

@testset "S12 얇은 끝을 담은 요소가 있는 둥근 모서리의 최대 응력 (CalculiX)" begin
    # 기준: benchmarks/calculix/solid3d_bracket/README.md. h = 6 mm면 둥글기의 얇은 끝이 재료가 거의 없는 요소에 들어간다.
    # 그 요소의 변위를 그대로 쓰면 최대 응력이 108 MPa로 나오고, 요소를 나누어도 정해지지 않았다.
    bracket = read_step(joinpath(@__DIR__, "..", "examples", "step", "bracket.step"); tolerance_m=1.43e-6)
    catalog = boundary_faces(bracket)
    face(mesh, numbers) = face_quadrature(mesh, CadFaceSelector(catalog, numbers))
    problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
        supports=[FixedSupport(face(mesh, [12]), [1, 2, 3], (0.0, 0.0, 0.0))],
        loads=[surface_load_from_force(face(mesh, [7, 8]), (0.0, -500.0, 0.0))])
    for h in (0.006, 0.005)
        solution, refinement = solve_stress_refined(problem_for, solid_mesh(bracket, h))
        final = refinement.steps[end]
        stress_error = final.stress_pa / 3.211e7 - 1
        displacement_error = max_displacement(solution)[1] / 7.314e-5 - 1
        @printf("SOLID3D S12 bracket h=%.4f refinements=%d dof=%d first_stress_error=%+.4f stress_error=%+.4f displacement_error=%+.2e status=%s\n", h,
                length(refinement.steps) - 1, final.dof_count, refinement.steps[1].stress_pa / 3.211e7 - 1, stress_error, displacement_error, refinement.status)
        @test refinement.status == :converged
        @test abs(stress_error) <= 0.03
        @test abs(displacement_error) <= 2e-3
        # 최대 응력은 둥글기 위에 있다.
        @test hypot(final.point[1] - 0.02, final.point[2] - 0.02) ≈ 0.008 rtol = 1e-2
    end
end

end
