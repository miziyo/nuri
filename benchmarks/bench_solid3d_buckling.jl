# 105. 선형 좌굴 하중 계수와 좌굴 자동 경고: Euler 기둥 해석해, CalculiX *BUCKLE, 판단 함정 경우를 검사한다.
module Solid3DBucklingBenchmark

using NuriGeometry
using NuriSolid3D
using Printf
using Test

# 고정-자유 기둥 (z 방향, 아래 고정, 위 끝 압축). 단면 width × thickness (m), 길이 L = 1 m, E = 1 GPa, ν = 0.3.
function column_problem(width_m, thickness_m, element_size_m, force_n)
    column = Box((width_m / 2, thickness_m / 2, 0.5), (width_m, thickness_m, 1.0))
    mesh = solid_mesh(column, element_size_m)
    support = FixedSupport(face_quadrature(mesh, bounding_face(column, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))
    load = surface_load_from_force(face_quadrature(mesh, bounding_face(column, "z_max")), (0.0, 0.0, force_n))
    return SolidProblem(mesh, LinearElastic(1e9, 0.3); supports=[support], loads=[load])
end

euler_fixed_free(width_m, thickness_m) = pi^2 * 1e9 * width_m * thickness_m^3 / 12 / 4

@testset "105. 3D 선형 좌굴" begin
    # B1. 정사각 기둥 0.05 × 0.05, P = P_cr/2 → λ₁ = 2 (Euler, 전단 보정 < 0.1%). 격자 3개 (h = 0.05, 0.025, 0.0125).
    # 허용: 가장 고운 격자 상대 오차 ≤ 2e-3, 오차가 줄어듦.
    critical_n = euler_fixed_free(0.05, 0.05)
    sizes_m = [0.05, 0.025, 0.0125]
    errors = Float64[]
    for h in sizes_m
        linear_solution, _ = solve_linear(column_problem(0.05, 0.05, h, -0.5 * critical_n))
        factor = linear_buckling(linear_solution).load_factors[1]
        push!(errors, abs(factor / 2 - 1))
    end
    orders = [log(errors[n] / errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    @printf("SOLID3D_BUCKLING B1 euler_square errors=%.3e,%.3e,%.3e observed_order=%.2f,%.2f\n", errors..., orders...)
    @test errors[3] <= 2e-3
    @test errors[1] > errors[3]

    # B2. 직사각 기둥 0.05 × 0.03 (약축 = 두께 방향): P = 0.5 P_cr,약 → λ₁ = 2, λ₂ = 2 (0.05/0.03)² = 5.56 (강축).
    # 허용 상대 오차 5e-3.
    weak_critical_n = euler_fixed_free(0.05, 0.03)
    rectangle_linear, _ = solve_linear(column_problem(0.05, 0.03, 0.015, -0.5 * weak_critical_n))
    rectangle = linear_buckling(rectangle_linear; mode_count=2)
    strong_expected = 2 * (0.05 / 0.03)^2
    @printf("SOLID3D_BUCKLING B2 rectangle factors=%.5f,%.5f (ref 2, %.5f)\n", rectangle.load_factors..., strong_expected)
    @test rectangle.load_factors[1] ≈ 2.0 rtol = 5e-3
    @test rectangle.load_factors[2] ≈ strong_expected rtol = 5e-3

    # B3. CalculiX 2.24 *BUCKLE, 같은 직사각 기둥 (x 방향), C3D20 40 × 4 × 2: λ₁ = 2.005445.
    # 생성: benchmarks/calculix/solid3d_beams.jl (column_buckling). 허용 상대 오차 5e-3.
    calculix_factor = 2.005445
    @printf("SOLID3D_BUCKLING B3 calculix rel_error=%.3e\n", rectangle.load_factors[1] / calculix_factor - 1)
    @test rectangle.load_factors[1] ≈ calculix_factor rtol = 5e-3

    # B4. 인장 기둥: 양의 좌굴 하중 계수가 없다.
    tension_linear, _ = solve_linear(column_problem(0.05, 0.05, 0.025, 0.5 * critical_n))
    @test isempty(linear_buckling(tension_linear).load_factors)

    # B5. 자동 경고 함정: 큰 변형 판단 (작업 103)은 완전한 기둥에서 모두 "끔"이지만 좌굴 위험은 다르다.
    # 0.05 P_cr (λ = 20) 경고 없음, 0.3 P_cr (λ = 3.3) 경고, 0.9 P_cr (λ = 1.1) 경고, 1.5 P_cr (λ = 0.67) 좌굴함.
    for (load_ratio, expected_warning) in ((0.05, false), (0.3, true), (0.9, true), (1.5, true))
        result = solve_static(column_problem(0.05, 0.05, 0.025, -load_ratio * critical_n);
                              geometric_nonlinearity="off")
        warning, reason = buckling_reason(result.buckling)
        @printf("SOLID3D_BUCKLING B5 P/Pcr=%.2f factor=%.3f warning=%s\n", load_ratio,
                result.buckling.load_factors[1], warning)
        @test warning == expected_warning
        @test result.buckling.load_factors[1] ≈ 1 / load_ratio rtol = 5e-3
        if load_ratio > 1
            @test occursin("좌굴함", reason)
        end
    end
end

end
