# 103e. 흔들리는 하중의 응답: 막대의 정확한 해 (끝을 당길 때와 바닥을 흔들 때, 격자 3개), 구멍 뚫린 판의 CalculiX (변위와 응력)를 검사한다.
module Solid3DHarmonicBenchmark

using NuriCore
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const E = 200e9
const DENSITY = 7800.0
const DAMPING = 0.02
const LENGTH_M = 0.5
const SIDE_M = 0.05
const WAVE_SPEED = sqrt(E / DENSITY)

natural_omega(k) = (k - 0.5) * pi * WAVE_SPEED / LENGTH_M
# H_k. `kept`보다 높은 모드는 정적으로만 따라간다 (풀이가 넣지 않은 모드를 다루는 방법).
transfer(omega, k, kept=typemax(Int)) =
    k > kept ? complex(1 / natural_omega(k)^2) : 1 / complex(natural_omega(k)^2 - omega^2, 2 * DAMPING * natural_omega(k) * omega)

# V1의 정확한 해 (배정밀도 급수). 한쪽을 고정한 막대, 모드 sin(ω_k x / c)마다 감쇠비 ζ.
# 끝을 힘 F로 당길 때: u(L) = Σ 2F / (ρ A L) H_k.
pulled_end(omega, force_n, kept=typemax(Int)) =
    sum(2 * force_n / (DENSITY * SIDE_M^2 * LENGTH_M) * transfer(omega, k, kept) for k in 200_000:-1:1)
# 바닥을 가속도 a로 흔들 때 상대 변위: u(L) = −Σ 2a c / (L ω_k) sin(ω_k L / c) H_k.
shaken_end(omega, acceleration, kept=typemax(Int)) =
    sum(-2 * acceleration * WAVE_SPEED / (LENGTH_M * natural_omega(k)) * sin((k - 0.5) * pi) * transfer(omega, k, kept) for k in 20_000:-1:1)
# 고정한 끝의 응력 (당길 때): 정적 응력 F / A에 모드의 동적 몫을 더한다.
pulled_stress(omega, force_n) = force_n / SIDE_M^2 +
    sum(2 * E * force_n / (DENSITY * SIDE_M^2 * LENGTH_M) * natural_omega(k) / WAVE_SPEED * sin((k - 0.5) * pi) *
        (transfer(omega, k) - 1 / natural_omega(k)^2) for k in 20_000:-1:1)

function bar_problem(h, force_n)
    bar = Box((LENGTH_M / 2, SIDE_M / 2, SIDE_M / 2), (LENGTH_M, SIDE_M, SIDE_M))
    mesh = solid_mesh(bar, h)
    support(name, components) = FixedSupport(face_quadrature(mesh, bounding_face(bar, name)), components, (0.0, 0.0, 0.0))
    supports = [support("x_min", [1, 2, 3]), support("y_min", [2]), support("y_max", [2]), support("z_min", [3]), support("z_max", [3])]
    loads = force_n == 0 ? SurfaceLoad[] : [surface_load_from_force(face_quadrature(mesh, bounding_face(bar, "x_max")), (force_n, 0.0, 0.0))]
    return SolidProblem(mesh, LinearElastic(E, 0.0; density_kg_m3=DENSITY); supports=supports, loads=loads, penalty_factor=1e6)
end

@testset "103e. 3D 흔들리는 하중의 응답" begin
    # V1. 막대 0.5 × 0.05 × 0.05 m (ν = 0). 첫 공진 f₁의 0.5, 1, 2, 3배에서 끝 변위의 오차 / 같은 하중의 정적 변위.
    # total: 정확한 해와의 차이. 허용: 가장 고운 격자 1e-3 (공진에서 변위는 정적 변위의 약 20배다).
    # mesh: 같은 수의 모드만 넣은 정확한 해와의 차이. 격자의 오차만 남는다. 관측 차수 3 이상 (Q2 이론 4차).
    # 격자는 막대의 면에 맞춘다.
    first_hz = natural_omega(1) / (2 * pi)
    range_hz = (0.0, 4 * first_hz)
    end_point = (LENGTH_M, 0.02, 0.02)
    sizes_m = [0.1, 0.05, 0.025]
    force_n = 1000.0
    acceleration = 10.0
    errors = map(sizes_m) do h
        pulled = solve_harmonic(bar_problem(h, force_n), range_hz; damping_ratio=DAMPING)
        shaken = solve_harmonic(bar_problem(h, 0.0), range_hz; damping_ratio=DAMPING, base_acceleration_m_s2=(acceleration, 0.0, 0.0))
        cases = ((pulled, pulled_end, force_n), (shaken, shaken_end, acceleration))
        largest_error(kept_modes) = maximum(Iterators.product(cases, first_hz .* (0.5, 1.0, 2.0, 3.0))) do ((response, exact_end, size), frequency_hz)
            exact = exact_end(2 * pi * frequency_hz, size, kept_modes(response))
            return abs(vibration_at(response, frequency_hz, end_point)[1] - exact) / abs(exact_end(0.0, size))
        end
        axial_mode_count(response) = count(k -> natural_omega(k) <= 2 * pi * response.modal.frequencies_hz[end] * (1 + 1e-3), 1:100)
        return (total=largest_error(_ -> typemax(Int)), mesh=largest_error(axial_mode_count))
    end
    mesh_errors = [error.mesh for error in errors]
    orders = [log(mesh_errors[n] / mesh_errors[n + 1]) / log(sizes_m[n] / sizes_m[n + 1]) for n in 1:2]
    @printf("SOLID3D_HARMONIC V1 bar total=%.2e,%.2e,%.2e mesh=%.2e,%.2e,%.2e observed_order=%.2f,%.2f\n",
            [error.total for error in errors]..., mesh_errors..., orders...)
    @test errors[3].total <= 1e-3
    @test all(>=(3), orders)

    # V2. 같은 막대에서 가장 큰 응력 (첫 공진의 고정한 끝). 허용 5e-3.
    pulled = solve_harmonic(bar_problem(sizes_m[3], force_n), range_hz; damping_ratio=DAMPING)
    stress_pa, stress_point, stress_hz = largest_vibration_stress(pulled)
    stress_error = stress_pa / abs(pulled_stress(2 * pi * stress_hz, force_n)) - 1
    @printf("SOLID3D_HARMONIC V2 stress error=%.2e at f/f1=%.4f x=%.3f\n", stress_error, stress_hz / first_hz, stress_point[1])
    @test abs(stress_error) <= 5e-3
    @test stress_hz ≈ first_hz rtol = 1e-3
    @test stress_point[1] < 0.01

    # V3. 구멍 뚫린 STEP 판의 끝을 z 방향 100 N으로 흔든다 (요소 3.5 mm). 기준: CalculiX C3D10, 모드 40개
    # (`benchmarks/calculix/solid3d_harmonic/`). 끝 가운데의 복소 변위 차이 / 기준 크기. 허용 5e-3.
    # 789 Hz는 첫 공진이라 고유 진동수 차이 0.03 %가 약 1/(2ζ)배로 커진다. 그 자리만 허용 2e-2이고, 크기 |u|는 5e-3이다.
    plate = shape_from_table(Dict{String, Any}("step" => joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")))
    mesh = solid_mesh(plate, 0.0035)
    face(x) = face_quadrature(mesh, FaceSelector(1, x))
    problem = SolidProblem(mesh, LinearElastic(E, 0.3; density_kg_m3=DENSITY); supports=[FixedSupport(face(-0.05), [1, 2, 3], (0.0, 0.0, 0.0))],
                           loads=[surface_load_from_force(face(0.05), (0.0, 0.0, 100.0))])
    response = solve_harmonic(problem, (1.0, 3000.0); damping_ratio=DAMPING)
    references = [(400.0, 4.813596e-5 - 1.287755e-6im), (789.0, 2.436364e-5 - 8.759713e-4im),
                  (1500.0, -1.231128e-5 - 4.036414e-7im), (2720.0, -1.837573e-6 - 8.034155e-8im)]
    values = [vibration_at(response, frequency_hz, (0.05, 0.0, 0.0))[3] for (frequency_hz, _) in references]
    differences = [abs(value - reference) / abs(reference) for (value, (_, reference)) in zip(values, references)]
    size_differences = [abs(abs(value) / abs(reference) - 1) for (value, (_, reference)) in zip(values, references)]
    listed(numbers) = join([@sprintf("%.2e", number) for number in numbers], ",")
    @printf("SOLID3D_HARMONIC V3 plate differences=%s size_differences=%s\n", listed(differences), listed(size_differences))
    @test all(<=(5e-3), differences[[1, 3, 4]])
    @test differences[2] <= 2e-2
    @test all(<=(5e-3), size_differences)

    # V4. V3의 판을 케이스 파일처럼 자동 요소로 푼다 (최대 응력 근처의 요소를 나눈다). 구멍 가장자리의 최대 응력 (한 주기의 최대)과 CalculiX의 차이. 허용 5e-2.
    # 요소 나누기는 수렴해야 하고, 그때의 허용은 1e-2다.
    table(; values...) = Dict{String, Any}(string(key) => value for (key, value) in values)
    result = run_solid3d_harmonic_case(NuriCore.Case("plate", "solid3d_harmonic", table(
        geometry=table(step=joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")), material=table(youngs_modulus=E, poisson_ratio=0.3, density=DENSITY),
        fixed=Any[table(faces=[1])], load=Any[table(axis="x", value=0.05, force=[0.0, 0.0, 100.0])],
        analysis=table(frequency_range=[100.0, 1500.0], damping_ratio=DAMPING))))
    check = result.stress_check
    stress_difference = check.stress_pa / 371.22e6 - 1
    @printf("SOLID3D_HARMONIC V4 plate stress=%.2f MPa difference=%.2e change=%.2e at (%.4f, %.4f, %.4f)\n",
            check.stress_pa / 1e6, stress_difference, check.change, check.point...)
    @test abs(stress_difference) <= 5e-2
    @test check.refinement.status == :converged && abs(stress_difference) <= 1e-2
    @test abs(check.point[1] + 0.0206) < 2e-3 && abs(check.point[2] - 0.013) < 1e-3
end

end
