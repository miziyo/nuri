# 230. 불규칙한 진동: NAFEMS 시험 5R (두꺼운 보, 격자 3개)과, 바닥이 흔들리는 판과 조립품의 CalculiX를 견준다.
module Solid3DRandomBenchmark

using NuriCore
using NuriGeometry
using NuriSolid3D
using Printf
using Test

const NOWHERE = (0.0, 0.0, 0.0)
const PLATE_FILE = joinpath(@__DIR__, "..", "examples", "step", "plate_hole.step")

# 10 × 2 × 2 m의 단순 지지한 보. 가운데에서 대칭이라 절반만 푼다. 고른 힘 10⁶ N/m의 세기가 1 /Hz다.
function solve_deep_beam(element_size_m)
    beam = Box((2.5, 0.0, 0.0), (5.0, 2.0, 2.0))
    mesh = solid_mesh(beam, element_size_m)
    face(name) = face_quadrature(mesh, bounding_face(beam, name))
    supports = [FixedSupport(face("x_min"), [2, 3], NOWHERE), FixedSupport(face("x_max"), [1], NOWHERE)]
    problem = SolidProblem(mesh, LinearElastic(200e9, 0.3; density_kg_m3=8000.0); supports=supports,
                           loads=[surface_load_from_pressure(face("z_max"), 2.5e5), surface_load_from_pressure(face("z_min"), -2.5e5)])
    response = random_response(solve_harmonic(problem, (20.0, 80.0); damping_ratio=0.02), NOWHERE, AccelerationSpectrum([20.0, 80.0], [1.0, 1.0]))
    peak_hz = response.unit_response.modal.frequencies_hz[1]
    moved = NuriSolid3D.vibrations_at_point(response.unit_response, [peak_hz], (5.0, 0.0, 0.0))[1][3]
    _, stress, rows, _ = NuriSolid3D.sample_random_stress(response, NuriSolid3D.random_sampler(response), (5.0, 0.0, 1.0), NOWHERE)
    return (peak_hz=peak_hz, displacement_mm2_hz=1e6 * abs2(moved), stress_mpa2_hz=NuriSolid3D.stress_density_at(response, rows, peak_hz) / 1e12,
            rms_mpa=NuriSolid3D.rms_stress(stress) / 1e6)
end

# 60 × 30 × 8 mm 판에 구멍 하나를 뚫은 부품.
function drilled_plate(name, start_m, hole_m, radius_m, youngs_pa, poisson, density)
    shapes = Any[Dict{String, Any}("type" => "box", "center" => [start_m + 0.03, 0.0, 0.004], "size" => [0.06, 0.03, 0.008]),
                 Dict{String, Any}("type" => "cylinder", "operation" => "difference", "center" => [hole_m, 0.0, 0.004], "axis" => [0.0, 0.0, 1.0], "radius" => radius_m, "length" => 0.02)]
    return Dict{String, Any}("name" => name, "geometry" => Dict{String, Any}("shapes" => shapes),
                             "material" => Dict{String, Any}("youngs_modulus" => youngs_pa, "poisson_ratio" => poisson, "density" => density))
end

function observed_order(values)
    coarse, middle, fine = values
    return log2(abs((coarse - middle) / (middle - fine)))
end

@testset "230. 불규칙한 진동" begin
    # V1. 기준 값은 두꺼운 보의 이론이다 (NAFEMS 시험 5R): 42.65 Hz, 180.90 mm²/Hz, 58516 (N/mm²)²/Hz.
    # Abaqus의 답은 42.66 Hz, 181.75, 56926이다. 허용: 진동수 1%, 변위 3%, 응력 5%, 관측 차수 1.5 이상.
    beams = solve_deep_beam.((1.0, 0.5, 0.25))
    orders = (displacement=observed_order([beam.displacement_mm2_hz for beam in beams]), stress=observed_order([beam.rms_mpa for beam in beams]))
    finest = beams[end]
    @printf("SOLID3D_RANDOM V1 NAFEMS 5R f=%.3f Hz displacement=%.2f mm²/Hz stress=%.0f MPa²/Hz observed_order=%.2f,%.2f\n",
            finest.peak_hz, finest.displacement_mm2_hz, finest.stress_mpa2_hz, orders...)
    @test finest.peak_hz ≈ 42.65 rtol = 0.01
    @test finest.displacement_mm2_hz ≈ 180.90 rtol = 0.03
    @test finest.stress_mpa2_hz ≈ 58516 rtol = 0.05
    @test all(>=(1.5), orders)

    # V2. 왼쪽 면을 고정한 판의 바닥을 (0, 0.6, 0.8) 방향으로 세기 1 (m/s²)²/Hz, 20~6000 Hz로 흔든다. 감쇠비 2%.
    # 기준: CalculiX 2.24, h = 1.2 mm (`calculix/solid3d_random/`). 허용: 변위 1%, 응력 2%, 봉우리 수 2%.
    result = run_solid3d_random_case(NuriCore.Case("plate", "solid3d_random", Dict{String, Any}(
        "geometry" => Dict{String, Any}("step" => PLATE_FILE),
        "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
        "mesh" => Dict{String, Any}("element_size" => 0.005, "stress_refinement" => true),
        "fixed" => Any[Dict{String, Any}("faces" => Any[1])],
        "base" => Dict{String, Any}("direction" => [0.0, 0.6, 0.8], "acceleration_spectrum" => Any[[20.0, 1.0], [6000.0, 1.0]]),
        "analysis" => Dict{String, Any}("damping_ratio" => 0.02),
        "point" => Any[Dict{String, Any}("name" => "tip", "position" => [0.05, 0.0, 0.0])])))
    moved_m, worst = result.points[1].displacement_rms_m, result.stress_check.highest
    errors = (displacement=moved_m[3] / 8.8700e-6 - 1, stress=NuriSolid3D.rms_stress(worst.stress) / 3.7928e6 - 1, peaks=NuriSolid3D.peak_rate(worst.stress.moments) / 2728.2 - 1)
    @printf("SOLID3D_RANDOM V2 plate vs CalculiX displacement=%.2e stress=%.2e peaks=%.2e at (%.4f, %.4f, %.4f)\n", errors..., worst.point...)
    @test abs(errors.displacement) <= 0.01
    @test abs(errors.stress) <= 0.02
    @test abs(errors.peaks) <= 0.02
    @test NuriSolid3D.norm(collect(worst.point) .* (1, 1, 0) .- [-0.0206, 0.0130, 0.0]) < 1e-3

    # V3. 강철 판과 알루미늄 판을 길이로 이은 조립품의 바닥을 같은 방향으로 20~3000 Hz에서 흔든다.
    # 기준: CalculiX 2.24, 구멍 둘레 0.35 mm (`calculix/solid3d_random_joined/`). 허용은 V2와 같다: 변위 1%, 강철 판의 응력 2%, 봉우리 수 2%.
    # 알루미늄 판의 응력은 3% (요소 나누기를 멈추는 한도). 최대 자리가 구멍이 아니라 재질이 다른 이음의 모서리일 수 있다 (구멍의 값과 거의 같다).
    joined = run_solid3d_random_case(NuriCore.Case("joined", "solid3d_random", Dict{String, Any}(
        "part" => Any[drilled_plate("steel", 0.0, 0.03, 0.005, 200e9, 0.3, 7800.0), drilled_plate("aluminium", 0.06, 0.08, 0.004, 70e9, 0.33, 2700.0)],
        "mesh" => Dict{String, Any}("element_size" => 0.005, "stress_refinement" => true),
        "fixed" => Any[Dict{String, Any}("part" => "steel", "face" => "x_min")],
        "base" => Dict{String, Any}("direction" => [0.0, 0.6, 0.8], "acceleration_spectrum" => Any[[20.0, 1.0], [3000.0, 1.0]]),
        "analysis" => Dict{String, Any}("damping_ratio" => 0.02),
        "point" => Any[Dict{String, Any}("name" => "tip", "position" => [0.12, 0.0, 0.004])])))
    moved_m = joined.points[1].displacement_rms_m
    steel, aluminium = (part.check.highest.stress for part in joined.parts)
    # 봉우리 수는 자리에 따라 가파르게 바뀐다 (구멍 표면을 따라 2 mm에 880~1360). 그래서 CalculiX의 최대 자리에서 견준다.
    root = NuriSolid3D.part_response(joined.response, 1)
    _, there, _, _ = NuriSolid3D.sample_random_stress(root, NuriSolid3D.random_sampler(root), (0.0298255, 0.00499695, 0.0), NOWHERE)
    errors = (y=moved_m[2] / 1.3771e-6 - 1, z=moved_m[3] / 1.3131e-5 - 1, steel=NuriSolid3D.rms_stress(steel) / 3.1714e6 - 1,
              peaks=NuriSolid3D.peak_rate(there.moments) / 1070.2 - 1, aluminium=NuriSolid3D.rms_stress(aluminium) / 0.99366e6 - 1)
    @printf("SOLID3D_RANDOM V3 joined plates vs CalculiX displacement=%.2e,%.2e steel stress=%.2e peaks=%.2e aluminium stress=%.2e\n", errors...)
    @test abs(errors.y) <= 0.01
    @test abs(errors.z) <= 0.01
    @test abs(errors.steel) <= 0.02
    @test abs(errors.peaks) <= 0.02
    @test abs(errors.aluminium) <= 0.03
end

end # module Solid3DRandomBenchmark
