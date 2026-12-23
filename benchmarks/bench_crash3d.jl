# 130~134. 충돌 해석: 각관이 벽에 부딪혀 접히는 문제, 구리 막대 (STEP)가 부딪혀 퍼지는 문제, 같은 막대 두 개의 정면 충돌, 점 용접을 바깥 솔버 OpenCourant로 푼다.
# OpenCourant는 저장소에 없다. 환경 변수 NURI_OPENCOURANT_PATH가 없으면 풀지 않고, 풀지 않았다고 적는다.
module Crash3DBenchmark

using NuriCore
using NuriCrash
using Printf
using Test

# 60 × 60 × 150 mm, 두께 1.5 mm, 40 kg, 10 m/s. 재료 σ = 300 MPa + 200 MPa ε^0.5.
function short_tube(element_size_m)
    material = PowerLawPlastic(density_kg_m3=7800, youngs_modulus_Pa=205e9, poisson_ratio=0.3,
                               yield_stress_Pa=300e6, hardening_coefficient_Pa=200e6, hardening_exponent=0.5)
    return box_tube_impact(width_m=0.06, height_m=0.06, length_m=0.15, thickness_m=0.0015, material=material,
                           mass_kg=40.0, speed_m_s=10.0, element_size_m=element_size_m, end_time_s=0.018)
end

@testset "130. 각관 충돌" begin
    if isempty(get(ENV, "NURI_OPENCOURANT_PATH", ""))
        println("CRASH3D not run: NURI_OPENCOURANT_PATH is not set (docs/crash.md)")
    else
        # C1. 빠른 회귀 시험 (약 1분): 요소 5 mm. 이 격자는 거칠다. 정확도가 아니라 연결이 그대로인지 본다.
        # 기준: 작업 130에서 같은 문제를 푼 값, 찌그러짐 55.61 mm (OpenCourant cb760c206e, 단정밀도).
        # 허용: 3 % (스레드 수, 정밀도, 솔버 판에 따라 접힘이 조금 달라진다).
        result = solve_crash(OpenCourant(precision="single"), short_tube(0.005))
        @printf("CRASH3D C1 short_tube crush_mm=%.2f mean_force_kN=%.2f energy_drift=%.2e run_s=%.0f\n",
                1e3 * result.crush_m, 1e-3 * result.mean_force_N, energy_drift(result.history), result.run_time_s)
        @test result.crush_m ≈ 55.61e-3 rtol = 0.03
        @test energy_drift(result.history) <= 0.01
        @test isempty(result.warnings)
        # 벽 충격량은 운동량 변화와 같아야 한다: J = (M + m) (v₀ + v_튐). 허용 1 %.
        history = result.history
        momentum_change = impact_mass(result.problem) * (10.0 - history.mass_velocity_m_s[end])
        @test history.wall_impulse_N_s[end] ≈ momentum_change rtol = 0.01
    end
end

@testset "131. STEP 구리 막대 충돌" begin
    if isempty(get(ENV, "NURI_OPENCOURANT_PATH", "")) || (Sys.which("gmsh") === nothing && !haskey(ENV, "NURI_GMSH_PATH"))
        println("CRASH3D C2 not run: it needs OpenCourant and Gmsh (docs/crash.md)")
    else
        # C2. 막대가 짧아진 길이 (약 2분). 기준: Abaqus Benchmarks 1.3.10 "Impact of a copper rod"의 표.
        # 육면체와 축대칭 요소 13.10~13.18 mm, 절점 10개 사면체 12.71 mm. 허용: 13.1 mm에서 3 %.
        root = joinpath(@__DIR__, "..")
        case = NuriCore.load_case(joinpath(root, "examples", "crash3d", "copper_rod_impact.toml"))
        problem = cd(() -> wall_impact_from_params(case.params), root)
        result = solve_crash(OpenCourant(), problem)
        @printf("CRASH3D C2 copper_rod shortening_mm=%.2f energy_drift=%.2e run_s=%.0f\n",
                1e3 * result.crush_m, energy_drift(result.history), result.run_time_s)
        @test !is_shell(only(problem.parts).mesh)
        @test result.crush_m ≈ 13.1e-3 rtol = 0.03
        @test energy_drift(result.history) <= 0.01
        # 단 질량이 없으므로 벽 충격량은 부품 전체의 운동량 변화다: J = m (v₀ − v). 허용 1 %.
        history = result.history
        momentum_change = impact_mass(problem) * (227.0 - history.mass_velocity_m_s[end])
        @test history.wall_impulse_N_s[end] ≈ momentum_change rtol = 0.01
    end
end

@testset "132. 구리 막대 두 개의 정면 충돌" begin
    if isempty(get(ENV, "NURI_OPENCOURANT_PATH", "")) || (Sys.which("gmsh") === nothing && !haskey(ENV, "NURI_GMSH_PATH"))
        println("CRASH3D C3 not run: it needs OpenCourant and Gmsh (docs/crash.md)")
    else
        # C3. 454 m/s로 날아온 막대가 서 있는 같은 막대에 부딪힌다 (약 6분). 두 막대의 가운데 면은 대칭면이므로
        # 각 막대는 227 m/s로 벽에 부딪힌 C2와 같다. 허용: 짧아진 길이 13.1 mm에서 7 %, 두 막대의 차이 3 %.
        root = joinpath(@__DIR__, "..")
        case = NuriCore.load_case(joinpath(root, "examples", "crash3d", "two_copper_rods.toml"))
        problem = cd(() -> wall_impact_from_params(case.params), root)
        history = solve_crash(OpenCourant(), problem).history
        shortening_mm = 1e3 .* vec(maximum(history.part_shortening_m; dims=1))
        absorbed_J = history.part_energy_J[end, :]
        @printf("CRASH3D C3 two_rods shortening_mm=%.2f,%.2f absorbed_J=%.1f,%.1f energy_drift=%.2e\n",
                shortening_mm..., absorbed_J..., energy_drift(history))
        @test all(value -> isapprox(value, 13.1; rtol=0.07), shortening_mm)
        @test shortening_mm[1] ≈ shortening_mm[2] rtol = 0.03
        @test absorbed_J[1] ≈ absorbed_J[2] rtol = 0.02
        @test sum(absorbed_J) ≈ history.internal_energy_J[end] rtol = 0.001
        @test energy_drift(history) <= 0.01
        # 벽이 없으므로 운동량이 보존된다: 전체 평균 속도는 454 / 2 m/s 그대로다. 허용 0.1 %.
        @test history.mass_velocity_m_s[end] ≈ 227.0 rtol = 0.001
    end
end

@testset "134. 점 용접의 힘" begin
    if isempty(get(ENV, "NURI_OPENCOURANT_PATH", "")) || (Sys.which("gmsh") === nothing && !haskey(ENV, "NURI_GMSH_PATH"))
        println("CRASH3D C4 not run: it needs OpenCourant and Gmsh (docs/crash.md)")
    else
        # C4. 겹친 두 판을 용접점 두 개가 잇는다. 마찰이 없으므로 위 판과 5 kg을 멈추는 힘은 용접점의 힘뿐이다:
        # ∫ ΣS dt = (M + m) (v₀ − v). 판이 휘기 전인 0.5 ms까지 본다. 허용 2 %.
        root = joinpath(@__DIR__, "..")
        params = NuriCore.load_case(joinpath(root, "examples", "crash3d", "spot_weld_lap.toml")).params
        problem = cd(() -> wall_impact_from_params(params), root)
        history = solve_crash(OpenCourant(threads=2), problem).history
        shear_N = vec(sum(history.weld_shear_N; dims=2))
        impulse_N_s = sum((shear_N[1:end-1] + shear_N[2:end]) ./ 2 .* diff(history.time_s))
        stopped_mass_kg = problem.mass_kg + 7800 * 0.04 * 0.1 * 0.0015
        momentum_change = stopped_mass_kg * (2.0 - history.mass_velocity_m_s[end])
        # 떨어지는 힘을 2 kN으로 정하면 그 힘에서 떨어진다. 허용 3 % (한 시간 간격 안에서 조금 넘을 수 있다).
        params["contact"][1]["shear_strength"] = 2000.0
        weak = solve_crash(OpenCourant(threads=2), cd(() -> wall_impact_from_params(params), root)).history
        @printf("CRASH3D C4 spot_welds impulse_Ns=%.3f momentum_Ns=%.3f weak_peak_kN=%.3f\n",
                impulse_N_s, momentum_change, 1e-3 * maximum(weak.weld_shear_N))
        @test impulse_N_s ≈ momentum_change rtol = 0.02
        @test all(history.weld_is_intact)
        @test !any(weak.weld_is_intact[end, :])
        @test maximum(weak.weld_shear_N) ≈ 2000 rtol = 0.03
        @test all(iszero, weak.weld_shear_N[end, :])
    end
end

end
