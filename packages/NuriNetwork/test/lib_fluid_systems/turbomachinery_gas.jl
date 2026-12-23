# 작업 506 기체 터보 기계 (Compressor, Turbine, Fan, Positive-Displacement Compressor (G))의 매개변수, 지도 식,
# 야코비안, 회로망 정상 상태를 검증한다. Simscape 비교는 benchmarks/lib_fluid_systems/bench_turbomachinery_gas.jl에 있다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "turbomachinery_gas_fixtures.jl"))
using .TurbomachineryGasFixtures

# 국소 미지수 z = (p_A, T_A, p_B, T_B, ω_R, ω_C, 내부 7개)에서 해석 야코비안과 중심 차분을 비교한다.
function turbomachine_jacobian_mismatches(component, z)
    node_count = 6
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):N, 1:0, 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, Float64[], Float64[], 0.0), nothing)
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate_at(setindex!(copy(z), z[k] + h, k), residual_plus, scratch)
        evaluate_at(setindex!(copy(z), z[k] - h, k), residual_minus, scratch)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 시험점: 기체 포트 (p, T), 축 속도, 내부 (ṁ, Φ_A, Φ_B, ht_in, T_outA, T_outB, T_in).
function turbomachine_test_point(pressure_a, pressure_b, speed_rad_s, mass_flow)
    inlet_enthalpy = 420e3 + 1000 * (288.0 - 293.15)
    return [pressure_a, 288.0, pressure_b, 320.0, speed_rad_s, 0.0, mass_flow, mass_flow * inlet_enthalpy,
        -mass_flow * (inlet_enthalpy + 3e4), inlet_enthalpy, 288.1, 319.0, 287.7]
end

@testset "506. 기체 터보 기계" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError CompressorG(; design_pressure_ratio=1)
        @test_throws ArgumentError CompressorG(; efficiency_spec=:table)
        @test_throws ArgumentError CompressorG(; minimum_efficiency=0.9, maximum_efficiency=0.8)
        @test_throws ArgumentError TurbineG(; nominal_pressure_ratio=0.9)
        @test_throws ArgumentError TurbineG(; mechanical_efficiency=1.2)
        @test_throws ArgumentError FanG(; maximum_flow_rate_m3_s=0.1)
        @test_throws ArgumentError FanG(; orientation=2)
        @test_throws ArgumentError PositiveDisplacementCompressorG(; polytropic_exponent=1)
        @test_throws ArgumentError PositiveDisplacementCompressorG(; thermodynamic_model=:isothermal)
        @test_throws ArgumentError EjectorG(; primary_loss=0)
        @test_throws ArgumentError EjectorG(; nozzle_area_ratio=9)
    end

    @testset "2. 지도 식" begin
        compressor = CompressorG()
        # 속도선의 압력 꼴과 역식은 서로 역함수다 (초크 전 구간).
        for (speed, pressure) in ((1.0, 0.9), (0.9, 0.5), (0.8, 0.2), (1.02, 1.1))
            flow = compressor_map_flow(compressor, speed, pressure)
            @test compressor_map_pressure(compressor, speed, flow) ≈ pressure atol = 1e-12
        end
        # 최고 효율점 (m̃₀, p̃₀)에서 η = η_max (1 − C |X₀|^c), η_max = 0.887, C = 15, c = 3,
        # X₀ = p̃₀ / ((m̃₀ + 0.01)(m̃₀² + 0.01²)^((e − 2)/2)) − m̃₀, e = ln p̃₀ / ln m̃₀.
        best_flow = 30 / 33
        best_pressure = (7 - 1) / (7.5 - 1)
        exponent = log(best_pressure) / log(best_flow)
        best_offset = best_pressure / ((best_flow + 0.01) * (best_flow^2 + 0.01^2)^((exponent - 2) / 2)) - best_flow
        @test compressor_efficiency(compressor, best_flow, best_pressure) ≈ 0.887 * (1 - 15 * abs(best_offset)^3) atol = 1e-12
        @test compressor_efficiency(CompressorG(; efficiency_spec=:constant, efficiency=0.7), 0.5, 0.5) == 0.7

        # 터빈: 공칭 압력비에서 ṁ_c = ṁ_n (u_n² / (u_n² + ε²))^(1/4), 역류는 홀함수.
        turbine = TurbineG()
        @test turbine_corrected_flow(turbine, 2.0) ≈ 48 * (0.75^2 / (0.75^2 + 1e-6))^0.25 rtol = 1e-14
        @test turbine_corrected_flow(turbine, 1.0) == 0
        @test turbine_corrected_flow(turbine, 0.9) < 0

        # 팬: q_n에서 값과 기울기가 이어지고 q_m에서 0이다. P_ref 끝 값은 극한과 같다.
        fan = FanG()
        @test fan_reference_pressure(fan, 0.12) ≈ 5400 atol = 1e-9
        @test fan_reference_pressure(fan, 0.24) ≈ 0 atol = 1e-9
        @test fan_reference_pressure(fan, 0.0) == 6400
        h = 1e-7
        left_slope = (fan_reference_pressure(fan, 0.12) - fan_reference_pressure(fan, 0.12 - h)) / h
        right_slope = (fan_reference_pressure(fan, 0.12 + h) - fan_reference_pressure(fan, 0.12)) / h
        @test left_slope ≈ right_slope rtol = 1e-4
        @test fan_efficiency(fan, 0.12) ≈ 0.4 atol = 1e-14
        @test fan_reference_power(fan, 1e-9) ≈ fan_reference_power(fan, 0.0) rtol = 1e-6
        @test fan_reference_power(fan, 0.24 - 1e-9) ≈ fan_reference_power(fan, 0.24) rtol = 1e-6

        # 등엔트로피 전엔탈피 변화: 면적이 매우 크면 c_p T_1 (π^(R/c_p) − 1).
        gas = NuriNetwork.DEFAULT_GAS
        work = gas_isentropic_total_work(gas, 1e6, 1e6, 1e5, 3e5, 1.0, 300.0)
        @test work ≈ 1000 * 300 * (3^0.287 - 1) rtol = 1e-12
    end

    @testset "3. 해석 야코비안" begin
        machines = (
            CompressorG(),
            CompressorG(; efficiency_spec=:constant),
            TurbineG(),
            FanG(),
            PositiveDisplacementCompressorG(),
            PositiveDisplacementCompressorG(; thermodynamic_model=:isentropic))
        points = (
            turbomachine_test_point(1e5, 7e5, 1000.0, 30.0),
            turbomachine_test_point(1e5, 7e5, 1000.0, 30.0),
            turbomachine_test_point(2e5, 1e5, 1000.0, 90.0),
            turbomachine_test_point(101325.0, 106000.0, 300.0, 0.12),
            turbomachine_test_point(101325.0, 5e5, 100.0, 2.5e-3),
            turbomachine_test_point(101325.0, 5e5, 100.0, 2.5e-3))
        for (machine, z) in zip(machines, points)
            @test isempty(turbomachine_jacobian_mismatches(machine, z))
        end
        # 이젝터: 절점 (p_A, T_A, p_B, T_B, p_S, T_S), 내부 10개. 아임계 모드 (p_B > p_d*)와 임계 모드 두 점.
        enthalpy = 420e3
        for outlet_pressure in (140000.0, 101325.0)
            z = [3e5, 293.0, outlet_pressure, 293.5, 101325.0, 292.5, 0.069, 0.04, 95000.0, 0.069 * enthalpy,
                -0.109 * enthalpy, 0.04 * enthalpy, enthalpy, 293.1, 293.2, 293.3]
            @test isempty(turbomachine_jacobian_mismatches(EjectorG(), z))
        end
    end

    @testset "3b. 이젝터 식" begin
        ejector = EjectorG()
        gas = ejector.gas
        gamma = 1000 / (1000 - 287)
        critical = (2 / (gamma + 1))^(gamma / (gamma - 1))
        # 막힌 1차 유량 ṁ = S √η ψ(B_c) g(1 − r), g(x) = (x² / (x² + 1e-6))^(1/4) (r는 자르기 전 p_m / p_A).
        density = 3e5 / (287 * 293.15)
        flux = sqrt(2 * gamma / (gamma - 1) * 3e5 * density * (critical^(2 / gamma) - critical^((gamma + 1) / gamma)))
        smoothing(x) = (x^2 / (x^2 + 1e-6))^(1 / 4)
        for ratio in (0.3, 0.5)
            primary, _, _ = ejector_flows(ejector, 3e5, 293.15, 101325.0, 293.15, ratio * 3e5)
            @test primary ≈ 1e-4 * sqrt(0.95) * flux * smoothing(1 - ratio) rtol = 1e-12
        end
        # 2차 역류 (p_m > p_S): p_up = p_m, r = p_S / p_m, 밀도는 S 쪽, 면적 (AR_m − AR_n) S_pt.
        mixing = 1.2 * 101325
        _, reverse_flow, _ = ejector_flows(ejector, 3e5, 293.15, 101325.0, 293.15, mixing)
        reverse_ratio = 101325 / mixing
        reverse_flux = sqrt(2 * gamma / (gamma - 1) * mixing * 101325 / (287 * 293.15) *
            (reverse_ratio^(2 / gamma) - reverse_ratio^((gamma + 1) / gamma)))
        @test reverse_flow ≈ -5e-4 * sqrt(0.85) * reverse_flux * smoothing(1 - reverse_ratio) rtol = 1e-12
        # p_m = p_S이면 2차 유량 0.
        _, secondary, _ = ejector_flows(ejector, 3e5, 293.15, 101325.0, 293.15, 101325.0)
        @test abs(secondary) < 1e-15
    end

    @testset "4. 회로망 정상 상태" begin
        # 터빈: ω ≫ ω₀이면 축 일률 τ ω = η_mech P_fluid, P_fluid = ṁ η Δh_t,s.
        result = turbine_sweep_point(10000, 2.0, 288.15)
        @test result.mass_flow_kg_s ≈ 96.1098237386552 rtol = 1e-6
        @test result.torque_N_m < 0
        # 압축기 설계점 부근: π는 설계 압력비 근처, 토크는 축을 막는 쪽 (양수).
        compressor = compressor_sweep_point(10000, 33.0)
        @test 7.0 < compressor.pressure_b_Pa / 101325 < 8.0
        @test compressor.torque_N_m > 0
        # 팬: 유량 0에서 Δp = x² Δp_max, x = (1 + √(1 + 0.01²))/2.
        fan = fan_sweep_point(3000, 0.0)
        speed_ratio = (1 + sqrt(1 + 1e-4)) / 2
        @test fan.pressure_b_Pa - 101325 ≈ speed_ratio^2 * 6400 rtol = 1e-9
    end
end
