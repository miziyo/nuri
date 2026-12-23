# 작업 310y: Wind Turbine (Mechanical)의 표 보간, 토크 식, 야코비안, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "wind_turbine_fixtures.jl"))

@testset "310y Electrical Wind Turbine (Mechanical)" begin
    @testset "1. C_p 표" begin
        turbine = WindTurbineMechanical()
        # 문서 기본 표의 β = 0 행 값과 β = 90 행 (−0.01).
        @test wind_turbine_power_coefficient(turbine, 0, 8)[1] ≈ 0.5009
        @test wind_turbine_power_coefficient(turbine, 90, 8)[1] ≈ -0.01
        # 표 밖은 끝 값, λ 기울기 0.
        value, slope = wind_turbine_power_coefficient(turbine, 0, 20)
        @test value ≈ -0.1384
        @test slope == 0
        @test wind_turbine_power_coefficient(turbine, 0, 7)[2] ≈ (0.5009 - 0.3865) / 2
        @test_throws ArgumentError WindTurbineMechanical(; power_coefficients=zeros(2, 2))
        @test_throws ArgumentError WindTurbineMechanical(; tip_speed_ratios=[0, 2, 2, 4, 6, 8, 10, 12, 14])
    end

    @testset "2. 토크 식과 미분" begin
        turbine = WindTurbineMechanical(; radius_m=40)
        V = 12.0
        omega = 2.0
        torque, rate = wind_turbine_torque_N_m(turbine, V, 2.0, omega)
        V2 = V^2 + 1e-4
        power = 0.5 * wind_turbine_power_coefficient(turbine, 2.0, 40 * omega * V / V2)[1] * 1.225 * pi * 1600 * V2^1.5
        @test torque ≈ power / sqrt(omega^2 + 1e-4)
        step = 1e-6
        numeric = (wind_turbine_torque_N_m(turbine, V, 2.0, omega + step)[1] -
            wind_turbine_torque_N_m(turbine, V, 2.0, omega - step)[1]) / (2 * step)
        @test rate ≈ numeric rtol = 1e-6
        # 정지 축에서도 토크는 P/ω_thr로 유한하다. 예전 방식 (ω/(ω² + ω_thr²))은 0이다.
        @test wind_turbine_torque_N_m(turbine, V, 2.0, 0.0)[1] > 0
        ratio = WindTurbineMechanical(; radius_m=40, torque_smoothing=:ratio)
        @test wind_turbine_torque_N_m(ratio, V, 2.0, 0.0)[1] == 0
        @test wind_turbine_torque_N_m(ratio, V, 2.0, omega)[1] ≈ power * omega / (omega^2 + 1e-4)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "t", "type" => "wind_turbine_mechanical", "nodes" => ["r"],
            "radius_m" => 30, "include_inertia" => true, "inertia_kg_m2" => 5)
        turbine = NuriNetwork.network_component_from_params(params)
        @test turbine.radius_m == 30
        @test turbine.include_inertia
        @test NuriNetwork.component_states(turbine) == 1
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalWindTurbineFixtures.TURBINE_CASE_NAMES
            case = ElectricalWindTurbineFixtures.TURBINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalWindTurbineFixtures.turbine_reference_outputs(name, times_s)
            system = ElectricalWindTurbineFixtures.turbine_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalWindTurbineFixtures.turbine_relative_error(result.outputs["net"], reference) <= 7e-9
        end
    end
end
