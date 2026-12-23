# 작업 300: Simscape Electrical 수동 소자의 포트, 상태, 매개변수 검사, 식, 케이스 파일 경로를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "passives_fixtures.jl"))
using .ElectricalPassivesFixtures: passive_case_system

@testset "300 Electrical 수동 소자" begin
    @testset "1. 포트, 상태, 입력" begin
        two = (Electrical, Electrical)
        # 부품, 포트 분야, 상태 수, 입력 수, 선형 여부.
        components = (
            (VariableCapacitor(), two, 1, 1, true),
            (VariableInductor(), two, 1, 1, true),
            (Potentiometer(), (Electrical, Electrical, Electrical), 0, 1, false),
            (ConstantCurrentLoad(), two, 0, 0, false),
            (ConstantPowerLoad(), two, 0, 0, false),
            (Varistor(), two, 0, 0, false),
            (IncandescentLamp(), two, 1, 0, false),
        )
        for (component, domains, states, inputs, linear) in components
            @test port_domains(component) == domains
            @test component_states(component) == states
            @test component_inputs(component) == inputs
            @test is_linear(component) == linear
        end
        @test initial_states(VariableCapacitor(; initial_charge_C=2e-6)) == [2e-6]
        @test initial_states(VariableInductor(; initial_flux_Wb=0.1)) == [0.1]
        @test initial_states(IncandescentLamp(; initial_temperature_K=400)) == [400.0]
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError VariableCapacitor(; minimum_capacitance_F=0)
        @test_throws ArgumentError VariableCapacitor(; series_resistance_Ohm=-1)
        @test_throws ArgumentError VariableInductor(; parallel_conductance_S=NaN)
        @test_throws ArgumentError Potentiometer(; minimum_resistance_Ohm=0)
        @test_throws ArgumentError ConstantCurrentLoad(; minimum_voltage_V=0)
        @test_throws ArgumentError ConstantPowerLoad(; power_W=-1)
        @test_throws ArgumentError Varistor(; model=:exponential)
        @test_throws ArgumentError Varistor(; exponent=0.5)
        @test_throws ArgumentError IncandescentLamp(; cold_resistance_Ohm=20, rated_voltage_V=12, rated_current_A=1)
    end

    @testset "3. 전류 식과 연속성" begin
        # 정전류 부하: V_min에서 두 식이 이어진다.
        current_load = ConstantCurrentLoad(; current_A=2, minimum_voltage_V=4)
        @test load_current(current_load, 5.0) == (2.0, 0.0)
        @test load_current(current_load, 2.0) == (1.0, 0.5)
        @test load_current(current_load, 4.0)[1] == 2.0
        # 정전력 부하: P/v와 P v / V_min².
        power_load = ConstantPowerLoad(; power_W=8, minimum_voltage_V=2)
        @test load_current(power_load, 4.0) == (2.0, -0.5)
        @test load_current(power_load, 1.0) == (2.0, 2.0)
        @test load_current(power_load, 2.0)[1] ≈ 4.0
        # 구간 선형 바리스터는 홀함수다.
        varistor = Varistor(; clamping_voltage_V=5, off_resistance_Ohm=1e3, on_resistance_Ohm=2)
        @test load_current(varistor, 7.0) == (5e-3 + 1.0, 0.5)
        @test load_current(varistor, -7.0) == (-(5e-3 + 1.0), 0.5)
        @test load_current(varistor, 3.0) == (3e-3, 1e-3)
        # 거듭제곱 바리스터의 기울기는 중심 차분과 맞는다.
        power_varistor = Varistor(; model=:power_law, reference_current_A=1e-3, reference_voltage_V=10, exponent=8)
        step_V = 1e-6
        slope_S = (load_current(power_varistor, 12.0 + step_V)[1] - load_current(power_varistor, 12.0 - step_V)[1]) /
            (2 * step_V)
        @test isapprox(load_current(power_varistor, 12.0)[2], slope_S; rtol=1e-6)
        # 퍼텐쇼미터 (기본, Simscape): R₁ = R_min + x (R − 2 R_min), x는 [0, 1]로 자른다.
        pot = Potentiometer(; resistance_Ohm=100, minimum_resistance_Ohm=1)
        @test potentiometer_resistances(pot, 0.25) == (25.5, 74.5)
        @test potentiometer_resistances(pot, 1.5) == (99.0, 1.0)
        @test potentiometer_resistances(pot, -0.5) == (1.0, 99.0)
        # 예전 방식: 끝에서 R_min으로 자른다.
        clipped = Potentiometer(; resistance_Ohm=100, minimum_resistance_Ohm=1, additive_minimum=false)
        @test potentiometer_resistances(clipped, 0.25) == (25.0, 75.0)
        @test potentiometer_resistances(clipped, 1.5) == (100.0, 1.0)
        @test potentiometer_resistances(clipped, -0.5) == (1.0, 100.0)
        # 백열등: 정격점에서 R(T_r) = V_r / I_r이고 열 균형이 0이다.
        lamp = IncandescentLamp(; cold_resistance_Ohm=1.2, rated_voltage_V=12, rated_current_A=1,
            temperature_coefficient_1_K=4.5e-3, ambient_temperature_K=300, time_constant_s=0.1)
        rated_temperature_K = 300 + (10 - 1) / 4.5e-3
        @test lamp_resistance_Ohm(lamp, rated_temperature_K) ≈ 12.0
        @test lamp.thermal_resistance_K_W ≈ (rated_temperature_K - 300) / 12
        @test lamp.heat_capacity_J_K * lamp.thermal_resistance_K_W ≈ 0.1
    end

    @testset "4. 케이스 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "lib_electrical", "potentiometer_ramp.toml")
        system = passive_case_system("P3")
        method = ElectricalPassivesFixtures.BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        expected = simulate(system, method; t_end=1.0, n_steps=100)
        @test run_case(load_case(example_path)) == expected

        params = Dict{String, Any}("name" => "lamp", "type" => "incandescent_lamp", "nodes" => ["a", "ground"],
            "R0" => 1.2, "Vr" => 12.0, "Ir" => 1.0, "tau" => 0.2)
        lamp = NuriNetwork.network_component_from_params(params)
        @test lamp isa IncandescentLamp
        varistor_params = Dict{String, Any}("name" => "v", "type" => "varistor", "nodes" => ["a", "ground"],
            "model" => "power_law", "alpha" => 12.0)
        @test NuriNetwork.network_component_from_params(varistor_params).model === :power_law
        bad_params = Dict{String, Any}("name" => "v", "type" => "varistor", "nodes" => ["a", "ground"], "model" => 1)
        @test_throws ArgumentError NuriNetwork.network_component_from_params(bad_params)
    end
end
