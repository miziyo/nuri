# 작업 320a: Battery Equivalent Circuit (Simscape Battery)의 표 조회, 식, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "battery_equivalent_circuit_fixtures.jl"))

@testset "320a Battery Equivalent Circuit" begin
    @testset "1. 표 조회" begin
        socs = [0.0, 0.5, 1.0]
        temperatures = [273.0, 323.0]
        table = battery_table([1.0 3.0; 2.0 4.0; 3.0 5.0], socs, temperatures, nothing, :test)
        # 이중 선형: SOC 0.25, T 298 → 행 보간 1.5, 3.5 → 열 중간 2.5.
        @test battery_lookup(table, 0.25, 298.0, 0.0, :nearest) ≈ 2.5
        # nearest는 끝 값, linear는 끝 구간 직선.
        @test battery_lookup(table, 1.2, 273.0, 0.0, :nearest) ≈ 3.0
        @test battery_lookup(table, 1.2, 273.0, 0.0, :linear) ≈ 3.4
        # 바닥은 표 최솟값 × 1e−5.
        floor_table = battery_table([1.0, 0.5, 0.1], socs, nothing, nothing, :test)
        @test battery_lookup(floor_table, 1.5, 0.0, 0.0, :linear) ≈ 1e-6
        @test_throws ArgumentError battery_table([1.0, 2.0], socs, nothing, nothing, :test)
        @test_throws ArgumentError battery_table([1.0, -2.0, 1.0], socs, nothing, nothing, :test)
    end

    @testset "2. 식과 검사" begin
        battery = BatteryEquivalentCircuit()
        # 기본: 일정 온도 298.15 K, SOC 1에서 OCV = interp(293→4.19, 313→4.19).
        @test battery_open_circuit_voltage(battery, 1.0, 298.15, 0.0, 1.0) ≈ 4.19
        @test battery_capacity_C(battery, 298.15) ≈ 27 * 3600
        @test initial_states(battery) ≈ [27 * 3600.0]
        @test length(port_domains(battery)) == 2
        lumped = BatteryEquivalentCircuit(; thermal_model=:lumped, rc_pairs=2, hysteresis=true)
        @test length(port_domains(lumped)) == 3
        @test component_states(lumped) == 5
        # 방향 R₀: I ≥ 0이면 충전 표.
        directional = BatteryEquivalentCircuit(; thermal_model=:temperature_independent,
            current_dependence=:directional, charge_series_resistance_Ohm=fill(0.02, 7),
            discharge_series_resistance_Ohm=fill(0.01, 7))
        @test battery_resistance(directional, 0, 0.5, 298.15, 0.0) ≈ 0.02
        @test battery_resistance(directional, 0, 0.5, 298.15, -1.0) ≈ 0.01
        # 발열: I² R₀ (RC·자가 방전 없음).
        simple = BatteryEquivalentCircuit(; thermal_model=:temperature_independent)
        @test battery_heat_generation_W(simple, 10.0, 0.5, 298.15, 3.7, Float64[]) ≈ 100 * 0.0082
        @test_throws ArgumentError BatteryEquivalentCircuit(; thermal_model=:height)
        @test_throws ArgumentError BatteryEquivalentCircuit(; rc_pairs=4)
        @test_throws ArgumentError BatteryEquivalentCircuit(; extrapolation=:error)
        @test_throws ArgumentError BatteryEquivalentCircuit(; capacity_Ah=[27, 28])
        @test_throws ArgumentError BatteryEquivalentCircuit(; hysteresis=true, initial_hysteresis=2)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "b", "type" => "battery_equivalent_circuit", "nodes" => ["p", "n", "h"],
            "ThermalModel" => "lumped", "RCPairs" => 1, "BatteryCapacity" => 10, "T0" => 300,
            "R" => [[0.001, 0.001, 0.001], [0.001, 0.001, 0.001], [0.001, 0.001, 0.001], [0.001, 0.001, 0.001],
                [0.001, 0.001, 0.001], [0.001, 0.001, 0.001], [0.001, 0.001, 0.001]])
        component = NuriNetwork.network_component_from_params(params)
        @test component.thermal_model == :lumped
        @test battery_capacity_C(component, 300.0) ≈ 36000
        @test initial_states(component)[end] == 300
        @test battery_resistance(component, 1, 0.5, 300.0, 0.0)[1] ≈ 0.001
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalBatteryEquivalentCircuitFixtures.BEC_CASE_NAMES
            case = ElectricalBatteryEquivalentCircuitFixtures.BEC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalBatteryEquivalentCircuitFixtures.bec_reference_outputs(name, times_s)
            system = ElectricalBatteryEquivalentCircuitFixtures.bec_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalBatteryEquivalentCircuitFixtures.bec_relative_error(outputs, reference) <= 2e-8
        end
    end
end
