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

    @testset "5. 선택한 측정 출력과 발열의 부호" begin
        plain = BatteryEquivalentCircuit()
        @test component_outputs(plain) == 0
        @test isempty(NuriNetwork.state_output_range(plain))
        @test_throws ArgumentError BatteryEquivalentCircuit(; expose_measurements="on")
        for count in 0:3
            cell = BatteryEquivalentCircuit(; rc_pairs=count, expose_measurements=true)
            @test component_outputs(cell) == 9 + count
            @test NuriNetwork.state_output_range(cell) == 1:(3 + count)
        end

        # 각 RC가 처음부터 정상 전압이면 dT/dt = [I²(R₀+R₁)+gT_a−(g−Iα)T]/C_th이다.
        # 방전 중에는 가역 열 때문에 전체 열이 음수가 될 수도 있다.
        for current_A in (-4.0, 4.0)
            cell = BatteryEquivalentCircuit(; thermal_model=:lumped, expose_measurements=true, rc_pairs=1,
                capacity_Ah=10, initial_soc=0.5, initial_temperature_K=300, thermal_mass_J_K=100,
                series_resistance_Ohm=fill(0.01, 7, 3), open_circuit_voltage_V=fill(3.6, 7, 3),
                rc_resistances_Ohm=fill(0.02, 7, 3), initial_rc_voltages_V=[current_A * 0.02],
                entropic_heat=true, entropic_coefficient_V_K=0.0005)
            network = PhysicalNetwork()
            add_component!(network, "cell", cell, "p", "ground", "h")
            add_component!(network, "cooling", ConvectiveHeatTransfer(; area_m2=1, coefficient_W_m2_K=0.25),
                "h", "a")
            add_component!(network, "ambient", TemperatureSource(; temperature_K=290), "a")
            add_component!(network, "source", ControlledCurrentSource(), "p", "ground")
            add_component!(network, "meter", VoltageSensor(), "p", "ground")
            system = BlockSystem()
            add_block!(system, "input", Constant(current_A))
            add_block!(system, "net", NetworkBlock(network))
            connect!(system, ("input", 1), ("net", 1))
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=60.0, n_steps=12)
            outputs = result.outputs["net"]
            @test size(outputs) == (13, 13)
            @test NuriNetwork.state_output_range(cell) == 1:4
            irreversible_W = current_A^2 * 0.03
            effective_W_K = 0.25 - current_A * 0.0005
            equilibrium_K = (irreversible_W + 0.25 * 290) / effective_W_K
            for (i, t) in enumerate(result.t)
                temperature_K = equilibrium_K + (300 - equilibrium_K) * exp(-t * effective_W_K / 100)
                charge_C = 18000 + t * current_A
                reversible_W = current_A * 0.0005 * temperature_K
                heat_in_W = 0.25 * (290 - temperature_K)
                total_W = irreversible_W + reversible_W
                voltage_V = 3.6 + 0.03 * current_A
                @test outputs[1, i] ≈ charge_C / 36000
                @test outputs[2, i] ≈ temperature_K atol=1e-8
                @test outputs[3, i] ≈ charge_C
                @test outputs[4, i] ≈ 0.02 * current_A
                @test outputs[5, i] ≈ current_A
                @test outputs[6, i] ≈ voltage_V
                @test outputs[7, i] ≈ 3.6
                @test outputs[8, i] ≈ irreversible_W
                @test outputs[9, i] ≈ reversible_W
                @test outputs[10, i] ≈ total_W
                @test outputs[11, i] ≈ heat_in_W
                @test outputs[12, i] ≈ total_W + heat_in_W
                @test outputs[13, i] ≈ voltage_V
            end
        end
    end
end
