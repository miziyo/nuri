# 작업 310j: Battery (Table-Based)의 식, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "table_battery_fixtures.jl"))

@testset "310j Electrical Battery (Table-Based)" begin
    @testset "1. 표 보간과 검사" begin
        battery = TableBattery()
        # SOC 점 위에서는 표 값, 사이에서는 선형 보간.
        @test table_battery_value(battery, battery.open_circuit_voltages_V, 0.5) ≈ 3.7127
        @test table_battery_value(battery, battery.open_circuit_voltages_V, 0.625) ≈ (3.7127 + 3.9259) / 2
        # 가까운 값 보외는 끝 값, 선형 보외는 끝 구간 직선.
        @test table_battery_value(battery, battery.open_circuit_voltages_V, 1.2) ≈ 4.1928
        linear = TableBattery(; extrapolation=:linear)
        @test table_battery_value(linear, linear.open_circuit_voltages_V, 1.1) ≈ 4.1928 + (4.1928 - 4.0777)
        @test battery.capacity_C ≈ 27 * 3600
        @test initial_states(battery) == [27 * 3600.0]
        # 방향 R₀: 방전 (i > 0)은 방전 표, 충전은 충전 표.
        directional = TableBattery(; directional=true, charge_resistances_Ohm=fill(0.02, 7),
            discharge_resistances_Ohm=fill(0.01, 7))
        @test table_battery_series_resistance_Ohm(directional, 0.5, 1.0) ≈ 0.01
        @test table_battery_series_resistance_Ohm(directional, 0.5, -1.0) ≈ 0.02
        # 온도 표는 모의 온도에서 온도 방향으로 보간한다.
        heated = TableBattery(; temperatures_K=[273, 323], temperature_K=298,
            open_circuit_voltages_V=hcat(fill(3.0, 7), fill(4.0, 7)))
        @test heated.open_circuit_voltages_V ≈ fill(3.5, 7)
        two_rc = TableBattery(; rc_resistances_Ohm=[fill(0.001, 7), fill(0.002, 7)],
            rc_time_constants_s=[fill(10, 7), fill(100, 7)], initial_soc=0.5)
        @test component_states(two_rc) == 3
        @test initial_states(two_rc) ≈ [0.5 * 27 * 3600, 0, 0]
        @test_throws ArgumentError TableBattery(; extrapolation=:error)
        @test_throws ArgumentError TableBattery(; soc_points=[0, 0.5, 0.4, 0.6, 0.7, 0.8, 1])
        @test_throws ArgumentError TableBattery(; series_resistances_Ohm=[0.01, 0.01])
        @test_throws ArgumentError TableBattery(; directional=true)
        @test_throws ArgumentError TableBattery(; rc_resistances_Ohm=[fill(0.001, 7)])
        @test_throws ArgumentError TableBattery(; rc_resistances_Ohm=[fill(0.0, 7)], rc_time_constants_s=[fill(1, 7)])
        @test_throws ArgumentError TableBattery(; temperatures_K=[273, 323], open_circuit_voltages_V=fill(3.7, 7, 3))
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "b", "type" => "table_battery", "nodes" => ["p", "n"], "AH" => 10,
            "extrapolation" => "linear", "R_rc" => [fill(0.001, 7)], "tau_rc" => [fill(20.0, 7)], "SOC0" => 0.8,
            "expose_soc" => true)
        component = NuriNetwork.network_component_from_params(params)
        @test component.capacity_C ≈ 36000
        @test component.extrapolation == :linear
        @test component_states(component) == 2
        @test component_outputs(component) == 1
        @test initial_states(component)[1] ≈ 0.8 * 36000
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalTableBatteryFixtures.TABLE_BATTERY_CASE_NAMES
            case = ElectricalTableBatteryFixtures.TABLE_BATTERY_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTableBatteryFixtures.table_battery_reference_outputs(name, times_s)
            system = ElectricalTableBatteryFixtures.table_battery_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalTableBatteryFixtures.table_battery_relative_error(outputs, reference) <= 1e-8
        end
    end
end
