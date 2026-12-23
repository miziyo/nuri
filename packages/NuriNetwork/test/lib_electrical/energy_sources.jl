# 작업 302b: Solar Cell과 Battery의 식, 매개변수 유도, 등록을 검증한다.

@testset "302b Electrical Solar Cell·Battery" begin
    thermal_V = 1.3806503e-23 * 298.15 / 1.602176e-19

    @testset "1. Solar Cell" begin
        cell = SolarCell()
        # s/c 매개변수: V_oc에서 전류 0, 단락 (v_d = 0)에서 I_sc.
        @test abs(solar_cell_current_A(cell, 0.6, 1000.0)[1]) < 1e-12
        @test solar_cell_current_A(cell, 0.0, 1000.0)[1] ≈ 7.34
        @test solar_cell_current_A(cell, 0.0, 500.0)[1] ≈ 3.67
        @test cell.saturation_current_A ≈ 7.34 / expm1(0.6 / (1.5 * thermal_V))
        eight = SolarCell(; parameterization=:eight_parameter, second_saturation_current_A=1e-7,
            parallel_resistance_Ohm=20)
        current_A, slope = solar_cell_current_A(eight, 0.4, 900.0)
        @test slope ≈ (solar_cell_current_A(eight, 0.4 + 1e-8, 900.0)[1] - current_A) / 1e-8 rtol = 1e-5
        # 온도 보정: TIPH1로 광전류가 바뀐다.
        warm = SolarCell(; parameterization=:five_parameter, TIPH1=1e-3, simulation_temperature_K=308.15)
        @test warm.photo_current_A ≈ 7.34 * 1.01
        @test_throws ArgumentError SolarCell(; parameterization=:table)
        @test_throws ArgumentError SolarCell(; series_cells=0)
    end

    @testset "2. Battery" begin
        infinite = EEBattery()
        @test component_states(infinite) == 0
        @test battery_open_circuit_voltage_V(infinite, 0.0) == 12
        finite = EEBattery(; capacity=:finite, rc_resistances_Ohm=[0.01, 0.02], rc_time_constants_s=[1.0, 2.0],
            expose_charge=true)
        @test component_states(finite) == 3
        @test component_outputs(finite) == 1
        @test initial_states(finite) == [50 * 3600, 0.0, 0.0]
        @test battery_open_circuit_voltage_V(finite, 25 * 3600) ≈ 11.5
        @test battery_open_circuit_voltage_V(finite, 50 * 3600) ≈ 12
        @test battery_open_circuit_voltage_V(finite, 0.0) == 0
        @test finite.rc_capacitances_F ≈ [100.0, 100.0]
        @test_throws ArgumentError EEBattery(; capacity=:finite, charge_AH1=60)
        @test_throws ArgumentError EEBattery(; expose_charge=true)
        @test_throws ArgumentError EEBattery(; rc_resistances_Ohm=[1.0], rc_time_constants_s=Float64[])
        @test_throws ArgumentError EEBattery(; self_discharge_location=:cell)
        # 자가 방전은 내부 전원 양단 (Simscape): 단자를 열어 두어도 dq/dt = −V_oc/R₂로 전하가 준다.
        battery = EEBattery(; capacity=:finite, self_discharge=true, self_discharge_resistance_Ohm=2000,
            expose_charge=true)
        network = PhysicalNetwork()
        add_component!(network, "battery", battery, "p", "ground")
        add_component!(network, "voltage", VoltageSensor(), "p", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        outputs = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-8);
            t_end=3600.0, n_steps=4).outputs["net"]
        @test 50 * 3600 - outputs[1, end] ≈ 12 * 3600 / 2000 rtol = 1e-3
        # 열린 단자 전압은 V_oc다 (단자 사이 저항이 없다).
        @test outputs[2, end] ≈ battery_open_circuit_voltage_V(battery, outputs[1, end]) rtol = 1e-9
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "solar_cell", "nodes" => ["p", "ground"],
            "parameterization" => "five_parameter", "Is" => 1e-9)
        @test NuriNetwork.network_component_from_params(params).saturation_current_A ≈ 1e-9
        battery = Dict{String, Any}("name" => "b", "type" => "battery_electrical", "nodes" => ["p", "ground"],
            "capacity" => "finite", "AH" => 10, "AH1" => 5, "V1" => 11.8)
        @test NuriNetwork.network_component_from_params(battery).capacity_C == 36000
    end
end
