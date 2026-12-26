# 320a. 합성 표와 두 전기 포트를 TOML로 왕복하고 보간값, 초기 전하와 거절 조건을 확인한다.
module EquivalentCircuitExampleTests

using Test
using TOML
using NuriNetwork

include("SimscapeExamples.jl")
const Examples = SimscapeExamples

choice(name) = "setting.$name = $name (setting) [1]"

function test_battery(folder)
    # R1은 포트 이름이면서 분극 저항의 키다. 한쪽이 다른 쪽을 덮어쓰면 안 된다.
    open(joinpath(folder, basename(folder) * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### cell")
        println(io, "library: batt_lib/Cells/Battery Equivalent Circuit")
        println(io, "  L1: n1")
        println(io, "  R1: n2")
        println(io, "  R1: [40; 60; 80] [mOhm]")
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks["cell"]
    data = block.parameters
    data["ThermalModel"] = choice("TemperatureIndependent")
    data["RCPairs"] = choice("rc1")
    data["ExtrapolationMethod"] = choice("nearest")
    data["CurrentDependence"] = choice("Disabled")
    data["CurrentDirectionality"] = choice("Disabled")
    data["SelfDischargeResistor"] = choice("Disabled")
    data["HysteresisModel"] = choice("none")
    data["ReversibleHeatModel"] = choice("Disabled")
    data["CyclingAgingMethod"] = choice("disabled")
    data["CycleCalculationMethod"] = choice("EquivalentCycles")
    data["CalendarAgeCapacity"] = choice("Disabled")
    data["CalendarAgeResistance"] = choice("Disabled")
    data["CalendarAgingMethod"] = choice("equation")
    data["StorageVariable"] = choice("OCV")
    data["StorageTimeIntervals"] = "0 [d]"
    data["isExothermFaulted"] = "0 [1] (specify off, None)"
    data["stateOfCharge"] = "initial = 25 [%] (specify on, High)"
    data["BatteryCapacity"] = "capacity = 2.5 [A*hr]"
    data["SOCBreakpoints"] = "[0; 1] [1]"
    data["ResistanceSOCBreakpoints"] = "[0 0.5 1] [1]"
    data["OpenCircuitVoltage"] = "[3 4] [V]"
    data["R0"] = "[10 20 30] [mOhm]"
    data["Tau1"] = "[1 2 3] [s]"
    return netlist, block
end

function roundtrip(netlist, block)
    builder = Examples.CaseBuilder(netlist)
    placed = only(Examples.place_component(builder, block, Set{String}()))
    @test placed.nodes == ["n1", "n2"]
    @test isempty(placed.inputs)
    @test isempty(placed.outputs)
    @test isempty(builder.warnings)
    params = copy(placed.params)
    params["name"] = "cell"
    params["nodes"] = placed.nodes
    buffer = IOBuffer()
    TOML.print(buffer, params)
    return NuriNetwork.network_component_from_params(TOML.parse(String(take!(buffer))))
end

function check_battery(cell, temperature_K, expected_V, expected_r0, expected_r1, expected_tau)
    @test cell isa BatteryEquivalentCircuit
    @test cell.rc_pairs == 1
    @test cell.current_dependence == :disabled
    @test cell.extrapolation == :nearest
    @test !cell.hysteresis && !cell.entropic_heat && !cell.self_discharge
    @test NuriNetwork.battery_capacity_C(cell, temperature_K) ≈ 9000
    @test NuriNetwork.initial_states(cell) ≈ [2250.0, 0.0]
    for current_A in (-2.0, 2.0)
        voltage_V = NuriNetwork.battery_open_circuit_voltage(cell, 0.25, temperature_K, 0.0, current_A)
        @test voltage_V ≈ expected_V
        @test NuriNetwork.battery_resistance(cell, 0, 0.25, temperature_K, current_A) ≈ expected_r0
        resistance, tau = NuriNetwork.battery_resistance(cell, 1, 0.25, temperature_K, current_A)
        @test resistance ≈ expected_r1
        @test tau ≈ expected_tau
    end
end

@testset "320a 등가 회로 전지의 2단자 변환" begin
    mktempdir() do folder
        netlist, block = test_battery(folder)
        data = block.parameters
        cell = roundtrip(netlist, block)
        @test cell.thermal_model == :temperature_independent
        check_battery(cell, 270.0, 3.25, 0.015, 0.05, 1.5)
        check_battery(cell, 330.0, 3.25, 0.015, 0.05, 1.5)
        data["R1"] = "[1 2 3; 4 5 6] [Ohm]"
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)

        # 개방 전압은 2×3, 저항과 시정수는 3×2다. 온도 무관 모형의 표는 사용하지 않는다.
        data["ThermalModel"] = choice("ConstantTemperature")
        data["BatteryCapacity"] = "2.5 [hr*A]"
        data["SimulationTemperature"] = "10 [degC]"
        data["TemperatureBreakpoints"] = "[0 20 40] [degC]"
        data["ResistanceTemperatureBreakpoints"] = "[273.15; 313.15] [K]"
        data["OpenCircuitVoltageThermal"] = "[3000 3200 3400; 4000 4200 4400] [mV]"
        data["R0Thermal"] = "[10 18; 20 28; 30 38] [mOhm]"
        data["R1Thermal"] = "[40 48; 60 68; 80 88] [mOhm]"
        data["Tau1Thermal"] = "[1000 1800; 2000 2800; 3000 3800] [ms]"
        data["SelfDischargeR"] = "3 [kOhm]"
        cell = roundtrip(netlist, block)
        @test cell.thermal_model == :constant_temperature
        @test cell.simulation_temperature_K ≈ 283.15
        # SOC 보간 뒤 10 °C는 전압 표의 첫 온도 구간의 절반, 저항 표에서는 1/4이다.
        check_battery(cell, cell.simulation_temperature_K, 3.35, 0.017, 0.052, 1.7)

        for (key, invalid) in (
                "ThermalModel" => choice("LumpedThermalMass"), "ThermalModel" => choice("HeightDistributedMass"),
                "RCPairs" => choice("rc2"), "ExtrapolationMethod" => choice("linear"),
                "CurrentDependence" => choice("CurrentDirectionalityDependent"), "CurrentDirectionality" => choice("Enabled"),
                "HysteresisModel" => choice("oneStateModel"), "ReversibleHeatModel" => choice("Enabled"),
                "SelfDischargeResistor" => choice("Enabled"), "CyclingAgingMethod" => choice("tableN"),
                "CalendarAgeCapacity" => choice("Enabled"), "CalendarAgeResistance" => choice("Enabled"),
                "StorageTimeIntervals" => "1 [d]", "isExothermFaulted" => "1 [1] (specify off, None)",
                "stateOfCharge" => "0.25 [1] (specify on, Low)", "stateOfCharge" => "0.25 [1] (specify off, High)",
                "stateOfCharge" => "110 [%] (specify on, High)", "stateOfCharge" => "0.2 [V] (specify on, High)",
                "BatteryCapacity" => "2 [A]", "BatteryCapacity" => "-2 [A*hr]", "BatteryCapacity" => "[2 3] [A*hr]",
                "SimulationTemperature" => "5 [kg]", "SimulationTemperature" => "0 [K]",
                "TemperatureBreakpoints" => "[0 0 20] [degC]", "ResistanceTemperatureBreakpoints" => "[280 270] [K]",
                "ResistanceSOCBreakpoints" => "[0 2 4] [1]", "SOCBreakpoints" => "[0 1; 0 1] [1]",
                "OpenCircuitVoltageThermal" => "[3 4; 3 4; 3 4] [V]", "R1Thermal" => "[3 4 5; 4 5 6] [Ohm]",
                "R0Thermal" => "[1 2; 3 Inf; 4 5] [Ohm]", "R1Thermal" => "[1 2; 3 4; 5 6] [s]",
                "Tau1Thermal" => "[1 2; 0 3; 4 5] [s]", "Tau1Thermal" => "[1 2 3] [s]")
            saved = data[key]
            data[key] = invalid
            @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
            data[key] = saved
        end
        data["batteryVoltage"] = "3.4 [V] (specify on, High)"
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
        delete!(data, "batteryVoltage")
        data["OtherMethod"] = choice("other")
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
        delete!(data, "OtherMethod")
        push!(block.ports, "R2" => "n3")
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
        pop!(block.ports)
        delete!(data, "R1Thermal")
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
    end
end

end
