# 배터리 등가회로의 측정 신호와 단위를 비공개 입력 없이 확인한다.
function test_equivalent_cell(folder)
    model = basename(folder)
    path = "$model/unit"
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### $path")
        println(io, "library: batt_lib/Cells/Battery Equivalent Circuit")
        println(io, "  L1: n1")
        println(io, "  R1: n2")
        println(io, "  R2: n3")
        println(io, "### $model/measure")
        println(io, "type: SimscapeProbe")
        println(io, "  ProbeTarget: $path")
        println(io, "  ProbeVariables: stateOfCharge,batteryVoltage,power_dissipated,reversibleHeat")
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks[path]
    data = block.parameters
    data["CyclingAgingMethod"] = choice("disabled")
    data["CalendarAgeResistance"] = choice("Disabled")
    data["CalendarAgeCapacity"] = choice("Disabled")
    data["HysteresisModel"] = choice("none")
    data["ThermalModel"] = choice("LumpedThermalMass")
    data["CurrentDependence"] = choice("CurrentDirectionalityDependent")
    data["SelfDischargeResistor"] = choice("Disabled")
    data["RCPairs"] = choice("rc1")
    data["ReversibleHeatModel"] = "2 [1]"
    data["ExtrapolationMethod"] = choice("linear")
    data["BatteryCapacity"] = "2 [A*hr]"
    data["BatteryThermalMass"] = "200 [J/K]"
    data["SOCBreakpoints"] = "[0 0.5 1] [1]"
    data["TemperatureBreakpoints"] = "[280 320] [K]"
    data["ResistanceSOCBreakpoints"] = "[0 1] [1]"
    data["ResistanceTemperatureBreakpoints"] = "[280; 300; 320] [K]"
    data["OpenCircuitVoltageThermal"] = "[3000 3100; 3500 3600; 4000 4100] [mV]"
    data["ChargeR0Thermal"] = "[0.1 0.2 0.3; 0.2 0.3 0.4] [Ohm]"
    data["DischargeR0Thermal"] = "[0.05 0.10 0.15; 0.10 0.15 0.20] [Ohm]"
    data["ChargeR1Thermal"] = "[0.01 0.02 0.03; 0.02 0.03 0.04] [Ohm]"
    data["DischargeR1Thermal"] = "[0.05 0.06 0.07; 0.06 0.07 0.08] [Ohm]"
    data["ChargeTau1Thermal"] = "[1 2 3; 2 3 4] [s]"
    data["DischargeTau1Thermal"] = "[4 5 6; 5 6 7] [s]"
    data["EntropicCoefficient"] = "[-0.5; 0.25; 0] [mV/K]"
    data["stateOfCharge"] = "0.25 [1] (specify on, High)"
    data["batteryTemperature"] = "300 [K] (specify on, High)"
    return netlist, block
end

@testset "320a 등가회로 가져오기와 측정" begin
    mktempdir() do folder
        netlist, block = test_equivalent_cell(folder)
        data = block.parameters
        cell = roundtrip(netlist, block)
        @test cell isa BatteryEquivalentCircuit
        @test cell.expose_measurements
        @test cell.entropic_heat
        @test cell.rc_pairs == 1
        @test cell.current_dependence == :directional
        @test cell.extrapolation == :linear
        @test initial_states(cell) ≈ [1800, 0, 300]
        @test battery_capacity_C(cell, 300.0) ≈ 7200
        @test battery_open_circuit_voltage(cell, 0.5, 300.0, 0.0, 0.0) ≈ 3.55
        @test battery_resistance(cell, 0, 0.5, 300.0, 0.0) ≈ 0.25
        @test battery_resistance(cell, 0, 0.5, 300.0, -1.0) ≈ 0.125
        @test collect(battery_resistance(cell, 1, 0.5, 300.0, 2.0)) ≈ [0.025, 2.5]
        @test collect(battery_resistance(cell, 1, 0.5, 300.0, -2.0)) ≈ [0.065, 5.5]
        @test battery_heat_generation_W(cell, -2.0, 0.5, 300.0, 3.55, [0.0]) ≈ 4 * 0.125 - 2 * 300 * 0.00025

        # 비교 열의 순서나 이름과 무관하게 부품의 실제 출력에 연결한다.
        builder = Examples.CaseBuilder(netlist)
        part = only(Examples.place_component(builder, block, Set{String}()))
        @test length(part.shape.ports) == 3
        @test isempty(part.outputs)
        @test length(part.shape.outputs) == 12
        @test part.shape.outputs[4].name == "분극 전압 1"
        @test part.shape.outputs[8].name == "비가역 발열"
        @test part.shape.outputs[8].unit == "W"
        @test part.shape.outputs[12].name == "열에너지 변화율"
        columns = ["unit|batteryCurrent|A", "unit|power_dissipated|W", "unit|charge|C", "unit|voltageDropRC1|V"]
        Examples.register_equivalent_outputs!(builder, part, "net", 2, columns)
        Examples.connect_equivalent_probes!(builder)
        @test builder.probes[columns[1]] == ["net:7"]
        @test builder.probes[columns[2]] == ["net:10"]
        @test builder.probes[columns[3]] == ["net:5"]
        @test builder.probes[columns[4]] == ["net:6"]
        path = netlist.model * "/measure"
        @test builder.outputs[(path, 1)] == ["net:3"]
        @test builder.outputs[(path, 2)] == ["net:8"]
        @test builder.outputs[(path, 4)] == ["net:11"]
        @test only(builder.blocks)["k"] == 1e-3
        @test only(builder.connections)["from"] == "net:10"
        builder.components["net"] = [part.params]
        @test Examples.example_absolute_tolerance(builder, nothing) == 1e-10
        @test Examples.example_absolute_tolerance(builder, 1e-6) == 1e-6
        part.params["RCPairs"] = 0
        @test Examples.example_absolute_tolerance(builder, nothing) == 1e-8

        # 켜지지 않은 표나 목표는 식에 들어가지 않는다.
        data["batteryTemperature"] = "330 [K] (specify off, High)"
        data["stateOfCharge"] = "0.7 [1] (specify off, High)"
        data["ReversibleHeatModel"] = choice("Disabled")
        data["EntropicCoefficient"] = "unreadable"
        data["R0Thermal"] = "unreadable"
        cell = roundtrip(netlist, block)
        @test !cell.entropic_heat
        @test initial_states(cell) ≈ [7200, 0, 298.15]
        for (key, bad) in ("CyclingAgingMethod" => choice("tableN"), "CalendarAgeCapacity" => choice("Enabled"),
                "ThermalModel" => choice("HeightDistributedMass"), "RCPairs" => choice("rc4"),
                "ChargeR0Thermal" => "[1 2; 3 4] [Ohm]", "DischargeTau1Thermal" => "[0 1] [s]",
                "stateOfCharge" => "0.2 [1] (specify on, Low)", "ReversibleHeatModel" => "99 [1]",
                "CurrentDependence" => choice("unsupported"))
            saved = data[key]
            data[key] = bad
            @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
            data[key] = saved
        end
        data["batteryCurrent"] = "1 [A] (specify on, High)"
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
        delete!(data, "batteryCurrent")
        delete!(data, "DischargeR1Thermal")
        @test_throws Examples.UnsupportedBlock Examples.equivalent_circuit_parameters(netlist, block)
    end
end
