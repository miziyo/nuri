# 원본 예제의 값 없이 만든 전동기와 수액기로 포트 순서와 표시 단위를 확인한다.
module MachineAndTankPortTests

using NuriCore
using NuriNetwork
using Test
using TOML
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

choice(name) = "opt.$name = $name (opt) [1]"

function probe_case(folder, library, properties, ports)
    model = basename(folder)
    path = "$model/Unit"
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### $path")
        println(io, "library: ", library)
        for (key, value) in properties
            println(io, "  $key: $value")
        end
        for (index, port) in enumerate(ports)
            println(io, "  $port: n$index")
        end
    end
    netlist = Examples.read_netlist(folder)
    return netlist, netlist.blocks[path]
end

function round_trip(netlist, block, type)
    warnings = String[]
    raw = Examples.component_parameters(netlist, block, type, warnings)
    params, shape = Examples.fit_component(raw)
    roles = Examples.port_roles(type, shape, length(block.ports), block, params)
    nodes = fill("", length(shape.ports))
    for (port, role) in zip(block.ports, roles)
        if first(role) == :node
            nodes[last(role)] = last(port)
        end
    end
    @test all(!isempty, nodes)
    params["name"] = "unit"
    params["nodes"] = nodes
    io = IOBuffer()
    TOML.print(io, params)
    decoded = TOML.parse(String(take!(io)))
    part = NuriNetwork.lane_component_from_params(decoded, type)
    return (; decoded, part, roles, warnings)
end

function machine_inputs()
    return Dict("port_option" => choice("expanded"), "winding_type" => choice("wye"),
        "machine_param" => choice("constant"), "loss_param" => choice("none"),
        "zero_sequence" => choice("include"), "axes_param" => "2 [1]", "pmflux_param" => "3 [1]",
        "nPolePairs" => "4 [1]", "stator_param" => "1 [1]", "Ld" => "1 [mH]", "Lq" => "2 [mH]",
        "L0" => "0.4 [mH]", "Rs" => "280 [mOhm]", "lam" => "0.4 [N*m/(rad/s)]",
        "J" => "0.02 [kg*m^2]", "back_emf_constant" => "0.22 [V/(rad/s)]",
        "pm_flux_linkage" => "unused [Wb]", "torque_constant" => "unused [N*m/A]",
        "angular_position" => "-30 [deg] (specify on, High)",
        "angular_velocity" => "90 [rpm] (specify on, None)",
        "i_d" => "-6 [A] (specify on, High)", "i_q" => "2 [A] (specify off, None)")
end

@testset "3상 고정 계수 PMSM의 중성선과 초기 상태" begin
    mktempdir() do folder
        netlist, block = probe_case(folder, Examples.CONSTANT_MOTOR_LIBRARY, machine_inputs(),
            ["L1", "L2", "L3", "L4", "R1", "R2"])
        result = round_trip(netlist, block, "pmsm")
        @test isempty(result.warnings)
        @test result.decoded["nodes"] == ["n1", "n2", "n3", "n5", "n6", "n4"]
        @test result.part.flux_linkage_Wb ≈ 0.22 / 4
        @test result.part.angle_offset_rad == 0
        @test result.part.pole_pairs == 4
        @test result.part.d_inductance_H ≈ 1e-3
        @test result.part.q_inductance_H ≈ 2e-3
        @test result.part.zero_inductance_H ≈ 4e-4
        @test result.part.resistance_Ohm ≈ 0.28
        @test result.part.initial_states ≈ [-6, 0, 0, 3pi, -pi / 6]
        @test !haskey(result.decoded, "PM")
        @test !haskey(result.decoded, "kt")
        @test !haskey(result.decoded, "Ls")
        block.parameters["torque"] = "5 [N*m] (specify on, High)"
        @test length(round_trip(netlist, block, "pmsm").warnings) == 1
        for (key, value) in ("nPolePairs" => "2.2 [1]", "pmflux_param" => "5 [1]",
                "axes_param" => "0 [1]", "stator_param" => "9 [1]", "port_option" => choice("composite"),
                "winding_type" => choice("openend"), "machine_param" => choice("table"),
                "loss_param" => choice("empirical"), "zero_sequence" => choice("exclude"))
            original = block.parameters[key]
            block.parameters[key] = value
            @test_throws Examples.UnsupportedBlock round_trip(netlist, block, "pmsm")
            block.parameters[key] = original
        end
        block.ports[4] = "L3" => "n4"
        @test_throws Examples.UnsupportedBlock round_trip(netlist, block, "pmsm")
    end
    for (source, expected) in [("1 [1]", 0.072), ("2 [1]", 0.35 / 4),
            (choice("fluxlinkage"), 0.072), (choice("torqueconstant"), 0.35 / 4),
            (choice("backemfconstant"), 0.22 / 4)]
        mktempdir() do folder
            settings = machine_inputs()
            merge!(settings, Dict("pmflux_param" => source, "pm_flux_linkage" => "0.072 [Wb]",
                "torque_constant" => "0.35 [N*m/A]", "zero_sequence" => choice("exclude"),
                "stator_param" => choice("LsLmMs"), "axes_param" => choice("qaxis"),
                "Ls" => "3 [mH]", "Lm" => "-0.2 [mH]", "Ms" => "0.6 [mH]"))
            netlist, block = probe_case(folder, Examples.CONSTANT_MOTOR_LIBRARY, settings,
                ["L1", "L2", "L3", "R1", "R2"])
            result = round_trip(netlist, block, "pmsm")
            @test result.decoded["nodes"] == ["n1", "n2", "n3", "n4", "n5"]
            @test result.part.flux_linkage_Wb ≈ expected
            @test result.part.angle_offset_rad ≈ -pi / 2
            @test result.part.d_inductance_H ≈ 3.3e-3
            @test result.part.q_inductance_H ≈ 3.9e-3
            @test result.part.zero_inductance_H ≈ 1.8e-3
            @test !haskey(result.decoded, "Ld")
            @test result.part.initial_states ≈ [-6, 0, 3pi, -pi / 6]
        end
    end
end

@testset "상수 속도원의 우선순위와 모터 축 방향" begin
    mktempdir() do folder
        netlist, block = probe_case(folder, Examples.CONSTANT_MOTOR_LIBRARY, machine_inputs(),
            ["L1", "L2", "L3", "L4", "R1", "R2"])
        groups = Examples.NodeGroups(Dict("coupling" => "shaft", "case" => "ground"))
        builder = (; netlist, warnings=String[])
        drive = Examples.NetlistBlock("drive", "fl_lib/Physical Signals/Sources/PS Constant", "",
            Dict("constant" => "60 [rpm]"), Pair{String, String}[], Pair{String, String}[])
        @test Examples.fixed_speed(builder, drive) ≈ 2pi
        push!(netlist.duplicates, "drive")
        @test isnothing(Examples.fixed_speed(builder, drive))
        empty!(netlist.duplicates)
        drive.parameters["constant"] = "[1 2] [rad/s]"
        @test isnothing(Examples.fixed_speed(builder, drive))
        drive.parameters["constant"] = "Inf [rad/s]"
        @test isnothing(Examples.fixed_speed(builder, drive))
        @test isnothing(Examples.fixed_speed(builder, nothing))
        function speed_source(nodes, speed)
            params = Dict{String, Any}("type" => "controlled_angular_velocity_source")
            if !isnothing(speed)
                params["input_values"] = [speed]
            end
            return (; nodes, params)
        end
        motor = (; path=block.path, params=Dict{String, Any}("type" => "pmsm", "w0" => 3pi),
            nodes=["a", "b", "c", "shaft", "case", "neutral"])
        forward = speed_source(["coupling", "ground"], 8.0)
        backward = speed_source(["ground", "coupling"], 8.0)
        other = speed_source(["another", "ground"], 12.0)
        varying = speed_source(["coupling", "case"], nothing)
        Examples.set_constant_motor_speeds!(builder, groups, [motor, varying, other])
        @test motor.params["w0"] ≈ 3pi
        Examples.set_constant_motor_speeds!(builder, groups, [motor, forward])
        @test motor.params["w0"] == 8.0
        @test isempty(builder.warnings)
        Examples.set_constant_motor_speeds!(builder, groups, [motor, backward])
        @test motor.params["w0"] == -8.0
        @test_throws Examples.UnsupportedBlock Examples.set_constant_motor_speeds!(
            builder, groups, [motor, forward, backward])
        @test isnothing(Examples.motor_shaft_speed(groups, ["ground", "case"], [forward], block.path))
        block.parameters["angular_velocity"] = "90 [rpm] (specify on, High)"
        motor.params["w0"] = 3pi
        @test_throws Examples.UnsupportedBlock Examples.set_constant_motor_speeds!(builder, groups, [motor, forward])
        @test motor.params["w0"] ≈ 3pi
        same = speed_source(["coupling", "ground"], 3pi)
        Examples.set_constant_motor_speeds!(builder, groups, [motor, same])
        @test motor.params["w0"] ≈ 3pi
        block.parameters["angular_velocity"] = "90 [rpm] (specify on, Low)"
        Examples.set_constant_motor_speeds!(builder, groups, [motor, forward])
        @test length(builder.warnings) == 1
        @test motor.params["w0"] == 8.0
    end
end

function meter_device(name, type, nodes; parameters...)
    params = Dict{String, Any}("type" => type)
    for (key, value) in parameters
        params[String(key)] = value
    end
    return (; path=String(name), nodes, params)
end

function meter_circuit(folder, resistance_Ohm, speed_rad_s, angle_rad; common=false)
    inputs = machine_inputs()
    merge!(inputs, Dict("pmflux_param" => "1 [1]", "pm_flux_linkage" => "0.072 [Wb]",
        "i_d" => "-6 [A] (specify off, None)", "angular_position" => "$angle_rad [rad] (specify on, High)",
        "angular_velocity" => "0 [rad/s] (specify on, None)", "lam" => "0.001 [N*m/(rad/s)]"))
    netlist, block = probe_case(folder, Examples.CONSTANT_MOTOR_LIBRARY, inputs,
        ["L1", "L2", "L3", "L4", "R1", "R2"])
    builder = (; netlist, warnings=String[])
    groups = Examples.NodeGroups(Dict{String, String}())
    params = Examples.component_parameters(netlist, block, "pmsm", builder.warnings)
    motor = (; path=block.path, nodes=["a", "b", "c", "shaft", "ground", "n"], params)
    drive = meter_device("drive", "controlled_angular_velocity_source", ["shaft", "ground"];
        input_values=[speed_rad_s])
    parts = [motor, drive, meter_device("earth", "resistor", ["n", "ground"]; R=1e7)]
    for phase in ("a", "b", "c")
        output = common ? "out$phase" : phase
        if common
            push!(parts, meter_device("source$phase", "ac_voltage_source", [output, phase]; amp=0.03,
                shift=0.0, frequency=60.0))
        end
        push!(parts, meter_device("load$phase", "resistor", [output, "n"]; R=resistance_Ohm))
        push!(parts, meter_device("sense$phase", "voltage_sensor", [output, "n"]))
    end
    return (; block, builder, groups, motor, parts)
end

function solve_meter(folder, parts)
    components = [merge(part.params, Dict("name" => last(split(part.path, '/')), "nodes" => part.nodes))
        for part in parts]
    network = Dict("type" => "physical_network", "name" => "network", "component" => components)
    case = Dict("case" => Dict("solver" => "system", "name" => "meter"), "block" => [network],
        "simulation" => Dict("method" => "bdf", "t_end" => 0.05, "n_steps" => 100,
            "relative_tolerance" => 1e-8, "absolute_tolerance" => 1e-8))
    path = joinpath(folder, "meter.toml")
    open(io -> TOML.print(io, case), path, "w")
    return NuriCore.run_case(NuriCore.load_case(path))
end

@testset "고정 속도와 고저항 측정 부하의 초기 dq 전류" begin
    for (resistance_Ohm, speed_rad_s, angle_rad) in ((1e10, 7.0, 0.0), (8e9, -12.0, 0.21), (1e6, 2.0, -0.1))
        mktempdir() do folder
            circuit = meter_circuit(folder, resistance_Ohm, speed_rad_s, angle_rad)
            Examples.set_constant_motor_speeds!(circuit.builder, circuit.groups, circuit.parts)
            @test isempty(circuit.builder.warnings)
            machine = circuit.motor.params
            @test machine["w0"] == speed_rad_s
            # 2×2 연립 방정식의 독립 해와 단자 전압을 확인한다.
            total_Ohm = resistance_Ohm + 0.28
            angular_rad_s = 4 * speed_rad_s
            matrix = [total_Ohm (-angular_rad_s * 0.002); (angular_rad_s * 0.001) total_Ohm]
            currents_A = matrix \ [0.0, -angular_rad_s * 0.072]
            @test machine["id0"] ≈ currents_A[1] rtol=1e-12
            @test machine["iq0"] ≈ currents_A[2] rtol=1e-12
            solution = solve_meter(folder, circuit.parts)
            @test length(solution.t) == 101
            @test size(solution.outputs["network"]) == (3, 101)
            for (index, phase) in enumerate((0.0, -2pi / 3, 2pi / 3))
                angles = 4 .* (angle_rad .+ speed_rad_s .* solution.t) .+ phase
                voltage_V = -resistance_Ohm .* (currents_A[1] .* cos.(angles) .- currents_A[2] .* sin.(angles))
                @test maximum(abs.(solution.outputs["network"][index, :] .- voltage_V)) < 1e-7
            end
        end
    end
    for common in (false, true)
        mktempdir() do folder
            circuit = meter_circuit(folder, 1e8, 5.0, 0.0; common)
            motor = circuit.motor
            parts = circuit.parts
            locate(name) = only(part for part in parts if part.path == name)
            meter() = Examples.balanced_meter(circuit.groups, parts, motor)
            @test meter() == 1e8
            if common
                source = locate("sourcea")
                source.params["shift"] = 90.0
                @test isnothing(meter())
                source.params["shift"] = 0.0
                source.params["amp"] = 0.25
                @test isnothing(meter())
                source.params["amp"] = 0.03
                reverse!(source.nodes)
                @test isnothing(meter())
                reverse!(source.nodes)
            end
            resistor = locate("loadb")
            resistor.params["R"] = 1e7
            @test isnothing(meter())
            resistor.params["R"] = 1e8
            resistor.nodes[2] = "ground"
            @test isnothing(meter())
            resistor.nodes[2] = "n"
            push!(parts, meter_device("other", "resistor", ["b", "ground"]; R=1e8))
            @test isnothing(meter())
            pop!(parts)
            @test meter() == 1e8
            circuit.block.parameters["i_q"] = "0 [A] (specify on, High)"
            Examples.set_constant_motor_speeds!(circuit.builder, circuit.groups, parts)
            @test motor.params["id0"] == 0.0
            @test motor.params["iq0"] == 0.0
        end
    end
    mktempdir() do folder
        circuit = meter_circuit(folder, 10.0, 7.0, 0.0)
        @test isnothing(Examples.balanced_meter(circuit.groups, circuit.parts, circuit.motor))
        Examples.set_constant_motor_speeds!(circuit.builder, circuit.groups, circuit.parts)
        @test circuit.motor.params["id0"] == 0
        @test circuit.motor.params["iq0"] == 0
    end
end

@testset "단극 모터의 두 중간 탭과 구동 전압" begin
    mktempdir() do folder
        inputs = Dict("step_or_av" => "1 [1]", "Ra" => "0.78 [Ohm]", "La" => "3.4 [mH]",
            "Step" => "0.9 [deg]", "speed0" => "-30 [rpm]", "theta0" => "15 [deg]",
            "J" => "0.003 [kg*m^2]", "B" => "0.02 [N*m/(rad/s)]", "Rm" => "Inf [Ohm]")
        ports = ["L1", "L2", "L3", "L4", "L5", "L6", "R1", "R2"]
        netlist, motor = probe_case(folder, Examples.UNIPOLAR_MOTOR_LIBRARY, inputs, ports)
        result = round_trip(netlist, motor, "unipolar_stepper_motor")
        @test isempty(result.warnings)
        @test result.decoded["nodes"] == ["n1", "n2", "n3", "n4", "n5", "n6", "n8", "n7"]
        @test result.part.unipolar
        @test result.part.resistance_Ohm ≈ 0.78
        @test result.part.inductance_H ≈ 0.0034
        @test result.part.teeth ≈ 100
        @test result.part.magnetizing_conductance_S == 0.0
        @test result.part.initial_states ≈ [0.0, 0.0, 0.0, 0.0, -pi, pi / 12]
        motor.parameters["step_or_av"] = "2 [1]"
        @test_throws Examples.UnsupportedBlock round_trip(netlist, motor, "unipolar_stepper_motor")
        motor.parameters["step_or_av"] = choice("stepping")
        reverse!(motor.ports)
        @test round_trip(netlist, motor, "unipolar_stepper_motor").decoded["nodes"] == result.decoded["nodes"]
        pop!(motor.ports)
        @test_throws Examples.UnsupportedBlock round_trip(netlist, motor, "unipolar_stepper_motor")
    end
    for (simulation, mode, averaged, expected) in [
            ("1 [1]", "0 [1]", false, :full), ("2 [1]", "1 [1]", true, :half),
            (choice("stepping"), choice("halfStep"), false, :half),
            (choice("averaged"), choice("fullStep"), true, :full)]
        mktempdir() do folder
            inputs = Dict("step_or_av" => simulation, "half_stepping" => mode, "Vm" => "3.3 [V]",
                "Venable" => "1.2 [V]", "Vreverse" => "1.9 [V]", "step_rate_per_volt" => "4 [Hz/V]")
            netlist, driver = probe_case(folder, Examples.UNIPOLAR_DRIVER_LIBRARY, inputs,
                ["L1", "L2", "L3", "R1", "R2", "R3", "R4", "R5", "R6"])
            result = round_trip(netlist, driver, "unipolar_stepper_motor_driver")
            @test isempty(result.warnings)
            @test result.part.averaged == averaged
            @test result.part.mode_name == expected
            @test result.part.output_voltage_V == 3.3
            @test result.part.enable_threshold_V == 1.2
            @test result.part.reverse_threshold_V == 1.9
            @test result.part.step_rate_sensitivity_Hz_V == 4.0
            driver.parameters["half_stepping"] = "2 [1]"
            @test_throws Examples.UnsupportedBlock round_trip(netlist, driver, "unipolar_stepper_motor_driver")
            driver.parameters["step_or_av"] = "4 [1]"
            @test_throws Examples.UnsupportedBlock round_trip(netlist, driver, "unipolar_stepper_motor_driver")
        end
    end
end

function receiver_inputs()
    return Dict("volume" => "0.15 [m^3]", "tank_area" => "1400 [cm^2]", "area_AV" => "10 [cm^2]",
        "area_AL" => "20 [cm^2]", "area_BV" => "30 [cm^2]", "area_BL" => "40 [cm^2]",
        "V_frac_smooth" => "0.02 [1]", "hc_vap" => "60 [W/(m^2*K)]", "hc_liq" => "280 [W/(m^2*K)]",
        "tau_vap_cond" => "180 [ms]", "p_init" => "120 [kPa]", "fraction_spec" => choice("Mass"),
        "M_frac_liq_init" => "0.08 [1]", "V_frac_liq_init" => "0.72 [1]", "saturated_init" => "false = 0 [1]",
        "energy_spec" => choice("Temperature"), "T_liq_init" => "24 [degC]", "T_vap_init" => "520 [K]",
        "h_liq_init" => "300 [kJ/kg]", "h_vap_init" => "2800 [kJ/kg]",
        "u_liq_init" => "260 [kJ/kg]", "u_vap_init" => "2450 [kJ/kg]",
        "delta_T_sub_init" => "4 [deltaK]", "delta_T_sup_init" => "7 [deltaK]",
        "V_frac_liq_error" => choice("none"), "p_crit_error" => choice("error"))
end

@testset "2상 수액기의 열 포트, 단면적과 초기 열역학 상태" begin
    mktempdir() do folder
        netlist, block = probe_case(folder, Examples.RECEIVER_LIBRARY, receiver_inputs(),
            ["L1", "L2", "L3", "R1", "R2", "R3"])
        result = round_trip(netlist, block, "receiver_accumulator_2p")
        @test length(result.warnings) == 1
        @test result.decoded["nodes"] == ["n1", "n2", "n4", "n5", "n3"]
        @test last(result.roles) == (:output, 1:1)
        tank = result.part
        @test tank.mass_fraction_init
        @test tank.initial_liquid_fraction == 0.08
        @test tank.liquid_energy_spec == :temperature
        @test tank.vapor_energy_spec == :temperature
        @test tank.liquid_energy_value ≈ 297.15
        @test tank.vapor_energy_value == 520
        @test tank.initial_pressure_Pa == 120000
        @test tank.tank_area_m2 ≈ 0.14
        @test collect(tank.port_areas_m2) ≈ [0.001, 0.002, 0.003, 0.004]
        @test tank.phase_change_time_s ≈ 0.18
        @test tank.volume_m3 == 0.15
        @test tank.vapor_heat_coefficient == 60
        @test tank.liquid_heat_coefficient == 280
        @test tank.smoothing_fraction == 0.02
        block.parameters["fraction_spec"] = choice("Volume")
        block.parameters["p_crit_error"] = choice("none")
        for (input, liquid, vapor, lower, upper) in [("SubcoolingSuperheating", :subcooling, :superheating, 4, 7),
                ("Enthalpy", :enthalpy, :enthalpy, 300000, 2800000),
                ("InternalEnergy", :internal_energy, :internal_energy, 260000, 2450000)]
            block.parameters["energy_spec"] = choice(input)
            result = round_trip(netlist, block, "receiver_accumulator_2p")
            @test isempty(result.warnings)
            @test !result.part.mass_fraction_init
            @test result.part.initial_liquid_fraction == 0.72
            @test result.part.liquid_energy_spec == liquid
            @test result.part.vapor_energy_spec == vapor
            @test result.part.liquid_energy_value ≈ lower
            @test result.part.vapor_energy_value ≈ upper
        end
        block.parameters["energy_spec"] = choice("Unknown")
        @test_throws Examples.UnsupportedBlock round_trip(netlist, block, "receiver_accumulator_2p")
        block.parameters["saturated_init"] = "true = 1 [1]"
        result = round_trip(netlist, block, "receiver_accumulator_2p")
        @test result.part.liquid_energy_spec == :quality
        @test result.part.liquid_energy_value == 0
        @test result.part.vapor_energy_spec == :quality
        @test result.part.vapor_energy_value == 1
        @test !haskey(result.decoded, "energy_spec")
        for (key, value) in ("fraction_spec" => choice("Unknown"), "saturated_init" => "2 [1]",
                "area_AV" => "bad [m^2]")
            original = block.parameters[key]
            block.parameters[key] = value
            @test_throws Examples.UnsupportedBlock round_trip(netlist, block, "receiver_accumulator_2p")
            block.parameters[key] = original
        end
        pop!(block.ports)
        @test_throws Examples.UnsupportedBlock round_trip(netlist, block, "receiver_accumulator_2p")
    end
end

end
