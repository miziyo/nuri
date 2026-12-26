# 301. 설치된 예제 없이 전압원과 전류원의 파형, 포트 연결, 단위와 명시적인 거부를 검증한다.
module ExampleElectricalSourceTests

using Test
using TOML
using NuriNetwork
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function synthetic_source(folder, kind, quantity, unit)
    tag = basename(folder)
    file = joinpath(folder, tag * ".netlist.txt")
    open(file, "w") do io
        println(io, "## 블록")
        println(io, "### source")
        println(io, "library: ee_lib/Sources/$kind Source")
        println(io, "  dc_$quantity: -250 [m$unit]")
        println(io, "  ac_$quantity: 1.5 [$unit]")
        println(io, "  ac_shift: 30 [deg]")
        println(io, "  ac_frequency: 2 [kHz]")
        println(io, "  noise_mode: 0 [1]")
        println(io, "  L1: n1")
        println(io, "  R1: n2")
    end
    netlist = Examples.read_netlist(folder)
    return netlist, netlist.blocks["source"]
end

function check_waveform(netlist, block, expected_type)
    convert_source = Examples.ELECTRICAL_BLOCKS[block.library]
    parameters, shape = Examples.fit_component(convert_source(netlist, block))
    @test parameters["type"] == expected_type
    @test Examples.port_roles(expected_type, shape, 2, block, parameters) == [(:node, 1), (:node, 2)]
    @test parameters["ac_shift"] ≈ 30.0
    @test parameters["ac_frequency"] == 2000.0
    parameters["name"] = "drive"
    parameters["nodes"] = ["a", "ground"]
    io = IOBuffer()
    TOML.print(io, parameters)
    source = NuriNetwork.network_component_from_params(TOML.parse(String(take!(io))))
    # 직류 성분 −0.25 V 또는 A, 교류 진폭 1.5 V 또는 A를 4개 위상에서 확인한다.
    for cycles in (0.0, 0.25, 0.5, 0.75)
        t = cycles / 2000
        phase = 2pi * cycles + pi / 6
        @test waveform_value(source.waveform, t) ≈ -0.25 + 1.5 * sin(phase)
        @test waveform_rate(source.waveform, t) ≈ 1.5 * 4000pi * cos(phase)
    end
end

function check_rejection(netlist, block, amplitude_key)
    convert_source = Examples.ELECTRICAL_BLOCKS[block.library]
    for noise in ("1 [1]", "ee.enum.sources.noise.Enabled = Enabled (ee.enum.sources.noise) [1]", "2 [1]")
        block.parameters["noise_mode"] = noise
        @test_throws Examples.UnsupportedBlock convert_source(netlist, block)
    end
    delete!(block.parameters, "noise_mode")
    @test_throws Examples.UnsupportedBlock convert_source(netlist, block)
    block.parameters["noise_mode"] = "0 [1]"
    block.parameters["ac_frequency"] = "0 [Hz]"
    @test_throws Examples.UnsupportedBlock convert_source(netlist, block)
    block.parameters["ac_frequency"] = "2000 [Hz]"
    delete!(block.parameters, amplitude_key)
    @test_throws Examples.UnsupportedBlock convert_source(netlist, block)
end

function check_dc(netlist, block, amplitude_key, unit, expected_type)
    block.parameters["ac_frequency"] = "0 [Hz]"
    block.parameters[amplitude_key] = "0 [$unit]"
    parameters, shape = Examples.fit_component(Examples.ELECTRICAL_BLOCKS[block.library](netlist, block))
    @test parameters["type"] == expected_type
    @test Examples.port_roles(expected_type, shape, 2, block, parameters) == [(:node, 1), (:node, 2)]
    @test parameters["DC"] == -0.25
    parameters["name"] = "supply"
    parameters["nodes"] = ["a", "ground"]
    source = NuriNetwork.network_component_from_params(parameters)
    @test waveform_value(source.waveform, 1.125) == -0.25
    @test iszero(waveform_rate(source.waveform, 0.0))
    block.parameters["ac_frequency"] = "-1 [Hz]"
    @test_throws Examples.UnsupportedBlock Examples.ELECTRICAL_BLOCKS[block.library](netlist, block)
end

@testset "301 예제의 전기 파형 원천" begin
    mktempdir() do folder
        netlist, block = synthetic_source(folder, "Voltage", "voltage", "V")
        check_waveform(netlist, block, "ee_voltage_source")
        block.parameters["ac_shift"] = "0.5235987755982988 [rad]"
        block.parameters["ac_frequency"] = "0.002 [MHz]"
        block.parameters["noise_mode"] = "ee.enum.sources.noise.Disabled = Disabled (ee.enum.sources.noise) [1]"
        check_waveform(netlist, block, "ee_voltage_source")
        check_rejection(netlist, block, "ac_voltage")
        check_dc(netlist, block, "ac_voltage", "V", "spice_dc_voltage_source")
    end
    mktempdir() do folder
        netlist, block = synthetic_source(folder, "Current", "current", "A")
        check_waveform(netlist, block, "ee_current_source")
        check_rejection(netlist, block, "ac_current")
        check_dc(netlist, block, "ac_current", "A", "spice_dc_current_source")
    end
end

@testset "301 SPICE 펄스 전류의 단자 방향" begin
    mktempdir() do folder
        filename = joinpath(folder, basename(folder) * ".netlist.txt")
        open(filename, "w") do io
            println(io, "## 블록")
            println(io, "### pulse")
            println(io, "library: ee_lib/Additional Components/SPICE Sources/Pulse Current Source")
            println(io, "  I1: 375 [mA]")
            println(io, "  I2: -0.625 [A]")
            println(io, "  TD: 125 [ms]")
            println(io, "  TR: 0 [s]")
            println(io, "  TF: 0 [s]")
            println(io, "  PW: 250 [ms]")
            println(io, "  PER: Inf [s]")
            println(io, "  L1: n1")
            println(io, "  R1: n2")
        end
        netlist = Examples.read_netlist(folder)
        block = netlist.blocks["pulse"]
        converter = Examples.ELECTRICAL_BLOCKS[block.library]
        parameters, shape = Examples.fit_component(converter(netlist, block))
        @test parameters["type"] == "pulse_current_source"
        @test Examples.port_roles(parameters["type"], shape, 2, block, parameters) == [(:node, 1), (:node, 2)]
        @test parameters["PER"] == Inf
        parameters["name"] = "pulse"
        parameters["nodes"] = ["a", "ground"]
        io = IOBuffer()
        TOML.print(io, parameters)
        pulse = NuriNetwork.network_component_from_params(TOML.parse(String(take!(io))))
        # 앞의 전류를 2 Ω 저항과 병렬로 걸면 e₊ − e₋ = −2 I다.
        @test 2 * waveform_value(pulse.waveform, 0.0) == -0.75
        @test 2 * waveform_value(pulse.waveform, 0.125) == 1.25
        @test 2 * waveform_value(pulse.waveform, 0.375) == -0.75
        delete!(block.parameters, "PER")
        @test_throws Examples.UnsupportedBlock converter(netlist, block)
    end
end

# 302b. 실제 설치본 없이 세 매개변수 선택과 포트 순서를 확인한다.
function synthetic_panel(folder, choice; resistance="55", extra_port=false)
    filename = joinpath(folder, basename(folder) * ".netlist.txt")
    open(filename, "w") do io
        println(io, "## 블록")
        println(io, "### panel")
        println(io, "library: ee_lib/Sources/Solar Cell")
        println(io, "  prm: ", choice, " [1]")
        println(io, "  N_series: 36 [1]")
        println(io, "  N_parallel: 2 [1]")
        println(io, "  Tmeas: 25 [degC]")
        println(io, "  TFIXED: 42 [degC]")
        println(io, "  Isc: 6.7 [A]")
        println(io, "  Voc: 610 [mV]")
        println(io, "  Iph: 6.8 [A]")
        println(io, "  Is: 7.5e-7 [A]")
        println(io, "  Is2: 3e-6 [A]")
        println(io, "  Ir0: 1000 [W/m^2]")
        println(io, "  ec: 1.45 [1]")
        println(io, "  N2: 2 [1]")
        println(io, "  Rs: 0.003 [Ohm]")
        println(io, "  Rp: ", resistance, " [Ohm]")
        println(io, "  EG: 1.11 [eV]")
        println(io, "  TIPH1: 0.0006 [1/K]")
        println(io, "  TXIS1: 3 [1]")
        println(io, "  TXIS2: 3 [1]")
        println(io, "  TRS1: 0.5 [1]")
        println(io, "  TRP1: 0.2 [1]")
        println(io, "  L1: n1")
        println(io, "  L2: n2")
        println(io, "  R1: n0")
        if extra_port
            println(io, "  R2: n3")
        end
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks["panel"]
    return Examples.ELECTRICAL_BLOCKS[block.library](netlist, block)
end

@testset "302b Solar Cell 일사량과 온도 변환" begin
    mktempdir() do folder
        for choice in 1:3
            params, shape = Examples.fit_component(synthetic_panel(folder, choice))
            @test params["type"] == "solar_cell"
            @test Examples.PORT_LAYOUTS["solar_cell"] == "< + −"
            @test params["series_cells"] == 36
            @test params["parallel_strings"] == 2
            @test params["Tm"] ≈ 298.15
            @test params["Ts"] ≈ 315.15
            @test params["EG"] ≈ 1.11
            if choice == 1
                measured_V = 1.3806503e-23 * 298.15 / 1.602176e-19
                @test params["Is"] ≈ 6.7 / expm1(0.61 / (1.45 * measured_V))
                @test params["Iph0"] == 6.7
            else
                @test params["Is"] == 7.5e-7
                @test params["Iph0"] == 6.8
            end
            if choice == 3
                @test params["parameterization"] == "eight_parameter"
                @test params["Is2"] == 3e-6
                @test params["Rp"] == 55
            else
                @test params["parameterization"] == "five_parameter"
                @test !haskey(params, "Is2")
            end
            params["name"] = "panel"
            params["nodes"] = ["p", "ground"]
            buffer = IOBuffer()
            TOML.print(buffer, params)
            panel = NuriNetwork.network_component_from_params(TOML.parse(String(take!(buffer))))
            @test panel isa SolarCell
            @test solar_cell_current_A(panel, 0.0, 1000.0)[1] > solar_cell_current_A(panel, 0.0, 700.0)[1]
        end
        @test synthetic_panel(folder, 3; resistance="Inf")["Rp"] == Inf
        @test_throws Examples.UnsupportedBlock synthetic_panel(folder, 3; resistance="-1")
        @test_throws Examples.UnsupportedBlock synthetic_panel(folder, 4)
        @test_throws Examples.UnsupportedBlock synthetic_panel(folder, 2; extra_port=true)
    end
end

@testset "301 SPICE의 전원 설정값을 보존한다" begin
    mktempdir() do folder
        filename = joinpath(folder, basename(folder) * ".netlist.txt")
        open(filename, "w") do io
            println(io, "## 블록")
            println(io, "### rail")
            println(io, "library: ee_lib/Sources/Positive Supply Rail")
            println(io, "  v0: 9250 [mV]")
            println(io, "  R1: n1")
            println(io, "### dc")
            println(io, "library: ee_lib/Additional Components/SPICE Sources/DC Current Source")
            println(io, "  DC: 375 [mA]")
            println(io, "  Gmin_param: ee.enum.gminParam.no = no (ee.enum.gminParam)")
            println(io, "  L1: n1")
            println(io, "  R1: n0")
            println(io, "### table")
            println(io, "library: ee_lib/Additional Components/SPICE Sources/Piecewise Linear Voltage Source")
            println(io, "  TIMElist: [250 500 1000] [ms]")
            println(io, "  VOLTlist: [1000 500 2000] [mV]")
            println(io, "  INTERP: 1 [1]")
            println(io, "  EXTRAP: 1 [1]")
            println(io, "  L1: n2")
            println(io, "  R1: n0")
        end
        netlist = Examples.read_netlist(folder)
        params(block) = Examples.ELECTRICAL_BLOCKS[block.library](netlist, block)
        rail = netlist.blocks["rail"]
        @test params(rail)["V"] == 9.25
        delete!(rail.parameters, "v0")
        @test_throws Examples.UnsupportedBlock params(rail)
        dc = netlist.blocks["dc"]
        @test params(dc)["type"] == "spice_dc_current_source"
        @test params(dc)["DC"] == -0.375
        @test !params(dc)["Gmin_param"]
        dc.parameters["Gmin_param"] = "ee.enum.gminParam.yes = yes (ee.enum.gminParam)"
        @test params(dc)["Gmin_param"]
        dc.parameters["Gmin_param"] = "3 [1]"
        @test_throws Examples.UnsupportedBlock params(dc)
        table = netlist.blocks["table"]
        @test params(table)["t"] == [0.25, 0.5, 1.0]
        @test params(table)["v"] == [1.0, 0.5, 2.0]
        @test params(table)["linear_extrapolation"]
        table.parameters["EXTRAP"] = "2 [1]"
        @test !params(table)["linear_extrapolation"]
        table.parameters["INTERP"] = "2 [1]"
        @test_throws Examples.UnsupportedBlock params(table)
        table.parameters["INTERP"] = "1 [1]"
        table.parameters["EXTRAP"] = "0 [1]"
        @test_throws Examples.UnsupportedBlock params(table)
        table.parameters["EXTRAP"] = "1 [1]"
        table.parameters["TIMElist"] = "1 [s]"
        @test_throws Examples.UnsupportedBlock params(table)
        delete!(table.parameters, "TIMElist")
        @test_throws Examples.UnsupportedBlock params(table)
    end
end

function synthetic_battery(folder)
    tag = basename(folder)
    open(joinpath(folder, tag * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### battery")
        println(io, "library: batteryecm_lib/Battery")
        println(io, "  prm_dir: 2 [1]")
        println(io, "  prm_AH: 2 [1]")
        println(io, "  prm_R2: 2 [1]")
        println(io, "  prm_dyn: 3 [1]")
        println(io, "  prm_fade: 1 [1]")
        println(io, "  prm_age: 1 [1]")
        println(io, "  thermal_port: thermal.omit = omit (thermal)")
        println(io, "  charge_measurement_port: enable.yes = yes (enable)")
        println(io, "  Vnom: 12 [V]")
        println(io, "  R1_dis: 80 [mOhm]")
        println(io, "  R1_ch: 0.15 [Ohm]")
        println(io, "  R1: 0.12 [Ohm]")
        println(io, "  AH: 2 [hr*A]")
        println(io, "  V1: 10.7 [V]")
        println(io, "  AH1: 3240 [C]")
        println(io, "  charge: 1.2 [A*hr] (specify on, High)")
        println(io, "  R2: 120 [Ohm]")
        println(io, "  Rp1: 40 [mOhm]")
        println(io, "  Rp2: 0.05 [Ohm]")
        println(io, "  tau1: 5000 [ms]")
        println(io, "  tau2: 10 [s]")
        println(io, "  L1: n1")
        println(io, "  L2: n2")
        println(io, "  R1: n0")
    end
    netlist = Examples.read_netlist(folder)
    return netlist, netlist.blocks["battery"]
end

@testset "302b 배터리의 용량, 두 저항과 전하 단자" begin
    mktempdir() do folder
        netlist, block = synthetic_battery(folder)
        convert_battery = Examples.ELECTRICAL_BLOCKS[block.library]
        read_params() = convert_battery(netlist, block)
        params, shape = Examples.fit_component(read_params())
        @test params["capacity"] == "finite"
        @test params["directional"]
        @test params["R_discharge"] ≈ 0.08
        @test params["R_charge"] == 0.15
        @test params["AH0"] ≈ 1.2
        @test params["AH1"] ≈ 0.9
        @test params["AH"] == 2
        @test params["R_rc"] ≈ [0.04, 0.05]
        @test params["tau_rc"] == [5.0, 10.0]
        @test params["self_discharge"]
        @test params["R_self"] == 120
        @test params["expose_charge"]
        @test Examples.port_roles("battery_electrical", shape, 3, block, params) ==
            [(:node, 1), (:output, 1:1), (:node, 2)]
        params["name"] = "battery"
        params["nodes"] = ["p", "ground"]
        buffer = IOBuffer()
        TOML.print(buffer, params)
        device = NuriNetwork.network_component_from_params(TOML.parse(String(take!(buffer))))
        @test device.initial_charge_C ≈ 4320
        @test device.capacity_C == 7200
        @test device.rc_capacitances_F ≈ [125, 200]
        @test !device.self_discharge_at_terminals
        block.parameters["charge"] = "0.4 [A*hr] (specify off, High)"
        @test read_params()["AH0"] == 50
        block.parameters["charge"] = "0.4 [A*hr] (specify on, Low)"
        @test_throws Examples.UnsupportedBlock read_params()
        block.parameters["charge"] = "0.4 [A*hr] (specify on, High)"
        @test read_params()["AH0"] ≈ 0.4
        for key in ("prm_age", "prm_fade", "thermal_port")
            saved = block.parameters[key]
            block.parameters[key] = "2 [1]"
            @test_throws Examples.UnsupportedBlock read_params()
            block.parameters[key] = saved
        end
        block.parameters["v"] = "1 [V] (specify on, High)"
        @test_throws Examples.UnsupportedBlock read_params()
        delete!(block.parameters, "v")
        block.parameters["prm_dyn"] = "7 [1]"
        @test_throws Examples.UnsupportedBlock read_params()
        block.parameters["prm_dyn"] = "2.5 [1]"
        @test_throws Examples.UnsupportedBlock read_params()
        block.parameters["prm_dyn"] = "type.off = off (type)"
        block.parameters["prm_AH"] = "type.infinite = infinite (type)"
        @test_throws Examples.UnsupportedBlock read_params()
        block.parameters["charge_measurement_port"] = "type.no = no (type)"
        deleteat!(block.ports, 2)
        block.parameters["prm_dir"] = "type.disabled = disabled (type)"
        block.parameters["prm_R2"] = "1 [1]"
        simple, shape = Examples.fit_component(read_params())
        @test simple["capacity"] == "infinite"
        @test simple["R0"] == 0.12
        @test !haskey(simple, "R_rc")
        @test !haskey(simple, "AH0")
        @test Examples.port_roles("battery_electrical", shape, 2, block, simple) == [(:node, 1), (:node, 2)]
        delete!(block.parameters, "R1")
        @test_throws Examples.UnsupportedBlock read_params()
    end
end

end
