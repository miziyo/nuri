# 서로 다른 두 모터의 유한요소 표를 임의의 작은 입력으로 검사한다.
module FEMMachineExampleTests

using NuriNetwork
using Test
using TOML
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function data_entry(folder, name, values, unit)
    dims = join(size(values), " ")
    relative = "data/$name.csv"
    flat = reshape(values, size(values, 1), :)
    open(joinpath(folder, relative), "w") do io
        if ndims(values) >= 3
            println(io, "# 크기 [$dims], 열 우선 순서")
        end
        for row in eachrow(flat)
            println(io, join(row, ','))
        end
    end
    return "크기 [$dims], 값은 $relative [$unit]"
end

function motor_fixture(folder, polar)
    mkdir(joinpath(folder, "data"))
    model = basename(folder)
    path = "$model/Motor"
    settings = Dict(
        "Rs" => "46 [mOhm]",
        "lam" => "0 [N*m/(rad/s)]",
        "i_d" => "0 [A] (specify on, High)",
        "i_q" => "0 [A] (specify on, High)",
        "angular_position" => "-15 [deg] (specify on, High)",
        "angular_velocity" => "90 [rpm] (specify on, High)",
        "N" => "6 [1]",
        "nPolePairs" => "4 [1]",
        "parameterization" => "1 [1]",
        "interp_method" => "opt.linear = linear (opt) [1]")
    if polar
        subtype = "fem_motor_dq0"
        settings["Inertia"] = "0 [kg*m^2]"
        settings["winding_type_dq0"] = "opt.wye = wye (opt) [1]"
        settings["param_dq0"] = "opt.Apolar = Apolar (opt) [1]"
        settings["expose_neutral_port"] = "opt.yes = yes (opt) [1]"
        settings["parks_type"] = "opt.QleadsD_AphaseToQaxis = QleadsD_AphaseToQaxis (opt) [1]"
        settings["L0"] = "0.5 [mH]"
        settings["magVec2"] = "[0 10 20] [A]"
        settings["betaVec2"] = "[-180 -90 0 90 180] [deg]"
        settings["xVec2"] = "[0 15 30 45 60 75 90] [deg]"
        flux = [0.004 * (i + cospi(n / 3)) for i in 1:3, column in 1:5, n in 0:6]
        torque = [i * sinpi(n / 3) for i in 1:3, column in 1:5, n in 0:6]
        settings["fluxA_IBX"] = data_entry(folder, "a_flux", flux, "Wb")
        settings["Torque_IBX"] = data_entry(folder, "torque", torque, "N*m")
        settings["loss_param"] = "opt.tabulated = tabulated (opt) [1]"
        for (number, part) in enumerate(("rotor", "stator"))
            for (index, suffix) in enumerate(("h", "J", "ex"))
                key = part * "LossCoeff_k_" * suffix * "_IB"
                values = [100number + 10index + i + 0.1column for i in 1:3, column in 1:5]
                unit = ("W/Hz", "W/Hz^2", "W/Hz^1.50000")[index]
                settings[key] = data_entry(folder, key, values, unit)
            end
        end
    else
        subtype = "fem_motor_3D"
        settings["Inertia"] = "0.02 [kg*m^2]"
        settings["winding_type"] = "opt.wye = wye (opt) [1]"
        settings["interp_method"] = "opt.smooth = smooth (opt) [1]"
        settings["idVec"] = "[-10 0 10] [A]"
        settings["iqVec"] = "[-8 -4 0 4 8] [A]"
        settings["xVec"] = "[0 20 40 60] [deg]"
        for (index, key) in enumerate(("dfluxAdiaMatrix3D", "dfluxAdibMatrix3D", "dfluxAdicMatrix3D",
                                      "dfluxAdxMatrix3D", "TorqueMatrix3D"))
            values = [1000index + 100i + 10column + mod(n, 3) for i in 1:3, column in 1:5, n in 0:3]
            unit = ("Wb/A", "Wb/A", "Wb/A", "Wb/rad", "N*m")[index]
            settings[key] = data_entry(folder, key, values, unit)
        end
        settings["loss_param"] = "opt.empirical = empirical (opt) [1]"
        settings["f_losses"] = "120 [Hz]"
        settings["Isc_losses"] = "60 [A]"
        settings["losses_sc"] = "[2 3 4] [W]"
        settings["losses_oc"] = "[5 6 7] [W]"
    end
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### $path")
        println(io, "library: ", Examples.FEM_MACHINE_LIBRARY)
        println(io, "  (ssc 부품: ee.electromech.pmsm.fem_motor.$subtype)")
        for (key, value) in settings
            println(io, "  $key: $value")
        end
        for (index, port) in enumerate(("L1", "L2", "L3", "L4", "R1", "R2"))
            println(io, "  $port: n$index")
        end
    end
    return Examples.read_netlist(folder), path
end

@testset "FEM 모터 표와 계측 단자" begin
    for polar in (true, false)
        mktempdir() do folder
            netlist, path = motor_fixture(folder, polar)
            block = netlist.blocks[path]
            warnings = String[]
            params = Examples.component_parameters(netlist, block, "fem_parameterized_pmsm", warnings)
            nodes = ["a", "b", "c", "neutral", "shaft", "body"]
            Examples.fem_check_start!(warnings, netlist, block, params, nodes, [])
            @test length(warnings) == (polar ? 1 : 0)
            if polar
                for (pair, speed, confirmed) in [
                        (["shaft", "body"], 3pi, true),
                        (["body", "shaft"], -3pi, true),
                        (["body", "shaft"], 3pi, false),
                        (["shaft", "body"], 3.001pi, false),
                        (["shaft", "other"], 3pi, false)]
                    empty!(warnings)
                    drive = Dict{String, Any}("type" => "controlled_angular_velocity_source", "input_values" => [speed])
                    source = (; params=drive, nodes=pair)
                    Examples.fem_check_start!(warnings, netlist, block, params, nodes, [source])
                    @test isempty(warnings) == confirmed
                end
                empty!(warnings)
                live = (; params=Dict("type" => "controlled_angular_velocity_source"), nodes=nodes[5:6])
                Examples.fem_check_start!(warnings, netlist, block, params, nodes, [live])
                @test length(warnings) == 1
            end
            params, shape = Examples.fit_component(params)
            @test length(shape.outputs) == 8
            @test Examples.port_roles(params["type"], shape, 6, block, params) == [(:node, i) for i in 1:6]
            params["name"] = "motor"
            params["nodes"] = last.(block.ports)
            io = IOBuffer()
            TOML.print(io, params)
            decoded = TOML.parse(String(take!(io)))
            motor = NuriNetwork.lane_component_from_params(decoded, "fem_parameterized_pmsm")
            @test motor.resistance_Ohm ≈ 0.046
            @test last(NuriNetwork.initial_states(motor)) ≈ -pi / 12
            @test motor.instrumented
            if polar
                @test motor.parameterization == :flux_a_polar
                @test motor.pole_pairs == 4
                @test motor.park_offset_rad ≈ pi / 8
                @test motor.inertia_kg_m2 == 0
                @test motor.zero_inductance_H ≈ 0.0005
                @test size(motor.tables[:torque].values) == (3, 5, 7)
                @test motor.tables[:torque].values[3, 4, 2] ≈ 3sinpi(1 / 3)
                @test motor.tables[:loss_rotor_hysteresis].values[2, 4] ≈ 112.4
                @test motor.tables[:loss_stator_excess].values[1, 4] ≈ 231.4
            else
                @test motor.parameterization == :derivative_3d
                @test motor.pole_pairs == 6
                @test motor.tables[:a_slope].smooth
                @test motor.inertia_kg_m2 == 0.02
                @test NuriNetwork.initial_states(motor)[4] ≈ 3pi
                @test motor.iron_loss == :empirical
                @test motor.open_circuit_losses_W == [5, 6, 7]
                @test motor.short_circuit_losses_W == [2, 3, 4]
                for (i, key) in enumerate((:a_slope, :b_slope, :c_slope, :angle_slope, :torque))
                    @test motor.tables[key].values[3, 2, 3] == 1000i + 322
                end
            end
            probe_columns = ["Motor|i_c|A", "Motor|electrical_torque|N*m", "Motor|angular_velocity|rad/s",
                "Motor|torque|N*m", "Motor|Vm_losses|W", "Motor|iron_losses_rotor|W", "Else|i_a|A"]
            builder = (; probes=Dict{String, Vector{String}}())
            Examples.register_fem_outputs!(builder, (; path, params, shape), "net", 3, probe_columns)
            @test length(builder.probes) == 4
            @test builder.probes[probe_columns[1]] == ["net:6"]
            @test builder.probes[probe_columns[2]] == ["net:7"]
            @test builder.probes[probe_columns[3]] == ["net:11"]
            @test builder.probes[probe_columns[polar ? 6 : 5]] == ["net:8"]
            for (key, value) in (("i_d", "3 [A] (specify on, High)"), ("loss_param", "other"),
                                 ("#ssc", "unknown"), ("Rs", "invalid"), ("Inertia", "NaN [kg*m^2]"))
                original = block.parameters[key]
                block.parameters[key] = value
                @test_throws Examples.UnsupportedBlock Examples.fem_example_parameters(netlist, block)
                block.parameters[key] = original
            end
            key = polar ? "fluxA_IBX" : "dfluxAdiaMatrix3D"
            block.parameters[key] = "[1 2 3] [Wb]"
            @test_throws Examples.UnsupportedBlock Examples.fem_example_parameters(netlist, block)
            delete!(block.parameters, key)
            @test_throws Examples.UnsupportedBlock Examples.fem_example_parameters(netlist, block)
        end
    end
end

# 하위 시스템 경계 너머의 직접 연결만 상수 속도로 옮긴다.
@testset "초기 회전 속도를 정하는 상수 연결" begin
    mktempdir() do folder
        model = basename(folder)
        outer = "$model/Test"
        inner = "$outer/Source"
        source = "$model/Speed"
        outer_input = "$outer/Speed"
        inner_input = "$inner/Speed"
        converter = "$inner/To physical signal"
        open(joinpath(folder, model * ".netlist.txt"), "w") do io
            println(io, "## 블록")
            println(io, "### $source")
            println(io, "type: Constant")
            println(io, "  Value: 2100")
            println(io, "### $outer_input")
            println(io, "type: Inport")
            println(io, "  Port: 2")
            println(io, "### $inner_input")
            println(io, "type: Inport")
            println(io, "  Port: 3")
            println(io, "### $converter")
            println(io, "library: nesl_utility/Simulink-PS Converter")
            println(io, "  Unit: rpm")
            println(io, "  FilteringAndDerivatives: zero")
            println(io, "## 신호")
            println(io, "$source:1 -> $outer:2")
            println(io, "$outer_input:1 -> $inner:3")
            println(io, "$inner_input:1 -> $converter:1")
        end
        netlist = Examples.read_netlist(folder)
        builder = (; netlist)
        device = netlist.blocks[converter]
        @test Examples.fixed_speed(builder, device) ≈ 70pi
        settings = netlist.blocks[outer_input].parameters
        for (key, value) in (("Unit", "rad/s"), ("SampleTime", "0.1"), ("IsBusElementPort", "on"),
                ("LatchByDelayingOutsideSignal", "on"), ("LatchInputForFeedbackSignals", "on"),
                ("OutputFunctionCall", "on"))
            settings[key] = value
            @test isnothing(Examples.fixed_speed(builder, device))
            delete!(settings, key)
        end
        push!(netlist.duplicates, source)
        @test isnothing(Examples.fixed_speed(builder, device))
        empty!(netlist.duplicates)
        netlist.sources[(outer, 2)] = (inner_input, 1)
        @test isnothing(Examples.fixed_speed(builder, device))
        netlist.sources[(outer, 2)] = (source, 2)
        @test isnothing(Examples.fixed_speed(builder, device))
        delete!(netlist.sources, (outer, 2))
        @test isnothing(Examples.fixed_speed(builder, device))
        netlist.sources[(converter, 1)] = (source, 1)
        @test Examples.fixed_speed(builder, device) ≈ 70pi
        device.parameters["FilteringAndDerivatives"] = "filter"
        @test isnothing(Examples.fixed_speed(builder, device))
    end
end

@testset "FEM 모터의 측정 저항과 적분 오차" begin
    motor = Dict{String, Any}("type" => "fem_parameterized_pmsm", "winding" => "wye",
        "nodes" => ["a", "b", "c", "n", "shaft", "support"])
    resistor = Dict{String, Any}("type" => "resistor", "R" => 1e6, "nodes" => ["a", "n"])
    networks = Dict("net" => [motor, resistor])
    builder = (; components=networks, netlist=(; model="test_motor"))
    @test Examples.example_absolute_tolerance(builder, nothing) == 1e-10
    @test Examples.example_absolute_tolerance(builder, 2e-7) == 2e-7
    @test Examples.example_absolute_tolerance(builder, 2e-13) == 2e-13
    resistor["nodes"] = ["n", "c"]
    @test Examples.example_absolute_tolerance(builder, nothing) == 1e-10
    resistor["R"] = 50.0
    @test Examples.example_absolute_tolerance(builder, nothing) == 1e-8
    resistor["R"] = 1e6
    for pair in (["n", "other"], ["n", "shaft"], ["a", "b"], ["n", "n"])
        resistor["nodes"] = pair
        @test Examples.example_absolute_tolerance(builder, nothing) == 1e-8
    end
    resistor["nodes"] = ["a", "n"]
    networks["net"] = [motor]
    networks["other"] = [resistor]
    @test Examples.example_absolute_tolerance(builder, nothing) == 1e-8
end

end
