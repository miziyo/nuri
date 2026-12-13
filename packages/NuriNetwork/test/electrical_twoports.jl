# 055a 부품의 구조, 조립, 적분과 케이스 파일 경로를 검증한다.
using Random: MersenneTwister
using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "electrical_twoports_fixtures.jl"))
using .ElectricalTwoportsFixtures

function twoports_gain_components(gain)
    return (
        RotationalElectromechanicalConverter(; constant_V_s_rad=gain),
        TranslationalElectromechanicalConverter(; constant_V_s_m=gain),
        VoltageControlledVoltageSource(; gain),
        VoltageControlledCurrentSource(; transconductance_S=gain),
        CurrentControlledVoltageSource(; transresistance_Ohm=gain),
        CurrentControlledCurrentSource(; gain),
    )
end

function twoports_structure_cases()
    electrical_pair = (Electrical, Electrical)
    electrical_twoports = (Electrical, Electrical, Electrical, Electrical)
    rotational_twoports = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
    translational_twoports = (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
    return (
        (FloatingReference(), 1, 1, (Electrical,)),
        (Gyrator(), 0, 0, electrical_twoports),
        (IdealTransformer(), 1, 0, electrical_twoports),
        (RotationalElectromechanicalConverter(), 1, 0, rotational_twoports),
        (TranslationalElectromechanicalConverter(), 1, 0, translational_twoports),
        (InfiniteResistance(), 0, 0, electrical_pair),
        (OpenCircuit(), 0, 0, (Electrical,)),
        (OpAmp(), 1, 0, (Electrical, Electrical, Electrical)),
        (VoltageControlledVoltageSource(), 1, 0, electrical_twoports),
        (VoltageControlledCurrentSource(), 0, 0, electrical_twoports),
        (CurrentControlledVoltageSource(), 2, 0, electrical_twoports),
        (CurrentControlledCurrentSource(), 1, 0, electrical_twoports),
    )
end

function twoports_local_point(component, rng)
    port_count = length(port_domains(component))
    internal_count = component_internals(component)
    state_count = component_states(component)
    empty_range = 1:0
    view = LocalView(collect(1:port_count), port_count + 1:port_count + internal_count,
        1:state_count, empty_range, empty_range, empty_range)
    z = 4 .* rand(rng, port_count + internal_count) .- 2
    x = 4 .* rand(rng, state_count) .- 2
    return view, NetworkPoint(z, x, Float64[], 0.0)
end

function check_twoports_jacobian(component, rng)
    view, point = twoports_local_point(component, rng)
    count = length(point.z)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, component, view, point, 0)

    # 상태는 고정하고 위치량과 내부 미지수를 하나씩 움직여 ∂F/∂z를 구한다.
    step = 1e-6
    upper = zeros(count)
    lower = zeros(count)
    scratch = zeros(count, count)
    difference = zeros(count, count)
    for i in eachindex(point.z)
        original = point.z[i]
        point.z[i] = original + step
        fill!(upper, 0)
        fill!(scratch, 0)
        evaluate!(upper, scratch, component, view, point, 0)
        point.z[i] = original - step
        fill!(lower, 0)
        fill!(scratch, 0)
        evaluate!(lower, scratch, component, view, point, 0)
        difference[:, i] = (upper - lower) / (2 * step)
        point.z[i] = original
    end
    @test all(abs.(jacobian - difference) .<= 1e-8 .* max.(1, abs.(jacobian)))
end

function check_twoports_power(component, rng; coupling=nothing)
    view, point = twoports_local_point(component, rng)
    # 이상 결합 식을 만족하는 점에서 각 포트가 부품에 공급하는 전력을 더한다.
    if coupling !== nothing
        point.z[1] = point.z[2] + coupling * (point.z[3] - point.z[4])
    end
    count = length(point.z)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, component, view, point, 0)
    power_W = point.z[1:4] .* residual[1:4]
    @test abs(sum(power_W)) <= 1e-12 * sum(abs, power_W)
end

function twoports_evaluate_bytes(component, view, point, mode)
    count = length(point.z)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, component, view, point, mode)
    return @allocated evaluate!(residual, jacobian, component, view, point, mode)
end

function twoports_derivative_bytes(component, view, point, mode)
    dx = zeros(length(point.x))
    state_derivatives!(dx, component, view, point, mode)
    return @allocated state_derivatives!(dx, component, view, point, mode)
end

function solve_twoports(name, method; linear_solver=:auto)
    circuit = electrical_twoports_circuit(name)
    system = build_electrical_twoports_system(circuit.network; linear_solver)
    result = simulate(system, method; t_end=circuit.stop_s, n_steps=100)
    return result, circuit.exact
end

function twoports_case_text(name, stop_s, components)
    header = """
        [case]
        name = "$name"
        solver = "system"

        [simulation]
        t_end = $stop_s
        n_steps = 100
        method = "bdf"
        relative_tolerance = 1e-8
        absolute_tolerance = 1e-11

        [[block]]
        name = "net"
        type = "physical_network"
        """
    return header * join(components)
end

function twoports_case_component(name, kind, nodes; parameters...)
    ports = repr(collect(nodes))
    text = """

        [[block.component]]
        name = "$name"
        type = "$kind"
        nodes = $ports
        """
    for (key, value) in parameters
        text *= "$key = $value\n"
    end
    return text
end

function twoports_cli_capacitor(name, nodes, capacitance_F)
    return twoports_case_component(name, "capacitor", nodes; c=capacitance_F, r=0, g=0, vc=0)
end

function twoports_cli_case(name)
    component = twoports_case_component
    if name == "A1"
        return (
            component("Vin", "dc_voltage_source", ("in", "ground"); v0=1),
            component("R1", "resistor", ("in", "m"); R=1e3),
            component("U", "op_amp", ("ground", "m", "o")),
            component("Rf", "resistor", ("m", "o"); R=10e3),
            twoports_cli_capacitor("C", ("m", "o"), 1e-6),
            component("Vo", "voltage_sensor", ("o", "ground")),
            component("IL", "current_sensor", ("o", "l")),
            component("RL", "resistor", ("l", "ground"); R=2e3),
        )
    elseif name == "A2"
        return (
            component("Vs", "dc_voltage_source", ("s", "ground"); v0=1),
            component("R", "resistor", ("s", "a"); R=100),
            component("I1", "current_sensor", ("a", "b")),
            component("Gy", "gyrator", ("b", "ground", "c", "ground"); G=0.01),
            twoports_cli_capacitor("C", ("c", "ground"), 1e-6),
            component("V2", "voltage_sensor", ("c", "ground")),
        )
    elseif name == "A3"
        return (
            component("Vs", "dc_voltage_source", ("s", "ground"); v0=10),
            component("R1", "resistor", ("s", "a"); R=10),
            component("I1", "current_sensor", ("a", "b")),
            component("T", "ideal_transformer", ("b", "ground", "c", "ground"); n=2),
            component("I2", "current_sensor", ("c", "d")),
            component("R2", "resistor", ("d", "e"); R=100),
            twoports_cli_capacitor("C", ("e", "ground"), 10e-6),
            component("VC", "voltage_sensor", ("e", "ground")),
        )
    elseif name == "A5"
        return (
            component("Vs", "dc_voltage_source", ("s", "ground"); v0=5),
            component("R", "resistor", ("s", "a"); R=4),
            component("I", "current_sensor", ("a", "b")),
            component("M", "translational_electromechanical_converter", ("b", "ground", "x", "ground"); K=2),
            component("m", "mass", ("x",); mass=0.05, v=0),
            component("k", "translational_spring", ("x", "ground"); spr_rate=400, x=0),
            component("c", "translational_damper", ("x", "ground"); D=0.5),
            component("S", "translational_motion_sensor", ("x", "ground")),
        )
    elseif name == "A10"
        return (
            component("Is", "dc_current_source", ("a", "b"); i0=1e-3),
            component("FA", "floating_reference", ("a",); C=1e-6, G_parasitic=1e-3),
            component("FB", "floating_reference", ("b",); C=1e-6, G_parasitic=1e-3),
            component("IR", "current_sensor", ("a", "r")),
            component("R", "resistor", ("r", "b"); R=2e3),
            component("V", "voltage_sensor", ("a", "b")),
        )
    end

    input_components = (
        component("Vs", "dc_voltage_source", ("s", "ground"); v0=1),
        component("R", "resistor", ("s", "a"); R=1e3),
    )
    if name == "A6"
        return (
            input_components...,
            twoports_cli_capacitor("C", ("a", "ground"), 1e-6),
            component("E", "voltage_controlled_voltage_source", ("a", "ground", "o", "ground"); K=5),
            component("I", "current_sensor", ("o", "l")),
            component("RL", "resistor", ("l", "ground"); R=500),
        )
    elseif name == "A7"
        return (
            input_components...,
            twoports_cli_capacitor("C", ("a", "ground"), 1e-6),
            component("G", "voltage_controlled_current_source", ("a", "ground", "o", "ground"); K=1e-3),
            component("I", "current_sensor", ("o", "l")),
            twoports_cli_capacitor("C2", ("l", "ground"), 2e-6),
            component("V", "voltage_sensor", ("l", "ground")),
        )
    elseif name == "A11"
        return (
            input_components...,
            component("Rinf", "infinite_resistance", ("s", "a")),
            twoports_cli_capacitor("C", ("a", "ground"), 1e-6),
            component("Open", "open_circuit", ("a",)),
            component("V", "voltage_sensor", ("a", "ground")),
        )
    end

    control_ports = ("a", "b", "o", "ground")
    if name == "A8"
        source = component("H", "current_controlled_voltage_source", control_ports; K=100)
    elseif name == "A9"
        source = component("F", "current_controlled_current_source", control_ports; K=3)
    else
        throw(ArgumentError("unknown electrical two-ports case $name"))
    end
    return (
        input_components...,
        source,
        twoports_cli_capacitor("C", ("b", "ground"), 1e-6),
        component("RL", "resistor", ("o", "ground"); R=500),
        component("V", "voltage_sensor", ("o", "ground")),
    )
end

function check_twoports_case_result(case_result, api_result)
    @test case_result.t == api_result.t
    @test case_result.names == api_result.names
    @test case_result.outputs == api_result.outputs
    @test case_result.events == api_result.events
end

@testset "055a 전기 기준 소자와 두 단자쌍" begin
    structure_cases = twoports_structure_cases()

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError FloatingReference(; capacitance_F=0)
        @test_throws ArgumentError FloatingReference(; parasitic_conductance_S=-1)
        @test_throws ArgumentError Gyrator(; conductance_S=0)
        @test_throws ArgumentError IdealTransformer(; winding_ratio=0)
        @test_throws ArgumentError IdealTransformer(; winding_ratio=-2)
        for value in (NaN, Inf)
            @test_throws ArgumentError RotationalElectromechanicalConverter(; constant_V_s_rad=value)
            @test_throws ArgumentError TranslationalElectromechanicalConverter(; constant_V_s_m=value)
        end
        @test_throws ArgumentError VoltageControlledVoltageSource(; gain=NaN)
        @test_throws ArgumentError CurrentControlledCurrentSource(; gain=Inf)
        @test RotationalElectromechanicalConverter(; constant_V_s_rad=-0.1).constant_V_s_rad == -0.1
        @test TranslationalElectromechanicalConverter(; constant_V_s_m=-0.1).constant_V_s_m == -0.1
        for gain in (0, -2)
            @test VoltageControlledVoltageSource(; gain).gain == gain
            @test VoltageControlledCurrentSource(; transconductance_S=gain).transconductance_S == gain
            @test CurrentControlledVoltageSource(; transresistance_Ohm=gain).transresistance_Ohm == gain
            @test CurrentControlledCurrentSource(; gain).gain == gain
        end
    end

    @testset "2. 구조와 기본값" begin
        for (component, internal_count, state_count, domains) in structure_cases
            @test component_internals(component) == internal_count
            @test component_states(component) == state_count
            @test port_domains(component) == domains
            @test is_linear(component)
        end
        @test initial_states(FloatingReference()) == [0.0]
    end

    @testset "3. 해석적 Jacobian과 중앙 차분" begin
        rng = MersenneTwister(55)
        for i in (1, 2, 3, 6, 7, 8)
            component = first(structure_cases[i])
            check_twoports_jacobian(component, rng)
        end
        for gain in (0.37, -1.3)
            for component in twoports_gain_components(gain)
                check_twoports_jacobian(component, rng)
            end
        end
    end

    @testset "4. A1~A11 해석해" begin
        for i in 1:11
            name = "A$i"
            limits = ElectricalTwoportsFixtures.reference_limits(name)
            for (method_index, method_type) in enumerate((DormandPrince, BDF, NDF))
                @testset "$name $method_type" begin
                    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                    result, exact = solve_twoports(name, method)
                    reference = reduce(hcat, map(exact, result.t))
                    @test electrical_twoports_relative_error(result.outputs["net"], reference) <= limits[method_index][3]
                end
            end
        end
    end

    @testset "5. 희소와 조밀 회로망" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for i in 1:11
            name = "A$i"
            dense, _ = solve_twoports(name, method; linear_solver=:dense)
            sparse, _ = solve_twoports(name, method; linear_solver=:sparse)
            outputs = dense.outputs["net"]
            difference = maximum(abs, sparse.outputs["net"] - outputs)
            @test difference <= 1e-10 * max(1, maximum(abs, outputs))
        end
    end

    @testset "6. 손실 없는 결합" begin
        rng = MersenneTwister(56)
        check_twoports_power(Gyrator(; conductance_S=0.37), rng)
        check_twoports_power(IdealTransformer(; winding_ratio=0.37), rng; coupling=0.37)
        for coupling in (0.37, -1.3)
            rotational = RotationalElectromechanicalConverter(; constant_V_s_rad=coupling)
            translational = TranslationalElectromechanicalConverter(; constant_V_s_m=coupling)
            check_twoports_power(rotational, rng; coupling)
            check_twoports_power(translational, rng; coupling)
        end
    end

    @testset "7. 할당 없는 조립과 미분" begin
        rng = MersenneTwister(55)
        for (component, _, _, _) in structure_cases
            view, point = twoports_local_point(component, rng)
            @test twoports_evaluate_bytes(component, view, point, 0) == 0
        end
        component = FloatingReference()
        view, point = twoports_local_point(component, rng)
        @test twoports_derivative_bytes(component, view, point, 0) == 0
    end

    @testset "8. CLI 케이스 파일과 API" begin
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result, _ = solve_twoports("A4", method)
        example = joinpath(REPO, "examples", "system", "dc_motor.toml")
        example_case = load_case(example)
        check_twoports_case_result(run_case(example_case), api_result)

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example`
        expected = "Case: dc_motor (system)\n" * result_summary(example_case, api_result) * "\n"
        @test read(command, String) == expected

        mktempdir() do directory
            for name in ("A1", "A2", "A3", "A5", "A6", "A7", "A8", "A9", "A10", "A11")
                circuit = electrical_twoports_circuit(name)
                text = twoports_case_text(name, circuit.stop_s, twoports_cli_case(name))
                path = joinpath(directory, "$name.toml")
                write(path, text)
                api_result, _ = solve_twoports(name, method)
                check_twoports_case_result(run_case(load_case(path)), api_result)
            end

            path = joinpath(directory, "invalid.toml")
            invalid_gyrator = twoports_case_component("Gy", "gyrator", ("a", "ground", "b", "ground"); G=0)
            write(path, twoports_case_text("A2", 5e-4, (invalid_gyrator,)))
            @test_throws ArgumentError run_case(load_case(path))
            invalid_reference = twoports_case_component("FA", "floating_reference", ("a",); C=-1)
            write(path, twoports_case_text("A10", 2.5e-3, (invalid_reference,)))
            @test_throws ArgumentError run_case(load_case(path))
        end
    end
end
