# 055b 부품의 조립, 모드, 적분과 CLI 경로를 검증한다.
using Random: MersenneTwister
using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "electrical_variable_fixtures.jl"))
using .ElectricalVariableFixtures
using .ElectricalVariableFixtures: REFERENCE_LIMITS

function variable_local_point(component, rng)
    port_count = length(port_domains(component))
    internal_count = component_internals(component)
    state_count = component_states(component)
    input_count = component_inputs(component)
    guard_count = component_guards(component)
    view = LocalView(collect(1:port_count), port_count + 1:port_count + internal_count,
        1:state_count, 1:input_count, 1:0, 1:guard_count)
    z = 4 .* rand(rng, port_count + internal_count) .- 2
    x = 4 .* rand(rng, state_count) .- 2
    u = 2 .* rand(rng, input_count)
    if component isa ElectricalThermalResistor
        z[3] = 250 + 100 * rand(rng)
        x[1] = 250 + 100 * rand(rng)
    elseif component isa Memristor
        x[1] = rand(rng)
    end
    return view, NetworkPoint(z, x, u, 0.0)
end

function check_variable_jacobian(component, view, point, mode)
    count = length(point.z)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, component, view, point, mode)

    # 상태와 입력을 고정하고 대수 미지수마다 중앙 차분을 구한다.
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
        evaluate!(upper, scratch, component, view, point, mode)
        point.z[i] = original - step
        fill!(lower, 0)
        fill!(scratch, 0)
        evaluate!(lower, scratch, component, view, point, mode)
        difference[:, i] = (upper - lower) / (2 * step)
        point.z[i] = original
    end
    @test all(abs.(jacobian - difference) .<= 1e-8 .* max.(1, abs.(jacobian)))
end

function variable_component_bytes(component, view, point, mode)
    residual = zeros(length(point.z))
    jacobian = zeros(length(point.z), length(point.z))
    dx = zeros(length(point.x))
    values = zeros(length(view.guards))

    evaluate!(residual, jacobian, component, view, point, mode)
    state_derivatives!(dx, component, view, point, mode)
    guards!(values, component, view, point, mode)
    evaluate_bytes = @allocated evaluate!(residual, jacobian, component, view, point, mode)
    derivative_bytes = @allocated state_derivatives!(dx, component, view, point, mode)
    guard_bytes = @allocated guards!(values, component, view, point, mode)
    return evaluate_bytes, derivative_bytes, guard_bytes
end

function solve_variable_circuit(circuit, method; linear_solver=:auto)
    system = build_electrical_variable_system(circuit; linear_solver)
    return simulate(system, method; t_end=circuit.stop_s, n_steps=100)
end

function variable_event_times()
    # C1: sin(ωt) = 1/2. C2: sin(ωt) = −0.4. 두 회로 모두 두 주기를 기록한다.
    switch_angles = (π / 6, 5π / 6)
    clamp_angle = asin(0.4)
    resistor_angles = (π + clamp_angle, 2π - clamp_angle)
    switch_times_s = [(angle + 2π * cycle) / (2π * 50) for cycle in 0:1 for angle in switch_angles]
    resistor_times_s = [(angle + 2π * cycle) / (2π * 100) for cycle in 0:1 for angle in resistor_angles]
    return switch_times_s, resistor_times_s
end

function variable_series_outputs(component, method; control=nothing)
    network = PhysicalNetwork()
    add_component!(network, "Vs", DCVoltageSource(; voltage_V=1), "s", "ground")
    add_component!(network, "R", Resistor(; resistance_Ohm=10), "s", "a")
    add_component!(network, "I", CurrentSensor(), "a", "b")
    if component isa ElectricalThermalResistor
        add_component!(network, "RT", component, "b", "ground", "h")
        add_component!(network, "INS", PerfectInsulator(), "h")
    else
        add_component!(network, "RV", component, "b", "ground")
    end
    add_component!(network, "V", VoltageSensor(), "b", "ground")
    circuit = (; network, control, stop_s=0.01)
    return solve_variable_circuit(circuit, method).outputs["net"]
end

function variable_cli_case(index; parameterization=:time_constant)
    component = twoports_case_component
    if index == 2
        components = (
            component("Vs", "dc_voltage_source", ("s", "ground"); v0=1),
            component("I", "current_sensor", ("s", "a")),
            component("RV", "variable_resistor", ("a", "c"); Rmin=10),
            twoports_cli_capacitor("C", ("c", "ground"), 10e-6),
            component("V", "voltage_sensor", ("c", "ground")),
        )
        return twoports_case_text("C2", 0.02, components) * """

            [[block]]
            name = "vT"
            type = "sine_wave"
            amplitude = 100
            bias = 50
            frequency_SI = 100

            [[connection]]
            from = "vT:1"
            to = "net:1"
            """
    elseif index == 3
        components = (
            component("Is", "ac_current_source", ("a", "ground"); amp=0.01, shift=0, frequency=1),
            component("M", "memristor", ("a", "ground"); Ra=1, Rb=100, Q0=0.01, x0=0.5, pwindow=2.0),
            component("V", "voltage_sensor", ("a", "ground")),
        )
        return twoports_case_text("C3", 2.0, components)
    elseif index == 4
        components = (
            component("Vs", "dc_voltage_source", ("s", "ground"); v0=1),
            component("R1", "resistor", ("s", "a"); R=10),
            component("I1", "current_sensor", ("a", "b")),
            component("MI", "mutual_inductor", ("b", "ground", "c", "ground"); L1=10e-3, L2=4e-3, k=0.9, i1=0, i2=0),
            component("I2", "current_sensor", ("d", "c")),
            component("R2", "resistor", ("d", "ground"); R=5),
        )
        return twoports_case_text("C4", 5e-3, components)
    end

    components = (
        component("Vs", "dc_voltage_source", ("s", "ground"); v0=1),
        component("I", "current_sensor", ("s", "a")),
        component("RT", "thermal_resistor", ("a", "ground", "h"); R0=10, T0=298.15,
            alpha=4e-3, thermalMassParameterization=repr(string(parameterization)), tc=10, K_d=1e-3,
            mass=2.6316e-5, cp=380, T=300),
        component("INS", "perfect_insulator", ("h",)),
        component("T", "temperature_sensor", ("h", "ground")),
    )
    return twoports_case_text("C5", 10.0, components)
end

@testset "055b 전기 가변 소자" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError ElectricalSwitch(; closed_resistance_Ohm=0)
        @test_throws ArgumentError ElectricalSwitch(; open_conductance_S=0)
        @test_throws ArgumentError ElectricalSwitch(; threshold=NaN)
        @test_throws ArgumentError VariableResistor(; minimum_resistance_Ohm=-1)
        @test_throws ArgumentError Memristor(; resistance_a_Ohm=0)
        @test_throws ArgumentError Memristor(; transition_charge_C=-1)
        @test_throws ArgumentError Memristor(; initial_fraction=1.5)
        @test_throws ArgumentError Memristor(; window_exponent=0)
        @test_throws ArgumentError Memristor(; window_exponent=1.5)
        @test_throws ArgumentError MutualInductor(; L1_H=0)
        @test_throws ArgumentError MutualInductor(; coupling=1)
        @test_throws ArgumentError MutualInductor(; coupling=-1)
        @test_throws ArgumentError ElectricalThermalResistor(; nominal_resistance_Ohm=0)
        @test_throws ArgumentError ElectricalThermalResistor(; reference_temperature_K=0)
        @test_throws ArgumentError ElectricalThermalResistor(; time_constant_s=0)
        @test_throws ArgumentError ElectricalThermalResistor(; parameterization=:other)
        @test_throws ArgumentError ElectricalThermalResistor(; initial_temperature_K=Inf)
        @test_throws ArgumentError ElectricalThermalResistor(; parameterization=:mass, dissipation_factor_W_K=0)
        @test_throws ArgumentError ElectricalThermalResistor(; parameterization=:time_constant, specific_heat_J_kg_K=Inf)

        @test ElectricalSwitch().threshold == 0.5
        @test VariableResistor().minimum_resistance_Ohm == 0
        @test Memristor().initial_fraction == 0
        @test MutualInductor().coupling == 0.9
        @test ElectricalThermalResistor().initial_temperature_K == 300
        @test VariableResistor(; minimum_resistance_Ohm=0).minimum_resistance_Ohm == 0
        @test initial_states(Memristor(; initial_fraction=0)) == [0.0]
        @test initial_states(Memristor(; initial_fraction=1)) == [1.0]
        @test Memristor(; window_exponent=2.0).window_exponent == 2
        @test MutualInductor(; coupling=-0.5).coupling == -0.5
        @test ElectricalThermalResistor(; temperature_coefficient_1_K=-1e-3).temperature_coefficient_1_K == -1e-3
    end

    electrical_pair = (Electrical, Electrical)
    structure_cases = (
        (ElectricalSwitch(), 0, 0, 1, 1, electrical_pair, true),
        (VariableResistor(), 1, 0, 1, 1, electrical_pair, false),
        (Memristor(), 1, 1, 0, 0, electrical_pair, false),
        (MutualInductor(), 0, 2, 0, 0, (Electrical, Electrical, Electrical, Electrical), true),
        (ElectricalThermalResistor(), 2, 1, 0, 1, (Electrical, Electrical, Thermal), false),
    )

    @testset "2. 구조와 열 용량" begin
        for (component, internals, states, inputs, guards, domains, linear) in structure_cases
            @test component_internals(component) == internals
            @test component_states(component) == states
            @test component_inputs(component) == inputs
            @test component_guards(component) == guards
            @test port_domains(component) == domains
            @test is_linear(component) == linear
            @test !has_state_dependent_coefficients(component)
        end
        @test initial_mode(ElectricalSwitch()) == 0
        @test initial_mode(VariableResistor()) == 1
        @test initial_mode(ElectricalThermalResistor()) == 1
        @test guard_directions(ElectricalSwitch()) == (1,)
        @test guard_directions(VariableResistor()) == (0,)
        @test guard_directions(ElectricalThermalResistor()) == (0,)
        @test momentum_states(ElectricalThermalResistor()) == (1,)
        @test ElectricalThermalResistor().heat_capacity_J_K ≈ 0.01 rtol=1e-12
        @test ElectricalThermalResistor(; parameterization=:mass).heat_capacity_J_K ≈ 0.01000008 rtol=1e-12
    end

    @testset "3. 해석적 Jacobian과 중앙 차분" begin
        rng = MersenneTwister(57)
        for (component, _, _, _, guards, _, _) in structure_cases
            @testset "$(typeof(component))" begin
                view, point = variable_local_point(component, rng)
                for mode in 0:guards
                    check_variable_jacobian(component, view, point, mode)
                end
            end
        end
    end

    @testset "4. C1~C5 기준해" begin
        for i in 1:5
            circuit = electrical_variable_circuit(i)
            reference = electrical_variable_reference(i)
            for (method_index, method_type) in enumerate((DormandPrince, BDF, NDF))
                @testset "C$i $method_type" begin
                    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                    result = solve_variable_circuit(circuit, method)
                    error = electrical_variable_relative_error(result.outputs["net"], reference.outputs)
                    @test error <= REFERENCE_LIMITS[i][method_index][3]
                end
            end
        end
    end

    @testset "5. 희소와 조밀 회로망" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for i in 1:5
            circuit = electrical_variable_circuit(i)
            dense = solve_variable_circuit(circuit, method; linear_solver=:dense).outputs["net"]
            sparse = solve_variable_circuit(circuit, method; linear_solver=:sparse).outputs["net"]
            @test maximum(abs, sparse - dense) <= 1e-10 * max(1, maximum(abs, dense))
        end
    end

    @testset "6. 사건 시각" begin
        for (i, expected_s) in enumerate(variable_event_times())
            circuit = electrical_variable_circuit(i)
            for method_type in (BDF, DormandPrince)
                @testset "C$i $method_type" begin
                    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                    events = solve_variable_circuit(circuit, method).events
                    @test length(events) == 4
                    @test all(abs(event.time_s - expected) <= 1e-9 for (event, expected) in zip(events, expected_s))
                end
            end
        end
    end

    @testset "7. 모드 경계" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        switch = ElectricalSwitch()
        view = LocalView([1, 2], 1:0, 1:0, 1:1, 1:0, 1:1)
        point = NetworkPoint(zeros(2), Float64[], [switch.threshold], 0.0)
        @test settled_mode(switch, view, point, 1) == 0
        point.u[1] = switch.threshold + 1e-12
        @test settled_mode(switch, view, point, 0) == 1

        shorted = variable_series_outputs(VariableResistor(), method; control=Constant(0))
        @test maximum(abs, shorted[1, :] .- 0.1) <= 1e-12
        @test maximum(abs, shorted[2, :]) <= 1e-12
        clamped = variable_series_outputs(VariableResistor(; minimum_resistance_Ohm=10), method; control=Constant(5))
        @test maximum(abs, clamped[1, :] .- 1 / 20) <= 1e-12

        thermal = ElectricalThermalResistor(; temperature_coefficient_1_K=-0.01, reference_temperature_K=298.15,
            initial_temperature_K=400)
        thermal_view = LocalView([1, 0, 2], 3:4, 1:1, 1:0, 1:0, 1:1)
        thermal_point = NetworkPoint(zeros(4), initial_states(thermal), Float64[], 0.0)
        @test settled_mode(thermal, thermal_view, thermal_point, 1) == 0
        outputs = variable_series_outputs(thermal, method)
        @test maximum(abs, outputs[1, :] .- 0.1) <= 1e-12
        @test maximum(abs, outputs[2, :]) <= 1e-12
    end

    @testset "8. 멤리스터 포화" begin
        network = PhysicalNetwork()
        current_A = 0.01
        memristor = Memristor(; initial_fraction=0.5)
        add_component!(network, "Is", DCCurrentSource(; current_A), "a", "ground")
        add_component!(network, "M", memristor, "a", "ground")
        add_component!(network, "V", VoltageSensor(), "a", "ground")
        method = BDF(; relative_tolerance=1e-8)
        circuit = (; network, control=nothing, stop_s=5.0)
        voltage_V = solve_variable_circuit(circuit, method).outputs["net"][1, end]

        # 끝 전압으로부터 M = v/i와 ξ = (R_b − M)/(R_b − R_a)를 역산한다.
        resistance_Ohm = voltage_V / current_A
        fraction = (memristor.resistance_b_Ohm - resistance_Ohm) /
            (memristor.resistance_b_Ohm - memristor.resistance_a_Ohm)
        @test 0.99 <= fraction <= 1 + 1e-9
    end

    @testset "9. 할당 없는 조립, 미분과 감시 함수" begin
        rng = MersenneTwister(57)
        for (component, _, _, _, guards, _, _) in structure_cases
            view, point = variable_local_point(component, rng)
            for mode in 0:guards
                @test variable_component_bytes(component, view, point, mode) == (0, 0, 0)
            end
        end
    end

    @testset "10. CLI 케이스 파일과 API" begin
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        example = joinpath(REPO, "examples", "system", "switched_rc.toml")
        example_case = load_case(example)
        api_result = solve_variable_circuit(electrical_variable_circuit(1), method)
        @test run_case(example_case) == api_result

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $example`
        expected = "Case: switched_rc (system)\n" * result_summary(example_case, api_result) * "\n"
        @test read(command, String) == expected

        mktempdir() do directory
            path = joinpath(directory, "electrical_variable.toml")
            for i in 2:5
                write(path, variable_cli_case(i))
                api_result = solve_variable_circuit(electrical_variable_circuit(i), method)
                @test run_case(load_case(path)) == api_result
            end

            write(path, variable_cli_case(5; parameterization=:mass))
            mass_circuit = ElectricalVariableFixtures.circuit(Val(5); parameterization=:mass)
            @test run_case(load_case(path)) == solve_variable_circuit(mass_circuit, method)

            write(path, replace(read(example, String), "G_open = 1e-8" => "G_open = 0"))
            @test_throws ArgumentError run_case(load_case(path))
            write(path, replace(variable_cli_case(4), "k = 0.9" => "k = 1"))
            @test_throws ArgumentError run_case(load_case(path))
            write(path, variable_cli_case(5; parameterization=:other))
            @test_throws ArgumentError run_case(load_case(path))
        end
    end

    @testset "완전 결합 상호 인덕터" begin
        component = MutualInductor(; L1_H=2, L2_H=0.5, initial_current_1_A=3, initial_current_2_A=4, perfect_coupling=true)
        @test component_states(component) == 1
        @test component_internals(component) == 2
        # 자화 전류는 i₁ + √(L₂/L₁) i₂ = 3 + 0.5·4
        @test initial_states(component) ≈ [5.0]
        view, point = variable_local_point(component, MersenneTwister(77))
        check_variable_jacobian(component, view, point, nothing)

        # 계단 전압 V, 1차 저항 R₁, 2차 저항 R₂의 해석해.
        # 2차 전류가 i₂ = −n v₁/R₂이므로 v₁(1/R₁ + n²/R₂) + i_m = V/R₁, L₁ di_m/dt = v₁이다.
        path = tempname() * ".toml"
        write(path, """
        [case]
        name = "perfect-coupling"
        solver = "system"

        [simulation]
        method = "bdf"
        relative_tolerance = 1e-9
        absolute_tolerance = 1e-12
        t_end = 1.0
        n_steps = 20

        [[block]]
        name = "net"
        type = "physical_network"

        [[block.component]]
        name = "V"
        type = "dc_voltage_source"
        nodes = ["a", "ground"]
        v0 = 10.0

        [[block.component]]
        name = "R1"
        type = "resistor"
        nodes = ["a", "p"]
        R = 5.0

        [[block.component]]
        name = "T"
        type = "mutual_inductor"
        nodes = ["p", "ground", "s", "ground"]
        L1 = 2.0
        L2 = 0.5
        i1 = 0.0
        i2 = 0.0
        perfectCoupling = true

        [[block.component]]
        name = "R2"
        type = "resistor"
        nodes = ["s", "ground"]
        R = 1.0

        [[block.component]]
        name = "sensor"
        type = "voltage_sensor"
        nodes = ["s", "ground"]
        """)
        result = run_case(load_case(path))
        conductance_S = 1 / 5 + 0.25 / 1
        time_constant_s = 2.0 * conductance_S
        expected_V = @. 0.5 * 2.0 / conductance_S * exp(-result.t / time_constant_s)
        @test result.outputs["net"][1, :] ≈ expected_V rtol=1e-7
    end
end
