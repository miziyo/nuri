# 종속 상태의 닫힌 해, 오류, 시작 모드와 풀이당 할당을 검증한다.

include(joinpath(REPO, "benchmarks", "dependent_state_fixtures.jl"))
using .DependentStateFixtures: dependent_case, traced_network, dependent_count

@testset "019. 3. 종속 상태 회로 네 가지" begin
    method = electrical_method(ELECTRICAL_METHODS[1][2], 1e-10)
    cases = ((:rc, 3e-11, ((1, 2),)), (:rl, 3e-11, ((1, 2),)),
        (:rlc, 1e-10, ((1, 2), (3, 4))), (:ac, 3e-10, ()))
    for (name, limit, pairs) in cases
        @testset "$name" begin
            network, t_end, exact = dependent_case(Val(name))
            system, _ = traced_network(network)
            states = simulate(system, method; t_end, n_steps=100).outputs["circuit"]
            reference = exact(t_end)
            @test maximum(abs.(states[:, end] - reference)) <= limit * maximum(abs, reference)
            for (first_state, second_state) in pairs
                @test maximum(abs.(states[first_state, :] - states[second_state, :])) <= 1e-13
            end
        end
    end
end

@testset "019. 4. 정칙인 병렬 커패시터" begin
    network, t_end, exact = dependent_case(Val(:rc); resistance_Ohm=1e-3)
    system, trace = traced_network(network)
    method = electrical_method(ELECTRICAL_METHODS[1][2], 1e-10)
    states = simulate(system, method; t_end, n_steps=100).outputs["circuit"]
    reference = exact(t_end)
    @test dependent_count(trace) == 0
    @test maximum(abs.(states[:, end] - reference)) <= 2e-3 * maximum(abs, reference)
end

@testset "019. 5. 지원하지 않는 제약" begin
    method = electrical_method(ELECTRICAL_METHODS[1][2], 1e-10)
    network, t_end, _ = dependent_case(Val(:rc); initial_voltage_V=1.0)
    @test_throws ArgumentError("inconsistent dependent states at t = 0.0") simulate(
        circuit_system(network), method; t_end, n_steps=100)

    driven = PhysicalNetwork()
    add_component!(driven, "V", ControlledVoltageSource(), "out", "ground")
    add_component!(driven, "C", Capacitor(; series_resistance_Ohm=0), "out", "ground")
    @test_throws ArgumentError("dependent states driven by inputs are not supported (input derivatives are unknown)") simulate(
        voltage_ramp_system(driven, 1.0), method; t_end, n_steps=100)

    # 044: 비선형 회로망 (지수 다이오드가 있는 RC)의 종속 상태를 지원한다. 두 커패시터 전압은 같다.
    nonlinear, _, _ = dependent_case(Val(:rc))
    add_component!(nonlinear, "D", ExponentialDiode(), "out", "ground")
    nonlinear_system, _ = traced_network(nonlinear)
    nonlinear_states = simulate(nonlinear_system, method; t_end, n_steps=100).outputs["circuit"]
    @test maximum(abs.(nonlinear_states[1, :] - nonlinear_states[2, :])) <= 1e-12
end

function dependent_allocations(block, work)
    x = initial_state(block)
    u = Float64[]
    dx = zeros(n_states(block))
    y = zeros(n_outputs(block))
    g = zeros(n_events(block))
    simulation_derivatives!(dx, block, x, u, 0.0, work, nothing)
    NuriSystem.simulation_output!(y, block, x, u, 1e-9, work, nothing)
    event_values!(g, block, x, u, 2e-9, work)
    derivative_bytes = @allocated simulation_derivatives!(dx, block, x, u, 3e-9, work, nothing)
    output_bytes = @allocated NuriSystem.simulation_output!(y, block, x, u, 4e-9, work, nothing)
    guard_bytes = @allocated event_values!(g, block, x, u, 5e-9, work)
    return derivative_bytes, output_bytes, guard_bytes
end

@testset "019. 6. 시작 탐침으로 켜지는 다이오드" begin
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "a")
    add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "a", "ground")
    diode = add_component!(network, "D", ideal_diode(), "a", "b")
    add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=0), "b", "ground")
    add_component!(network, "uA", VoltageSensor(), "a", "ground")
    add_component!(network, "uB", VoltageSensor(), "b", "ground")
    system, trace = traced_network(network)
    method = electrical_method(ELECTRICAL_METHODS[1][2], 1e-10)
    t_end = 6e-6
    result = simulate(system, method; t_end, n_steps=100)
    exact_V = 1 - exp(-t_end / 3e-6)
    @test maximum(abs.(result.outputs["circuit"][:, end] .- exact_V)) <= 1e-9 * exact_V
    @test isempty(result.events)
    work = trace.captured[]
    @test work.modes[diode] == 1
    @test dependent_count(trace) == 1
    @test dependent_allocations(trace.block, work) == (0, 0, 0)
    @test work.factorization_count == 2
end

@testset "019. 모드 준비 실패 뒤 재시도" begin
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "a")
    add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "a", "ground")
    add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=0), "b", "ground")
    add_component!(network, "C3", Capacitor(; initial_voltage_V=1, series_resistance_Ohm=0), "c", "ground")
    first_diode = add_component!(network, "D1", ideal_diode(), "a", "b")
    second_diode = add_component!(network, "D2", ideal_diode(), "b", "c")
    block = NetworkBlock(network)
    work = NuriSystem.simulation_internal_state(block)
    x = initial_state(block)
    u = Float64[]
    dx = zeros(length(x))
    work.modes[first_diode] = 1
    simulation_derivatives!(dx, block, x, u, 0.0, work, nothing)
    expected = copy(dx)

    # D2가 켜지면 b와 c의 서로 다른 전압이 새 제약과 맞지 않는다.
    work.modes[second_diode] = 1
    @test_throws ArgumentError("inconsistent dependent states at t = 0.0") simulation_derivatives!(
        dx, block, x, u, 0.0, work, nothing)
    work.modes[second_diode] = 0
    simulation_derivatives!(dx, block, x, u, 0.0, work, nothing)
    @test dx == expected
end
