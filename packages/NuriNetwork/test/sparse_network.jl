# 조밀·희소 경로를 같은 모델, 적분기, 기록 시각에서 비교한다.

include(joinpath(REPO, "benchmarks", "sparse_network_fixtures.jl"))
using .SparseNetworkFixtures
using .MechanicalFixtures: build_model

const SparsePathWorkspace = Union{NuriNetwork.NetworkWorkspace, NuriNetwork.SparseNetworkWorkspace}

struct NetworkPathTrace{B <: NetworkBlock} <: Block
    block::B
    work::Base.RefValue{SparsePathWorkspace}
    dependent::Base.RefValue{Bool}
    record_state::Bool
end

NetworkPathTrace(block, record_state=false) =
    NetworkPathTrace(block, Ref{SparsePathWorkspace}(), Ref(false), record_state)

NuriSystem.n_inputs(trace::NetworkPathTrace) = n_inputs(trace.block)
NuriSystem.n_states(trace::NetworkPathTrace) = n_states(trace.block)
NuriSystem.initial_state(trace::NetworkPathTrace) = initial_state(trace.block)
NuriSystem.has_direct_feedthrough(trace::NetworkPathTrace) = has_direct_feedthrough(trace.block)
NuriSystem.n_events(trace::NetworkPathTrace) = n_events(trace.block)
NuriSystem.event_directions(trace::NetworkPathTrace) = event_directions(trace.block)
NuriSystem.event_terminal(trace::NetworkPathTrace) = event_terminal(trace.block)
NuriSystem.derivative_dependencies(trace::NetworkPathTrace) = NuriSystem.derivative_dependencies(trace.block)

function NuriSystem.n_outputs(trace::NetworkPathTrace)
    return n_outputs(trace.block) + (trace.record_state ? n_states(trace.block) : 0)
end

function NuriSystem.output_dependencies(trace::NetworkPathTrace)
    rows, inputs = NuriSystem.output_dependencies(trace.block)
    if trace.record_state
        return vcat([[i] for i in 1:n_states(trace.block)], rows),
            vcat([Int[] for _ in 1:n_states(trace.block)], inputs)
    end
    return rows, inputs
end

function NuriSystem.simulation_internal_state(trace::NetworkPathTrace)
    work = NuriSystem.simulation_internal_state(trace.block)
    trace.work[] = work
    return work
end

function observe_dependent_state!(trace, work)
    if work isa NuriNetwork.NetworkWorkspace && work.reduction !== nothing
        trace.dependent[] = size(work.reduction.left_null, 2) > 0
    end
    return nothing
end

function NuriSystem.simulation_derivatives!(dx, trace::NetworkPathTrace, x, u, t, work, workspace)
    simulation_derivatives!(dx, trace.block, x, u, t, work, workspace)
    return observe_dependent_state!(trace, work)
end

function NuriSystem.simulation_output!(y, trace::NetworkPathTrace, x, u, t, work, workspace)
    if trace.record_state
        copyto!(y, 1, x, 1, length(x))
        y = view(y, (length(x) + 1):length(y))
    end
    NuriSystem.simulation_output!(y, trace.block, x, u, t, work, workspace)
    return observe_dependent_state!(trace, work)
end

function NuriSystem.event_values!(g, trace::NetworkPathTrace, x, u, t, work)
    event_values!(g, trace.block, x, u, t, work)
    return observe_dependent_state!(trace, work)
end

NuriSystem.apply_event!(x, trace::NetworkPathTrace, u, t, index, work) =
    apply_event!(x, trace.block, u, t, index, work)

function NuriSystem.refresh_mode!(work, trace::NetworkPathTrace, x, u, t)
    refresh_mode!(work, trace.block, x, u, t)
    return observe_dependent_state!(trace, work)
end

function NuriSystem.start_mode!(work, trace::NetworkPathTrace, x, u, t, x_probe, u_probe, t_probe)
    start_mode!(work, trace.block, x, u, t, x_probe, u_probe, t_probe)
    return observe_dependent_state!(trace, work)
end

function network_from_fixture(block)
    network = PhysicalNetwork()
    for i in eachindex(block.components)
        nodes = [node == 0 ? "ground" : "node$node" for node in block.views[i].nodes]
        # 열액체 동반 절점 (접미사 "#T")은 add_component!가 다시 만들므로 사용자 절점만 넘긴다.
        suffixes = port_node_suffixes(block.components[i])
        user_nodes = [nodes[k] for k in eachindex(nodes) if isempty(suffixes[k])]
        add_component!(network, block.names[i], block.components[i], user_nodes...)
    end
    return network
end

function trace_fixture_system(system, solver; record_state=false)
    traced = BlockSystem()
    traces = NetworkPathTrace[]
    for (name, block) in zip(system.names, system.blocks)
        if block isa NetworkBlock
            block = NetworkBlock(network_from_fixture(block); linear_solver=solver)
            trace = NetworkPathTrace(block, record_state)
            push!(traces, trace)
            add_block!(traced, name, trace)
        else
            add_block!(traced, name, block)
        end
    end
    merge!(traced.connections, system.connections)
    return traced, only(traces)
end

function trace_results_match(sparse_result, dense_result; tolerance=1e-9)
    @test sparse_result.t == dense_result.t
    @test sparse_result.names == dense_result.names
    for name in dense_result.names
        expected = dense_result.outputs[name]
        actual = sparse_result.outputs[name]
        @test size(actual) == size(expected)
        @test maximum(abs, actual - expected; init=0.0) <= tolerance * max(1.0, maximum(abs, expected; init=0.0))
    end
    @test length(sparse_result.events) == length(dense_result.events)
    for (actual, expected) in zip(sparse_result.events, dense_result.events)
        @test (actual.block, actual.index) == (expected.block, expected.index)
        @test abs(actual.time_s - expected.time_s) <= tolerance * max(1.0, abs(expected.time_s))
    end
end

function compare_network_paths(system, method, t_end, n_steps; tolerance=1e-9, record_state=false)
    dense_system, dense_trace = trace_fixture_system(system, :dense; record_state)
    sparse_system, sparse_trace = trace_fixture_system(system, :sparse; record_state)
    dense = simulate(dense_system, method; t_end, n_steps)
    sparse = simulate(sparse_system, method; t_end, n_steps)
    trace_results_match(sparse, dense; tolerance)
    work = sparse_trace.work[]
    @test (work.dense_entries > 0) == dense_trace.dependent[]
    return dense, sparse, work
end

function two_capacitor_switch_network(source=DCVoltageSource())
    network = PhysicalNetwork()
    add_component!(network, "V", source, "source", "ground")
    add_component!(network, "R", Resistor(), "source", "a")
    add_component!(network, "C1", Capacitor(; capacitance_F=1e-6, series_resistance_Ohm=0), "a", "ground")
    add_component!(network, "D", ideal_diode(), "a", "b")
    add_component!(network, "C2", Capacitor(; capacitance_F=2e-6, series_resistance_Ohm=0), "b", "ground")
    add_component!(network, "uA", VoltageSensor(), "a", "ground")
    add_component!(network, "uB", VoltageSensor(), "b", "ground")
    return network
end

function assembly_comparison_networks()
    parallel_voltage = PhysicalNetwork()
    add_component!(parallel_voltage, "V", DCVoltageSource(), "out", "ground")
    add_component!(parallel_voltage, "C", Capacitor(; series_resistance_Ohm=0), "out", "ground")

    series_inductors = PhysicalNetwork()
    add_component!(series_inductors, "V", DCVoltageSource(), "source", "ground")
    add_component!(series_inductors, "L1", Inductor(; inductance_H=1e-3, parallel_conductance_S=0), "source", "m")
    add_component!(series_inductors, "L2", Inductor(; inductance_H=2e-3, parallel_conductance_S=0), "m", "out")
    add_component!(series_inductors, "R", Resistor(), "out", "ground")

    series_current = PhysicalNetwork()
    add_component!(series_current, "I", DCCurrentSource(; current_A=1e-3), "out", "ground")
    add_component!(series_current, "L", Inductor(; parallel_conductance_S=0), "out", "ground")

    parallel_diode = PhysicalNetwork()
    add_component!(parallel_diode, "V", DCVoltageSource(), "source", "ground")
    add_component!(parallel_diode, "R", Resistor(), "source", "out")
    add_component!(parallel_diode, "D", ideal_diode(), "out", "ground")
    add_component!(parallel_diode, "C", Capacitor(; series_resistance_Ohm=0), "out", "ground")
    return parallel_capacitors(0), parallel_voltage, series_inductors, series_current, parallel_diode
end

function compare_assembly_paths()
    method = electrical_method(BDF, 1e-8)
    for (i, network) in enumerate(assembly_comparison_networks())
        @testset "017b 조립 $i" begin
            system = circuit_system(network)
            if i in (2, 4)
                # 기존 두 모델은 초기 제약이 맞지 않아 기록을 만들기 전에 실패한다.
                for solver in (:dense, :sparse)
                    traced, _ = trace_fixture_system(system, solver)
                    @test_throws "inconsistent dependent states" simulate(traced, method; t_end=10e-3, n_steps=100)
                end
            else
                compare_network_paths(system, method, 10e-3, 100; record_state=true)
            end
        end
    end
end

@testset "022. 5. 경로 일치" begin
    dopri = electrical_method(DormandPrince, 1e-10)
    for (name, diode) in (
            ("ideal", ideal_diode()),
            ("pwl", PiecewiseLinearDiode(; forward_voltage_V=0.01, on_resistance_Ohm=5, off_conductance_S=1e-6)),
            ("shockley", c21_shockley()),
            ("cutoff", c21_shockley(; cutoff=true)))
        @testset "C21 $name" begin
            compare_network_paths(circuit_system(c21_network(diode)), dopri, 500e-6, 5000)
        end
    end
    @testset "정류기" begin
        compare_network_paths(circuit_system(rectifier_network()), dopri, 40e-3, 4000)
    end
    for i in 1:7
        @testset "E$i" begin
            system, t_end, _ = component_case(Val(i))
            compare_network_paths(system, dopri, t_end, 100)
        end
    end
    for (name, t_end) in zip(("M1", "M2", "M3", "M4", "M5", "M6", "M7", "R1", "R2", "R3"),
            (1.0, 1.0, 0.2, 1.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0))
        @testset "$name" begin
            block, source_value = build_model(name)
            compare_network_paths(mechanical_system(block, source_value), dopri, t_end, 100)
        end
    end
    for (name, t_end) in zip(("G1", "L1", "W1", "W2", "S1", "S2", "P1", "P2"),
            (2.0, 1.0, 1.0, 1.0, 2.0, 2.0, 1.0, 1.0))
        @testset "$name" begin
            block, source_value = build_mechanism(name)
            compare_network_paths(mechanical_system(block, source_value), dopri, t_end, 100)
        end
    end
    for name in (:rc, :rl, :rlc, :ac)
        @testset "종속 상태 $name" begin
            network, t_end, _ = dependent_case(Val(name))
            compare_network_paths(circuit_system(network), dopri, t_end, 100; record_state=true)
            if name != :ac
                network, t_end, _ = dependent_case(Val(name); single=true)
                compare_network_paths(circuit_system(network), dopri, t_end, 100; record_state=true)
            end
        end
    end
    @testset "019 시작 탐침" begin
        compare_network_paths(circuit_system(two_capacitor_switch_network()), dopri, 6e-6, 100; record_state=true)
    end
    compare_assembly_paths()

    for path in readdir(joinpath(REPO, "examples", "system"); join=true)
        if !endswith(path, ".toml")
            continue
        end
        case = load_case(path)
        blocks = get(case.params, "block", [])
        if !any(block -> block["type"] in ("electrical_network", "physical_network"), blocks)
            continue
        end
        system = NuriSystem.system_from_case(case)
        @testset "예제 $(case.name)" begin
            options = case.params["simulation"]
            method = NuriSystem.simulation_method(options)
            compare_network_paths(system, method, options["t_end"], options["n_steps"])
        end
    end
end

@testset "022. 6. 상태 의존 구조" begin
    network = rc_grid_network(5)
    sparse = NetworkBlock(network; linear_solver=:sparse)
    dense = NetworkBlock(network; linear_solver=:dense)
    state_rows, _ = NuriSystem.derivative_dependencies(sparse)
    dense_rows, _ = NuriSystem.derivative_dependencies(dense)
    @test sum(length, state_rows) == 105
    @test sum(length, dense_rows) == 625

    # 힘 입력은 질량의 속도와 위치에 상태를 거쳐서만 닿으므로, 제어기와 이어도 대수 고리가 생기지 않는다.
    plant = PhysicalNetwork()
    add_component!(plant, "mass", Mass(; mass_kg=3.6, initial_velocity_m_s=10.0), "n1")
    add_component!(plant, "force", ControlledForceSource(), "n1", "ground")
    add_component!(plant, "sensor", TranslationalMotionSensor(), "n1", "ground")
    for linear_solver in (:dense, :sparse)
        block = NetworkBlock(plant; linear_solver)
        @test NuriSystem.n_inputs(block) == 1
        @test !NuriSystem.has_direct_feedthrough(block)
    end

    x = initial_state(sparse)
    u = Float64[]
    baseline = similar(x)
    perturbed = similar(x)
    work = NuriSystem.simulation_internal_state(sparse)
    simulation_derivatives!(baseline, sparse, x, u, 0.0, work, nothing)
    for column in eachindex(x)
        saved = x[column]
        x[column] += 1e-6
        # 기준점과 섭동점의 대수 초기값을 맞춰 이전 보정에서 남은 반올림 차이를 없앤다.
        fill!(work.z, 0.0)
        work.cached = false
        simulation_derivatives!(perturbed, sparse, x, u, 0.0, work, nothing)
        x[column] = saved
        for row in eachindex(x)
            difference = (perturbed[row] - baseline[row]) / 1e-6
            if difference != 0.0
                @test column in state_rows[row]
            end
        end
    end
end

@testset "022. 7. 특이 모드의 조밀 대체" begin
    dopri = electrical_method(DormandPrince, 1e-10)
    @testset "병렬 커패시터" begin
        system = circuit_system(parallel_capacitors(0))
        _, _, work = compare_network_paths(system, dopri, 6e-6, 100; tolerance=1e-12, record_state=true)
        @test work.using_dense
        @test work.dense.reduction !== nothing
    end
    @testset "2,000 미지수 한계" begin
        network = rc_grid_network(33)
        add_component!(network, "extra", Capacitor(; series_resistance_Ohm=0), "n1_1", "ground")
        block = NetworkBlock(network; linear_solver=:sparse)
        @test block.unknowns > 2000
        @test block.dependencies === nothing
        work = NuriSystem.simulation_internal_state(block)
        @test_throws "dependent states in large sparse networks" NuriNetwork.solve_network!(
            work, block, initial_state(block), Float64[], 0.0)
    end
    @testset "모드 전환" begin
        source = ACVoltageSource(; amplitude_V=1.0, frequency_Hz=50e3, shift_deg=90)
        network = two_capacitor_switch_network(source)
        add_component!(network, "Rb", Resistor(10.0), "b", "ground")
        dense, _, work = compare_network_paths(circuit_system(network), dopri, 60e-6, 100)
        @test length(dense.events) == 6
        reference_s = [3.443, 16.824, 22.563, 37.170, 42.518, 57.184] .* 1e-6
        @test maximum(abs, event_times(dense, "circuit") - reference_s) <= 0.5e-9
        @test work.dense_entries >= 2
        @test work.dense_exits >= 2
    end
end

struct DelayedConductance <: Component
    conductance_S::Float64
end

NuriNetwork.port_domains(::DelayedConductance) = (Electrical, Electrical)
NuriNetwork.is_linear(::DelayedConductance) = false

function NuriNetwork.evaluate!(F, J, component::DelayedConductance, view, point, mode)
    if point.t >= 2.0
        NuriNetwork.evaluate_dissipator!(F, J, view, point, component.conductance_S)
    end
    return nothing
end

@testset "022. 8. 비선형 도장으로 구조 확대" begin
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R1", Resistor(), "source", "a")
    add_component!(network, "C", Capacitor(; capacitance_F=1.0, series_resistance_Ohm=0), "a", "ground")
    add_component!(network, "G", DelayedConductance(2.0), "a", "b")
    add_component!(network, "R2", Resistor(), "b", "ground")
    add_component!(network, "a", VoltageSensor(), "a", "ground")
    add_component!(network, "b", VoltageSensor(), "b", "ground")
    method = electrical_method(DormandPrince, 1e-10)
    _, _, work = compare_network_paths(circuit_system(network), method, 3.0, 30)
    @test work.pattern_rebuilds >= 1
end

function sparse_rhs_allocations(system)
    rhs, x = NuriSystem.prepare_simulation(system)
    dx = similar(x)
    rhs(dx, x, 0.0)
    rhs(dx, x, 1e-6)
    cached = @allocated rhs(dx, x, 1e-6)
    fresh = @allocated rhs(dx, x, 2e-6)
    return cached, fresh
end

@testset "022. 9. 선형·비선형 우변의 할당" begin
    @test sparse_rhs_allocations(rc_grid_system(50)) == (0, 0)
    system = BlockSystem()
    add_block!(system, "circuit", NetworkBlock(rectifier_network(); linear_solver=:sparse))
    @test sparse_rhs_allocations(system) == (0, 0)
end

@testset "022. 10. 케이스 풀이기 선택" begin
    sample = joinpath(REPO, "examples", "system", "rc_grid_sparse.toml")
    case = load_case(sample)
    sparse = run_case(case)
    only(case.params["block"])["linear_solver"] = "dense"
    dense = run_case(case)
    @test maximum(abs, sparse.outputs["grid"] - dense.outputs["grid"]) <= 1e-11 * maximum(abs, dense.outputs["grid"])
    only(case.params["block"])["linear_solver"] = "fast"
    @test_throws ArgumentError run_case(case)
end

@testset "022. 11. 자동 선택 경계" begin
    network = PhysicalNetwork()
    for i in 1:99
        add_component!(network, "R$i", Resistor(), "n$i", "ground")
    end
    dense = NetworkBlock(network; linear_solver=:auto)
    @test dense.unknowns == 99
    @test NuriSystem.simulation_internal_state(dense) isa NuriNetwork.NetworkWorkspace
    add_component!(network, "R100", Resistor(), "n100", "ground")
    sparse = NetworkBlock(network; linear_solver=:auto)
    @test sparse.unknowns == 100
    @test NuriSystem.simulation_internal_state(sparse) isa NuriNetwork.SparseNetworkWorkspace
    @test_throws ArgumentError NetworkBlock(network; linear_solver=:fast)
end
