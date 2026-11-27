# 접합 전압 제한, CLI 기록과 무할당 풀이를 검증한다.

@testset "10. Newton 접합 전압 제한" begin
    empty_range = 1:0
    local_view = LocalView([1, 0], empty_range, empty_range, empty_range, empty_range, empty_range)
    function step_scale(diode, old_voltage_V, change_V)
        p = NetworkPoint([old_voltage_V], Float64[], Float64[], 0.0)
        return newton_step_scale(diode, local_view, p, [-change_V])
    end
    diode = c21_shockley()
    @test abs(step_scale(diode, 0.5, 2.0) - 26e-3 * log(1 + 2 / 26e-3) / 2) <= 1e-14

    old_voltage_V = -7.3e7
    change_V = 7.3e7 + 0.7
    limited_V = 26e-3 * log(0.7 / 26e-3)
    expected_scale = (limited_V - old_voltage_V) / change_V
    # 전압으로 되돌릴 때 상쇄 오차가 생기므로 걸음 비율을 직접 비교한다.
    @test abs(step_scale(diode, old_voltage_V, change_V) - expected_scale) <= eps(expected_scale)
    @test step_scale(diode, 0.5, 0.04) == 1
    @test step_scale(diode, -0.1, 0.2) == 1
    @test step_scale(diode, 0.8, -0.1) == 1

    thermal_voltage_V = 1.380649e-23 * 298.15 / 1.602176634e-19
    high_saturation = ExponentialDiode(; saturation_current_A=0.026, emission_coefficient=26e-3 / thermal_voltage_V)
    @test step_scale(high_saturation, -1.0, 0.995) == 1
end

@testset "11. 전기 CLI와 API 기록 일치" begin
    rc_ramp, _, _ = component_case(Val(6))
    # 숫자 리터럴을 TOML과 동일하게 써 적응 적분기의 허용 오차를 비트까지 맞춘다.
    dopri5 = ELECTRICAL_METHODS[1][2](; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    bdf = ELECTRICAL_METHODS[2][2](; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    ndf = ELECTRICAL_METHODS[3][2]()
    examples = (
        ("c21_diode", circuit_system(c21_network(ideal_diode())), 500e-6, 99, dopri5),
        ("rectifier", circuit_system(rectifier_network()), 40e-3, 79, bdf),
        ("rc_ramp", rc_ramp, 5e-3, 100, ndf),
    )
    for (name, system, t_end, n_steps, method) in examples
        @testset "$name" begin
            case_path = joinpath(REPO, "examples", "system", name * ".toml")
            case = load_case(case_path)
            case_result = run_case(case)
            api_result = simulate(system, method; t_end, n_steps)
            @test case_result.t == api_result.t
            @test case_result.names == api_result.names
            @test case_result.outputs == api_result.outputs
            @test case_result.events == api_result.events

            cli = joinpath(REPO, "bin", "nuri.jl")
            command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
            expected = "Case: $name (system)\n" * result_summary(case, api_result) * "\n"
            @test read(command, String) == expected
        end
    end

    for (kind, options, available) in (
            ("unknown", (;), "ac_voltage_source"),
            ("diode", (model="missing",), "piecewise_linear"),
            ("resistor", (capacitance=1,), "R"),
            ("diode", (model="exponential", Vf=1), "IS"))
        params = Dict{String, Any}("name" => "invalid", "type" => kind, "nodes" => ["a", "ground"])
        for (key, value) in pairs(options)
            params[String(key)] = value
        end
        error = try
            NuriSystem.BLOCK_TYPES["electrical_network"](
                Dict("name" => "circuit", "type" => "electrical_network", "component" => [params]))
        catch exception
            exception
        end
        @test error isa ArgumentError
        @test occursin("available:", sprint(showerror, error))
        @test occursin(available, sprint(showerror, error))
    end
end

# 시뮬레이션이 새로 만든 작업 공간을 시험 안에서만 관찰한다.
struct CountedNetwork{B <: NetworkBlock} <: Block
    block::B
    captured::Base.RefValue{NuriNetwork.NetworkWorkspace}
end

NuriSystem.n_inputs(block::CountedNetwork) = n_inputs(block.block)
NuriSystem.n_outputs(block::CountedNetwork) = n_outputs(block.block)
NuriSystem.n_states(block::CountedNetwork) = n_states(block.block)
NuriSystem.initial_state(block::CountedNetwork) = initial_state(block.block)
NuriSystem.has_direct_feedthrough(block::CountedNetwork) = has_direct_feedthrough(block.block)
NuriSystem.n_events(block::CountedNetwork) = n_events(block.block)
NuriSystem.event_directions(block::CountedNetwork) = event_directions(block.block)
NuriSystem.event_terminal(block::CountedNetwork) = event_terminal(block.block)
NuriSystem.simulation_derivatives!(dx, block::CountedNetwork, x, u, t, work, workspace) =
    simulation_derivatives!(dx, block.block, x, u, t, work, workspace)
NuriSystem.simulation_output!(y, block::CountedNetwork, x, u, t, work, workspace) =
    NuriSystem.simulation_output!(y, block.block, x, u, t, work, workspace)
NuriSystem.event_values!(g, block::CountedNetwork, x, u, t, work) = event_values!(g, block.block, x, u, t, work)
NuriSystem.apply_event!(x, block::CountedNetwork, u, t, index, work) = apply_event!(x, block.block, u, t, index, work)
NuriSystem.refresh_mode!(work, block::CountedNetwork, x, u, t) = refresh_mode!(work, block.block, x, u, t)
NuriSystem.start_mode!(work, block::CountedNetwork, x, u, t, x_probe, u_probe, t_probe) =
    start_mode!(work, block.block, x, u, t, x_probe, u_probe, t_probe)

function NuriSystem.simulation_internal_state(block::CountedNetwork)
    work = NuriSystem.simulation_internal_state(block.block)
    block.captured[] = work
    return work
end

function simulate_counted(original, method, t_end)
    captured = Ref{NuriNetwork.NetworkWorkspace}()
    counted = CountedNetwork(only(original.blocks), captured)
    system = BlockSystem()
    add_block!(system, "circuit", counted)
    result = simulate(system, method; t_end, n_steps=100)
    return captured[].factorization_count, length(result.events)
end

function electrical_allocations(block)
    work = NuriSystem.simulation_internal_state(block)
    x = [1e-3, 0.01]
    u = Float64[]
    dx = zeros(n_states(block))
    y = zeros(n_outputs(block))
    g = zeros(n_events(block))
    refresh_mode!(work, block, x, u, 0.0)
    simulation_derivatives!(dx, block, x, u, 1e-9, work, nothing)
    NuriSystem.simulation_output!(y, block, x, u, 2e-9, work, nothing)
    event_values!(g, block, x, u, 3e-9, work)
    # 세 호출 모두 새 시각에서 대수 풀이를 한다.
    derivative_bytes = @allocated simulation_derivatives!(dx, block, x, u, 1e-6, work, nothing)
    output_bytes = @allocated NuriSystem.simulation_output!(y, block, x, u, 2e-6, work, nothing)
    guard_bytes = @allocated event_values!(g, block, x, u, 3e-6, work)
    return derivative_bytes, output_bytes, guard_bytes
end

@testset "12. 할당과 LU 분해 재사용" begin
    diode = PiecewiseLinearDiode(; forward_voltage_V=0.01, on_resistance_Ohm=5, off_conductance_S=1e-6)
    bytes = electrical_allocations(NetworkBlock(c21_network(diode)))
    @test bytes == (0, 0, 0)

    e1, t_end, _ = component_case(Val(1))
    bdf = electrical_method(ELECTRICAL_METHODS[2][2], 1e-8)
    e1_count, _ = simulate_counted(e1, bdf, t_end)
    @test e1_count == 1

    dopri5 = electrical_method(ELECTRICAL_METHODS[1][2], 1e-8)
    ideal_count, events = simulate_counted(circuit_system(c21_network(ideal_diode())), dopri5, 500e-6)
    @test events == 150
    @test ideal_count <= 2 * events + 4
    println("C21 할당 [byte]: $bytes, LU 분해: E1 $e1_count, C21 $ideal_count (사건 $events)")
end
