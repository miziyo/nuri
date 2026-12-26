# 이벤트 블록의 식, 모드 갱신, 케이스 파일과 API의 일치를 검증한다.

using NuriCore: load_case, run_case
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem
using Test

include("c21_system_fixtures.jl")

function test_event_output(block, x, u, mode)
    y = zeros(n_outputs(block))
    NuriSystem.simulation_output!(y, block, x, u, 0.0, mode, nothing)
    return y
end

@testset "기본 시작 모드는 현재 입력으로 갱신" begin
    block = Switch(0.5)
    started = NuriSystem.simulation_internal_state(block)
    refreshed = NuriSystem.simulation_internal_state(block)
    x = Float64[]
    u = [2.0, 0.8, -3.0]
    refresh_mode!(refreshed, block, x, u, 0.0)
    start_mode!(started, block, x, u, 0.0, x, [2.0, 0.3, -3.0], 1e-9)
    @test test_event_output(block, x, u, started) == test_event_output(block, x, u, refreshed) == [2.0]
end

@testset "뛴 입력이 문턱과 같을 때의 모드" begin
    # 앞 스위치가 0.5초에 1.4에서 2로 뛴다. 내림 블록은 다음 정수를 기다리지 않고 바로 2를 내야 한다.
    system = BlockSystem()
    add_block!(system, "ramp", Ramp(slope=1.0, start_time_s=0.0, initial_output=0.0))
    add_block!(system, "low", Constant(1.4))
    add_block!(system, "high", Constant(2.0))
    add_block!(system, "switch", Switch(0.5))
    add_block!(system, "floor", RoundingFunction(:floor))
    add_block!(system, "area", Integrator(0.0))
    connect!(system, ("high", 1), ("switch", 1))
    connect!(system, ("ramp", 1), ("switch", 2))
    connect!(system, ("low", 1), ("switch", 3))
    connect!(system, ("switch", 1), ("floor", 1))
    connect!(system, ("floor", 1), ("area", 1))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-9); t_end=1.0, n_steps=4)
    @test signal(result, "floor")[[2, 4, 5]] == [1.0, 2.0, 2.0]
    @test last(signal(result, "area")) ≈ 1.5 atol = 1e-8
end

@testset "감시 함수에 필요한 출력만 평가한다" begin
    # 스위치의 감시 함수는 입력을 정하는 앞쪽 블록만 있으면 된다.
    system = BlockSystem()
    add_block!(system, "ramp", Integrator(0.0))
    add_block!(system, "switch", Switch(0.5))
    add_block!(system, "upper", Constant(1.0))
    add_block!(system, "scaled", Gain(2.0))
    add_block!(system, "unrelated", Gain(3.0))
    add_block!(system, "after", Integrator(0.0))
    connect!(system, ("upper", 1), ("ramp", 1))
    connect!(system, ("ramp", 1), ("scaled", 1))
    connect!(system, ("ramp", 1), ("unrelated", 1))
    connect!(system, ("upper", 1), ("switch", 1))
    connect!(system, ("scaled", 1), ("switch", 2))
    connect!(system, ("upper", 1), ("switch", 3))
    connect!(system, ("switch", 1), ("after", 1))
    rhs, _ = NuriSystem.prepare_simulation(system)
    _, ranges, _, _ = NuriSystem.system_event_layout(system)
    steps = NuriSystem.guard_output_steps(rhs, ranges)
    # 스위치와 그 앞의 상수, 적분기, 이득: 4개. "unrelated"와 "after"는 빠진다.
    @test length(rhs.all_steps) == 6
    @test length(steps) == 4
    @test issubset(steps, rhs.all_steps)
end

@testset "상태만 읽는 출력으로 끊은 고리와 사건" begin
    # dx/dt = −2x가 0.5에 닿으면 스위치가 넘어간다. 고리의 상태 출력은 묶음보다 먼저 구하는 단계다.
    system = BlockSystem()
    add_block!(system, "gain", Gain(2.0))
    add_block!(system, "half", HalfDirectBlock())
    add_block!(system, "low", Constant(-1.0))
    add_block!(system, "switch", Switch(0.5))
    connect!(system, ("half", 1), ("gain", 1))
    connect!(system, ("gain", 1), ("half", 1))
    connect!(system, ("half", 1), ("switch", 1))
    connect!(system, ("half", 2), ("switch", 2))
    connect!(system, ("low", 1), ("switch", 3))
    rhs, _ = NuriSystem.prepare_simulation(system)
    _, ranges, _, _ = NuriSystem.system_event_layout(system)
    @test rhs.all_steps[findall(group -> group isa NuriSystem.StateOutputs, rhs.groups)] ⊆
        NuriSystem.guard_output_steps(rhs, ranges)
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=1.0, n_steps=4)
    # 스위치는 직접 전달 출력 2x가 0.5보다 클 때 x를 낸다.
    @test only(result.events).time_s ≈ log(4) / 2 rtol = 1e-8
    @test signal(result, "switch")[[1, end]] ≈ [1.0, -1.0]
end

@testset "새 블록의 식과 의존 구조" begin
    absolute = Abs()
    @test (n_inputs(absolute), n_outputs(absolute), n_states(absolute)) == (1, 1, 0)
    @test has_direct_feedthrough(absolute)
    @test n_events(absolute) == 0
    @test output_dependencies(absolute) == ([Int[]], [[1]])
    @test test_event_output(absolute, Float64[], [-2.0], nothing) == [2.0]

    switch = Switch(0.5)
    switch_mode = NuriSystem.simulation_internal_state(switch)
    @test (n_inputs(switch), n_outputs(switch), n_states(switch)) == (3, 1, 0)
    @test has_direct_feedthrough(switch)
    @test (n_events(switch), event_directions(switch), event_terminal(switch)) == (1, [0], [true])
    @test output_dependencies(switch) == ([Int[]], [[1, 2, 3]])
    @test test_event_output(switch, Float64[], [2.0, 0.8, -3.0], switch_mode) == [-3.0]
    refresh_mode!(switch_mode, switch, Float64[], [2.0, 0.8, -3.0], 0.0)
    @test test_event_output(switch, Float64[], [2.0, 0.3, -3.0], switch_mode) == [2.0]
    # u₂ = threshold이면 모드를 그대로 둔다 (문제 기록 1.19).
    refresh_mode!(switch_mode, switch, Float64[], [2.0, 0.5, -3.0], 0.0)
    @test test_event_output(switch, Float64[], [2.0, 0.5, -3.0], switch_mode) == [2.0]
    apply_event!(Float64[], switch, [2.0, 0.5, -3.0], 0.0, 1, switch_mode)
    @test test_event_output(switch, Float64[], [2.0, 0.5, -3.0], switch_mode) == [-3.0]
    refresh_mode!(switch_mode, switch, Float64[], [2.0, 0.5, -3.0], 0.0)
    @test test_event_output(switch, Float64[], [2.0, 0.5, -3.0], switch_mode) == [-3.0]
    apply_event!(Float64[], switch, [2.0, 0.5, -3.0], 0.0, 1, switch_mode)
    @test test_event_output(switch, Float64[], [2.0, 0.5, -3.0], switch_mode) == [2.0]
    guard = zeros(1)
    event_values!(guard, switch, Float64[], [2.0, 0.75, -3.0], 0.0, switch_mode)
    @test guard == [0.25]

    toggle = Toggle(; direction=1, initial=1.0)
    toggle_mode = NuriSystem.simulation_internal_state(toggle)
    @test (n_inputs(toggle), n_outputs(toggle), n_states(toggle)) == (1, 1, 0)
    @test !has_direct_feedthrough(toggle)
    @test (n_events(toggle), event_directions(toggle), event_terminal(toggle)) == (1, [1], [true])
    @test output_dependencies(toggle) == ([Int[]], [Int[]])
    @test test_event_output(toggle, Float64[], [-2.0], toggle_mode) == [1.0]
    event_values!(guard, toggle, Float64[], [-2.0], 0.0, toggle_mode)
    @test guard == [-2.0]
    apply_event!(Float64[], toggle, [0.0], 0.0, 1, toggle_mode)
    @test test_event_output(toggle, Float64[], [-2.0], toggle_mode) == [0.0]
    @test_throws ArgumentError Toggle(; direction=2)
    @test_throws ArgumentError Toggle(; initial=0.5)

    hit = HitCrossing(; direction=-1)
    @test (n_inputs(hit), n_outputs(hit), n_states(hit)) == (1, 1, 0)
    @test has_direct_feedthrough(hit)
    @test (n_events(hit), event_directions(hit), event_terminal(hit)) == (1, [-1], [false])
    @test output_dependencies(hit) == ([Int[]], [[1]])
    @test test_event_output(hit, Float64[], [-2.0], nothing) == [-2.0]
    event_values!(guard, hit, Float64[], [-2.0], 0.0, nothing)
    @test guard == [-2.0]
    @test_throws ArgumentError HitCrossing(; direction=2)

    limited = LimitedSecondOrderIntegrator(2.0, -1.0; lower_limit=1.0, rest_speed=0.1)
    mode = NuriSystem.simulation_internal_state(limited)
    @test (n_inputs(limited), n_outputs(limited), n_states(limited)) == (2, 2, 2)
    @test !has_direct_feedthrough(limited)
    @test (n_events(limited), event_directions(limited), event_terminal(limited)) == (2, [-1, 1], [true, true])
    @test derivative_dependencies(limited) == ([[2], Int[]], [Int[], [1]])
    @test output_dependencies(limited) == ([[1], [2]], [Int[], Int[]])
    x = initial_state(limited)
    @test x == [2.0, -1.0]
    @test test_event_output(limited, x, [3.0, 0.2], mode) == x
    dx = zeros(2)
    g = zeros(2)
    simulation_derivatives!(dx, limited, x, [3.0, 0.2], 0.0, mode, nothing)
    @test dx == [-1.0, 3.0]
    event_values!(g, limited, x, [3.0, 0.2], 0.0, mode)
    @test g == [1.0, -1.0]
    apply_event!(x, limited, [-3.0, 0.2], 0.0, 1, mode)
    @test x == [1.0, 0.2]
    apply_event!(x, limited, [-3.0, 0.05], 0.0, 1, mode)
    @test x == [1.0, 0.0]
    simulation_derivatives!(dx, limited, x, [-3.0, 0.05], 0.0, mode, nothing)
    @test dx == [0.0, 0.0]
    event_values!(g, limited, x, [-3.0, 0.05], 0.0, mode)
    @test g == [1.0, -3.0]
    apply_event!(x, limited, [3.0, 0.05], 0.0, 2, mode)
    simulation_derivatives!(dx, limited, x, [3.0, 0.05], 0.0, mode, nothing)
    @test dx == [0.0, 3.0]
    @test_throws ArgumentError LimitedSecondOrderIntegrator(-1.0, 0.0)
    @test_throws ArgumentError LimitedSecondOrderIntegrator(1.0, 0.0; rest_speed=-1.0)
    @test_throws ArgumentError LimitedSecondOrderIntegrator(1.0, Inf)
end

function event_switch_system(threshold=0.5)
    system = BlockSystem()
    add_block!(system, "upper", Constant(1.0))
    add_block!(system, "lower", Constant(-1.0))
    add_block!(system, "ramp", Integrator(0.0))
    add_block!(system, "switch", Switch(threshold))
    add_block!(system, "integral", Integrator(0.0))
    connect!(system, ("upper", 1), ("ramp", 1))
    connect!(system, ("upper", 1), ("switch", 1))
    connect!(system, ("ramp", 1), ("switch", 2))
    connect!(system, ("lower", 1), ("switch", 3))
    connect!(system, ("switch", 1), ("integral", 1))
    return system
end

@testset "램프에 연결한 Switch" begin
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    result = simulate(event_switch_system(), method; t_end=1.0, n_steps=10)
    @test abs(last(signal(result, "integral"))) < 1e-12
    @test length(result.events) == 1
    @test abs(only(result.events).time_s - 0.5) < 1e-14
    @test only(result.events).terminal
    @test event_signal(result, "switch", "switch") == [-1.0]
    @test_throws ArgumentError("unknown block missing") event_times(result, "missing")
    @test_throws ArgumentError("unknown block missing") event_signal(result, "switch", "missing")
    @test_throws ArgumentError("invalid output port switch:2") event_signal(result, "switch", "switch"; port=2)
end

@testset "걸음 끝에서 정확히 0이 되는 Switch 교차" begin
    # 램프가 기록 시각 0.5 s의 걸음 끝에서 임계값과 부동소수점 값까지 같아진다.
    # 사건 뒤 모드가 위쪽이어야 끝 적분값이 0이다 (문제 기록 1.19).
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    result = simulate(event_switch_system(0.4999999999999999), method; t_end=1.0, n_steps=10)
    @test length(result.events) == 1
    @test abs(only(result.events).time_s - 0.5) < 1e-14
    @test abs(last(signal(result, "integral"))) < 1e-12
end

@testset "진동의 Toggle과 HitCrossing" begin
    system = BlockSystem()
    add_block!(system, "position", Integrator(0.0))
    add_block!(system, "velocity", Integrator(1.0))
    add_block!(system, "acceleration", Gain(-1.0))
    add_block!(system, "toggle", Toggle(; direction=0))
    add_block!(system, "hit", HitCrossing(; direction=-1))
    connect!(system, ("velocity", 1), ("position", 1))
    connect!(system, ("position", 1), ("acceleration", 1))
    connect!(system, ("acceleration", 1), ("velocity", 1))
    connect!(system, ("position", 1), ("toggle", 1))
    connect!(system, ("position", 1), ("hit", 1))
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-10)
    result = simulate(system, method; t_end=10.0, n_steps=10)
    @test event_times(result, "toggle") ≈ [π, 2π, 3π] atol=1e-8 rtol=0
    @test event_times(result, "hit") ≈ [π, 3π] atol=1e-8 rtol=0
    @test last(signal(result, "toggle")) == 1.0
    @test event_signal(result, "hit", "toggle") == [0.0, 0.0]
end

function first_apex_height(result)
    acceleration = event_signal(result, "apex", "acceleration")
    heights = event_signal(result, "apex", "x")
    return heights[findfirst(<(0.0), acceleration)]
end

@testset "C21 케이스와 API" begin
    examples = joinpath(@__DIR__, "..", "..", "..", "examples", "system")
    bounce = run_case(load_case(joinpath(examples, "bouncing_ball.toml")))
    bounce_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    api_bounce = simulate(test_bounce_system(), bounce_method; t_end=30.0, n_steps=30)
    @test bounce == api_bounce
    @test hash(bounce) == hash(api_bounce)
    @test length(event_times(bounce, "ball")) == 243

    contact = run_case(load_case(joinpath(examples, "bouncing_ball_contact.toml")))
    contact_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    api_contact = simulate(test_contact_system(), contact_method; t_end=4.5, n_steps=45)
    @test contact == api_contact
    @test length(event_times(contact, "mode")) == 19
    @test event_signal(contact, "mode", "mode") == [isodd(i) ? 0.0 : 1.0 for i in 1:19]
    # 초기 높이 다음의 첫 비행 극대를 닫힌 해와 비교한다.
    reference_m = 2.494758649222167
    @test abs(first_apex_height(contact) - reference_m) / reference_m < 1e-6
    for method in (BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
            NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11))
        result = simulate(test_contact_system(), method; t_end=4.5, n_steps=45)
        @test length(event_times(result, "mode")) == 19
        @test abs(first_apex_height(result) - reference_m) / reference_m < 1e-4
    end

    existing = run_case(load_case(joinpath(examples, "thermal_rc_dopri5.toml")))
    @test isempty(existing.events)
    @test existing == SimulationResult(existing.t, existing.outputs, existing.names)
end

@testset "지원하지 않는 이벤트 설정" begin
    @test_throws ArgumentError("state events need method dopri5, bdf, ndf, euler, heun or rk4") simulate(event_switch_system(), UnsupportedEventMethod(); t_end=1.0, n_steps=10)
    system = build_test_cosimulation_accumulator()
    add_block!(system, "hit", HitCrossing())
    connect!(system, ("source", 1), ("hit", 1))
    @test_throws ArgumentError("state events cannot be combined with co-simulation blocks") simulate(system, DormandPrince(); t_end=1.0, n_steps=10)
    examples = joinpath(@__DIR__, "..", "..", "..", "examples", "system")
    case = load_case(joinpath(examples, "bouncing_ball_contact.toml"))
    toggle = only(block for block in case.params["block"] if block["type"] == "toggle")
    toggle["direction"] = "invalid"
    @test_throws ArgumentError("invalid event direction invalid; use falling, rising or either") run_case(case)
end
