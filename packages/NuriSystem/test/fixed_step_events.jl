# 되돌림, 사건 순서, 격자 기록과 고정 간격 케이스를 검증한다.

using Test
using NuriCore: ConvergenceError, load_case, run_case
import NuriODE
using NuriODE: DormandPrince
using NuriSystem

struct UnsupportedEventMethod <: NuriODE.ODEMethod end

function fixed_test_ball_system(; linear_drag)
    system = BlockSystem()
    add_block!(system, "ball", LimitedSecondOrderIntegrator(10.0, 0.0; lower_limit=0.0, rest_speed=0.0))
    if linear_drag
        add_block!(system, "drag", Gain(-0.1))
    end
    add_block!(system, "gravity", Constant(-9.81))
    if linear_drag
        add_block!(system, "acceleration", Sum([1, 1]))
        connect!(system, ("ball", 2), ("drag", 1))
        connect!(system, ("drag", 1), ("acceleration", 1))
        connect!(system, ("gravity", 1), ("acceleration", 2))
        connect!(system, ("acceleration", 1), ("ball", 1))
    else
        connect!(system, ("gravity", 1), ("ball", 1))
    end
    add_block!(system, "restitution", Gain(-0.9))
    connect!(system, ("ball", 2), ("restitution", 1))
    connect!(system, ("restitution", 1), ("ball", 2))
    return system
end

function fixed_test_ramp_system(initial_value)
    system = BlockSystem()
    add_block!(system, "one", Constant(1))
    add_block!(system, "x", Integrator(initial_value))
    connect!(system, ("one", 1), ("x", 1))
    return system
end

function fixed_test_ramp_guard!(system, name, threshold)
    offset_name = name * "_threshold"
    add_block!(system, offset_name, Constant(threshold))
    add_block!(system, name, Sum([1, -1]))
    connect!(system, ("x", 1), (name, 1))
    connect!(system, (offset_name, 1), (name, 2))
    return nothing
end

function fixed_test_apex_height_m(result)
    # 처음 높이 10 m 다음의 극대는 첫 비행 꼭대기의 높이다.
    accelerations_m_s2 = event_signal(result, "apex", "acceleration")
    heights_m = event_signal(result, "apex", "x")
    return heights_m[findfirst(<(0.0), accelerations_m_s2)]
end

function fixed_test_first_drag_bounce_s()
    return setprecision(BigFloat, 256) do
        gravity_m_s2 = BigFloat("9.81")
        drag_per_s = BigFloat("0.1")
        initial_height_m = BigFloat(10)
        gravity_speed_m_s = gravity_m_s2 / drag_per_s
        t = sqrt(2 * initial_height_m / gravity_m_s2)
        # x(t) = 0을 속도 v(t) = dx/dt를 써서 Newton 법으로 푼다.
        for iteration in 1:200
            decay = exp(-drag_per_s * t)
            height_m = initial_height_m + gravity_speed_m_s * (1 - decay) / drag_per_s - gravity_speed_m_s * t
            speed_m_s = gravity_speed_m_s * (decay - 1)
            dt = height_m / speed_m_s
            t -= dt
            if abs(dt) < big"1e-60"
                break
            end
        end
        return Float64(t)
    end
end

@testset "고정 간격 상태 이벤트" begin
    examples = joinpath(@__DIR__, "..", "..", "..", "examples", "system")

    @testset "1. 되돌림 정확도" begin
        gravity_m_s2 = 9.81
        first_time_s = sqrt(2 * 10 / gravity_m_s2)
        impact_speed_m_s = sqrt(2 * gravity_m_s2 * 10)
        reference_s = [first_time_s]
        for n in 1:4
            rebound_speed_m_s = 0.9^n * impact_speed_m_s
            push!(reference_s, last(reference_s) + 2 * rebound_speed_m_s / gravity_m_s2)
        end
        system = fixed_test_ball_system(; linear_drag=false)
        for method in (Heun(), RK4()), n_steps in (1200, 1197)
            result = simulate(system, method; t_end=12, n_steps)
            @test maximum(abs, event_times(result, "ball")[1:5] - reference_s) <= 1e-11
        end
    end

    @testset "2. 격자 사건" begin
        system = fixed_test_ramp_system(-0.5)
        add_block!(system, "toggle", Toggle(; direction=1))
        connect!(system, ("x", 1), ("toggle", 1))
        result = simulate(system, Euler(); t_end=1, n_steps=8)
        @test length(result.events) == 1
        @test only(result.events).time_s == 0.5
        @test signal(result, "toggle")[5] == 0.0
        @test signal(result, "toggle")[6] == 1.0
        @test only(event_signal(result, "toggle", "toggle")) == 0.0
    end

    @testset "3. 한 걸음 안의 사건 두 개" begin
        system = fixed_test_ramp_system(0.0)
        fixed_test_ramp_guard!(system, "guard_a", 0.3)
        fixed_test_ramp_guard!(system, "guard_b", 0.35)
        add_block!(system, "A", Toggle(; direction=1))
        add_block!(system, "B", Toggle(; direction=1))
        connect!(system, ("guard_a", 1), ("A", 1))
        connect!(system, ("guard_b", 1), ("B", 1))
        result = simulate(system, Euler(); t_end=1, n_steps=1)
        @test [event.block for event in result.events] == ["A", "B"]
        @test maximum(abs, [event.time_s for event in result.events] - [0.3, 0.35]) <= 1e-15
        @test last(signal(result, "A")) == 1.0
        @test last(signal(result, "B")) == 1.0
    end

    @testset "4. 동시 사건" begin
        system = fixed_test_ramp_system(0.0)
        fixed_test_ramp_guard!(system, "guard", 0.3)
        add_block!(system, "A", Toggle(; direction=1))
        add_block!(system, "B", Toggle(; direction=1))
        connect!(system, ("guard", 1), ("A", 1))
        connect!(system, ("guard", 1), ("B", 1))
        result, statistics = NuriSystem.simulate_fixed_events(system, Euler(); t_end=1, n_steps=1)
        @test [event.block for event in result.events] == ["A", "B"]
        @test result.events[1].time_s == result.events[2].time_s
        @test last(signal(result, "A")) == 1.0
        @test last(signal(result, "B")) == 1.0
        @test only(event_signal(result, "A", "B")) == 0.0
        @test only(event_signal(result, "B", "A")) == 0.0
        @test statistics.terminal_events == 1
    end

    @testset "5. 관찰 사건과 궤적" begin
        plain = fixed_test_ramp_system(-0.3)
        observed = fixed_test_ramp_system(-0.3)
        add_block!(observed, "hit", HitCrossing())
        connect!(observed, ("x", 1), ("hit", 1))
        for method in (Euler(), Heun(), RK4())
            reference = simulate(plain, method; t_end=1, n_steps=8)
            result = simulate(observed, method; t_end=1, n_steps=8)
            @test signal(result, "x") == signal(reference, "x")
            @test length(result.events) == 1
            @test !only(result.events).terminal
            @test abs(only(result.events).time_s - 0.3) <= 1e-15
        end
    end

    @testset "6. 사건 수 상한" begin
        system = BlockSystem()
        add_block!(system, "x", Integrator(1))
        add_block!(system, "velocity", Integrator(0))
        add_block!(system, "acceleration", Gain(-1))
        add_block!(system, "toggle", Toggle(; direction=0))
        connect!(system, ("x", 1), ("acceleration", 1))
        connect!(system, ("acceleration", 1), ("velocity", 1))
        connect!(system, ("velocity", 1), ("x", 1))
        connect!(system, ("x", 1), ("toggle", 1))
        @test_throws ConvergenceError("too many events: more than 10 terminal events") NuriSystem.simulate_fixed_events(
            system, RK4(); t_end=100, n_steps=10_000, max_events=10)
        result = simulate(system, RK4(); t_end=100, n_steps=10_000)
        times_s = event_times(result, "toggle")
        @test length(times_s) == 32
        @test maximum(abs, times_s - [(n - 0.5) * pi for n in 1:32]) <= 2e-8
    end

    @testset "8. 접촉 공" begin
        case = load_case(joinpath(examples, "bouncing_ball_contact.toml"))
        system = NuriSystem.system_from_case(case)
        method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
        reference = simulate(system, method; t_end=4.5, n_steps=45)
        reference_m = fixed_test_apex_height_m(reference)
        for (method, limit) in ((Heun(), 3e-4), (RK4(), 2e-8))
            result = simulate(system, method; t_end=4.5, n_steps=180_000)
            @test length(event_times(result, "mode")) == 19
            @test abs(fixed_test_apex_height_m(result) - reference_m) / abs(reference_m) <= limit
        end
    end

    @testset "9. CLI 케이스와 API" begin
        case = load_case(joinpath(examples, "bouncing_ball_rk4.toml"))
        result = run_case(case)
        system = fixed_test_ball_system(; linear_drag=true)
        @test result == simulate(system, RK4(); t_end=15, n_steps=1500)
        @test abs(first(event_times(result, "ball")) - fixed_test_first_drag_bounce_s()) <= 1e-10
    end
end

# x' = 방향, 감시 함수 x: 0에서 바로 떠난다.
struct LeavingZeroBlock <: Block
    direction::Int
end

NuriSystem.n_inputs(::LeavingZeroBlock) = 0
NuriSystem.n_outputs(::LeavingZeroBlock) = 1
NuriSystem.n_states(::LeavingZeroBlock) = 1
NuriSystem.initial_state(::LeavingZeroBlock) = [0.0]
NuriSystem.has_direct_feedthrough(::LeavingZeroBlock) = false
NuriSystem.outputs!(y, ::LeavingZeroBlock, x, u, t) = (y[1] = x[1]; nothing)
NuriSystem.derivatives!(dx, block::LeavingZeroBlock, x, u, t) = (dx[1] = block.direction; nothing)
NuriSystem.n_events(::LeavingZeroBlock) = 1
NuriSystem.event_directions(block::LeavingZeroBlock) = [block.direction]
NuriSystem.event_terminal(::LeavingZeroBlock) = [false]
NuriSystem.event_values!(g, block::LeavingZeroBlock, x, u, t, internal) =
    (g[1] = NuriODE.before_crossing(x[1], block.direction); nothing)

@testset "0에서 떠나는 감시 함수, 방향 $direction" for direction in (-1, 1)
    system = BlockSystem()
    add_block!(system, "leaving", LeavingZeroBlock(direction))
    for method in (Euler(), Heun(), RK4())
        result = simulate(system, method; t_end=1.0, n_steps=10)
        @test [event.time_s for event in result.events] ≈ [0.0] atol=1e-12
    end
end
