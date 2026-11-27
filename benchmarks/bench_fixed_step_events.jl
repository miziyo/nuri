# 고정 간격 사건 처리의 시각 오차, 신호 오차와 관측 수렴 차수를 검사한다.
module FixedStepEventBenchmarks

using Printf: @printf
using Test
using NuriCore: load_case
using NuriNetwork: ideal_diode
using NuriODE: DormandPrince
using NuriSystem

include("c21_problems.jl")
include("electrical_network_fixtures.jl")
using .ElectricalNetworkFixtures: circuit_system, c21_network, read_electrical_columns

const DATA = joinpath(@__DIR__, "data")
const METHODS = (("euler", Euler()), ("heun", Heun()), ("rk4", RK4()))
const BOUNCE_GRIDS_S = ((4e-4, 2e-4, 1e-4, 5e-5), (8e-3, 4e-3, 2e-3, 1e-3))

function print_fixed_event_measurement(problem, method, step_s, error, order, events, _)
    order_text = ismissing(order) ? "-" : string(round(order; digits=4))
    @printf("FIXEDEVENTS %s %s h=%.9e error=%.9e order=%s events=%d\n",
        problem, method, step_s, error, order_text, events)
    return nothing
end

function check_fixed_event_grid(report, problems, method_name, end_s, steps_s, measure;
        order_limits, error_limits, last_pair_only=(), expected_events=nothing)
    measurements = map(steps_s) do step_s
        n_steps = round(Int, end_s / step_s)
        @test abs(n_steps * step_s - end_s) <= 1e-9 * end_s
        measurement = measure(n_steps)
        if !isnothing(expected_events)
            @test measurement.events == expected_events
        end
        return measurement
    end
    for (metric, problem) in enumerate(problems)
        errors = map(measurement -> measurement.errors[metric], measurements)
        orders = [log(errors[i] / errors[i + 1]) / log(steps_s[i] / steps_s[i + 1])
            for i in 1:(length(steps_s) - 1)]
        for i in eachindex(steps_s)
            order = i == 1 ? missing : orders[i - 1]
            measurement = measurements[i]
            report(problem, method_name, steps_s[i], errors[i], order,
                measurement.events, measurement.step_calls)
        end
        if metric in last_pair_only
            @test last(orders) >= order_limits[metric]
        else
            @test all(>=(order_limits[metric]), orders)
        end
        @test last(errors) <= error_limits[metric]
    end
    return nothing
end

function linear_drag_impact(initial_height_m, initial_speed_m_s, gravity_m_s2, drag_per_s)
    gravity_speed_m_s = gravity_m_s2 / drag_per_s
    speed_scale_m_s = initial_speed_m_s + gravity_speed_m_s
    if initial_height_m == 0
        # 비행 시간이 0인 근을 피하도록 무저항 왕복 시간에서 시작한다.
        t = 2 * initial_speed_m_s / gravity_m_s2
    else
        t = sqrt(2 * initial_height_m / gravity_m_s2)
    end
    for iteration in 1:200
        decay = exp(-drag_per_s * t)
        height_m = initial_height_m + speed_scale_m_s * (1 - decay) / drag_per_s - gravity_speed_m_s * t
        speed_m_s = speed_scale_m_s * decay - gravity_speed_m_s
        dt = height_m / speed_m_s
        t -= dt
        if abs(dt) < big"1e-60"
            impact_speed_m_s = speed_scale_m_s * exp(-drag_per_s * t) - gravity_speed_m_s
            return t, impact_speed_m_s
        end
    end
    error("선형 저항 공의 기준 충돌 시각을 구하지 못했다")
end

function linear_drag_bounce_reference_s(count)
    return setprecision(BigFloat, 256) do
        gravity_m_s2 = BigFloat("9.81")
        drag_per_s = BigFloat("0.1")
        restitution = BigFloat("0.9")
        height_m = BigFloat(10)
        speed_m_s = BigFloat(0)
        time_s = BigFloat(0)
        times_s = Float64[]
        for n in 1:count
            flight_s, impact_speed_m_s = linear_drag_impact(height_m, speed_m_s, gravity_m_s2, drag_per_s)
            time_s += flight_s
            push!(times_s, Float64(time_s))
            height_m = BigFloat(0)
            speed_m_s = -restitution * impact_speed_m_s
        end
        return times_s
    end
end

function check_fixed_event_bounces(report, problem, system, end_s, rk4_grid_s, reference_s, order_limits, error_limits)
    grids_s = (BOUNCE_GRIDS_S..., rk4_grid_s)
    for (i, (name, method)) in enumerate(METHODS)
        measure = function (n_steps)
            result, statistics = NuriSystem.simulate_fixed_events(system, method; t_end=end_s, n_steps)
            times_s = event_times(result, "ball")
            error_s = maximum(abs, times_s[1:length(reference_s)] - reference_s)
            return (; errors=(error_s,), events=length(times_s), step_calls=statistics.step_calls)
        end
        check_fixed_event_grid(report, (problem,), name, end_s, grids_s[i], measure;
            order_limits=(order_limits[i],), error_limits=(error_limits[i],))
    end
    return nothing
end

function check_fixed_event_diode(report)
    # B3: C21 이상 다이오드의 256비트 닫힌 해(017b)에서 0.1 μs 간격의 i, uC를 읽는다.
    # 최대 절대 오차를 각 기준 신호의 최대 크기로 나눈다.
    # 한계는 017c 시제품의 오차에 여유를 둔다. Euler 전류는 가장 작은 쌍에서만 차수를 판정한다.
    reference = read_electrical_columns(joinpath(DATA, "electrical_c21_ideal_reference.csv"), (2, 3))
    scales = maximum(abs, reference; dims=2)
    end_s = 500e-6
    factors = (5, 10, 20, 40)
    steps_s = 1e-7 ./ factors
    order_limits = ((0.9, 0.95), (1.9, 1.9), (3.9, 3.9))
    error_limits = ((8.5e-5, 7.5e-4), (3.3e-6, 4.0e-7), (1.7e-9, 1.4e-11))
    system = circuit_system(c21_network(ideal_diode()))
    for (i, (name, method)) in enumerate(METHODS)
        measure = function (n_steps)
            factor = n_steps ÷ 5000
            @test n_steps == 5000 * factor
            result, statistics = NuriSystem.simulate_fixed_events(system, method; t_end=end_s, n_steps)
            sampled = result.outputs["circuit"][:, 1:factor:end]
            errors = maximum(abs, sampled - reference; dims=2) ./ scales
            return (; errors, events=length(result.events), step_calls=statistics.step_calls)
        end
        check_fixed_event_grid(report, ("B3-current", "B3-voltage"), name, end_s, steps_s, measure;
            order_limits=order_limits[i], error_limits=error_limits[i],
            last_pair_only=(method isa Euler ? (1,) : ()), expected_events=150)
    end
    return nothing
end

function check_fixed_event_contact(report)
    # B4: 같은 접촉 모델의 고정밀 DOPRI5 극값을 기준으로 상대 오차를 구한다.
    # 017c 시제품에서 측정한 두 번째 높이와 첫 번째 압축 깊이의 오차에 여유를 둔다.
    case = c21_system_case("contact")
    end_s = 4.5
    reference_method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    reference = simulate(case.system, reference_method; t_end=end_s, n_steps=case.n_steps)
    heights_m, depths_m = c21_system_extrema(reference)
    reference_height_m = heights_m[2]
    reference_depth_m = depths_m[1]
    steps_s = end_s ./ (45 .* (1000, 2000, 4000, 8000))
    order_limits = (0.95, 1.85, 3.8)
    error_limits = ((3.8e-2, 9.4e-3), (7.7e-5, 1.9e-5), (1.1e-9, 2.7e-10))
    for (i, (name, method)) in enumerate(METHODS)
        measure = function (n_steps)
            result, statistics = NuriSystem.simulate_fixed_events(case.system, method; t_end=end_s, n_steps)
            heights_m, depths_m = c21_system_extrema(result)
            height_error = abs(heights_m[2] - reference_height_m) / abs(reference_height_m)
            depth_error = abs(depths_m[1] - reference_depth_m) / abs(reference_depth_m)
            events = length(event_times(result, "mode"))
            return (; errors=(height_error, depth_error), events, step_calls=statistics.step_calls)
        end
        check_fixed_event_grid(report, ("B4-height", "B4-depth"), name, end_s, steps_s, measure;
            order_limits=(order_limits[i], order_limits[i]), error_limits=error_limits[i],
            expected_events=(method isa Euler ? nothing : 19))
    end
    return nothing
end

function run_fixed_event_benchmarks(report=print_fixed_event_measurement)
    @testset "B1 선형 저항 공" begin
        # x(t) = 0의 BigFloat(256비트) Newton 해에서 처음 열 번의 충돌 시각을 구한다.
        # 매끄러운 선형 저항에서 017c 시제품의 1·2·4차와 오차에 여유를 둔다.
        path = joinpath(@__DIR__, "..", "examples", "system", "bouncing_ball_rk4.toml")
        system = NuriSystem.system_from_case(load_case(path))
        reference_s = linear_drag_bounce_reference_s(10)
        check_fixed_event_bounces(report, "B1", system, 16.0, (8e-2, 4e-2, 2e-2, 1e-2),
            reference_s, (0.95, 1.9, 3.8), (3.0e-3, 2.0e-6, 1.2e-11))
    end
    @testset "B2 C21 튀는 공" begin
        # 015의 C21 고정밀 닫힌 해 CSV에서 처음 열 번의 충돌 시각을 비교한다.
        # 017c 시제품에 맞춰 오차에 여유를 두고 꼭대기의 비매끄러움 때문에 RK4 차수 하한을 2.5로 둔다.
        reference_s = vec(read_electrical_columns(joinpath(DATA, "c21_bounces_drag.csv"), (2,)))[1:10]
        case = c21_system_case("bounce_drag")
        check_fixed_event_bounces(report, "B2", case.system, 20.0, (2e-2, 1e-2, 5e-3),
            reference_s, (0.95, 1.9, 2.5), (3.5e-3, 7.0e-7, 1.0e-10))
    end
    @testset "B3 C21 이상 다이오드" begin
        check_fixed_event_diode(report)
    end
    @testset "B4 접촉 공" begin
        check_fixed_event_contact(report)
    end
    return nothing
end

run_fixed_event_benchmarks()

end
