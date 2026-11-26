# 시제품 017: 고정 간격 사건 처리의 관측 차수를 잰다.
#   (1) C21 튀는 공 (공기 저항 있음, 순간 충돌): 처음 10번 튐 시각의 최대 오차. 기준: benchmarks/data/c21_bounces_drag.csv
#       공기 저항이 없으면 Heun, RK4가 일정 가속도를 정확히 적분하므로 차수를 볼 수 없다 (그래서 저항 있는 모델을 쓴다).
#   (2) C21 다이오드 RLC (이상 다이오드): 0.1 µs 간격 표본에서 i, uC의 최대 오차. 기준: results/c21_diode_ideal_samples.csv
#       양함수 안정 한계: 빠른 시간 상수 L/(R1+R2) ≈ 25 ns. 모든 격자를 그보다 작게 둔다.
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/fixed_step_orders.jl

include(joinpath(@__DIR__, "fixed_step_events.jl"))
include(joinpath(@__DIR__, "..", "..", "benchmarks", "c21_problems.jl"))
using NuriODE: ODEProblem, StateEvents, EventProblem

# ------------------------------------------------------------ (1) 튀는 공
const BOUNCES = 10
bounce_reference = [parse(Float64, split(line, ",")[2]) for line in readlines(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "c21_bounces_drag.csv"))[2:BOUNCES + 1]]

function ball_error(method, h, strategy)
    problem = c21_bounce_problem(; end_s=bounce_reference[end] + 0.5)
    x, event_log, records = solve_fixed(problem, method, h; strategy)
    times = [t for (t, k) in event_log]
    if length(times) < BOUNCES
        # 늦은 처리는 공이 바닥 아래에서 튀어 다음 튐을 놓칠 수 있다.
        println("    $strategy $method h=$h: 튐 $(length(times))번만 잡힘")
        return NaN
    end
    return maximum(abs.(times[1:BOUNCES] .- bounce_reference))
end

# ------------------------------------------------------------ (2) 이상 다이오드
const R1, R2, L, C, OMEGA = 1e3, 20.0, 25.3e-6, 100e-9, 2pi * 0.15e6
diode_reference = let lines = readlines(joinpath(@__DIR__, "results", "c21_diode_ideal_samples.csv"))[2:end]
    [parse.(Float64, split(line, ",")) for line in lines]
end

function diode_problem()
    conducting = Ref(false)
    function rhs!(dx, x, t)
        i, uC = x
        u0 = -sin(OMEGA * t)
        if conducting[]
            dx[1] = (u0 - R1 * i) / L
            dx[2] = -uC / (R2 * C)
        else
            dx[1] = (u0 - (R1 + R2) * i - uC) / L
            dx[2] = i / C
        end
        return nothing
    end
    function guards!(g, x, t)
        # 꺼짐: u_D가 위로 0을 지나면 켜짐. 켜짐: j_D가 아래로 0을 지나면 꺼짐 (−j_D가 위로).
        if conducting[]
            g[1] = -(x[1] + x[2] / R2)
        else
            g[1] = R2 * x[1] + x[2]
        end
        return nothing
    end
    function affect!(x, t, indices)
        conducting[] = !conducting[]
        return nothing
    end
    return EventProblem(ODEProblem(rhs!, [0.0, 0.0], (0.0, 500e-6)), StateEvents(guards!, [1]; affect!))
end

function diode_error(method, h, strategy)
    times = [row[1] for row in diode_reference]
    x, event_log, records = solve_fixed(diode_problem(), method, h; strategy, record_times=times[2:end])
    error_i = maximum(abs(records[k][1] - diode_reference[k + 1][2]) for k in eachindex(records))
    error_uC = maximum(abs(records[k][2] - diode_reference[k + 1][3]) for k in eachindex(records))
    if length(records) != length(times) - 1
        throw(ErrorException("recorded $(length(records)) of $(length(times) - 1)"))
    end
    return error_i / 1e-3, error_uC / 3e-2, length(event_log)
end

ball_steps = Dict(:euler => [4e-4, 2e-4, 1e-4, 5e-5], :heun => [8e-3, 4e-3, 2e-3, 1e-3], :rk4 => [2e-2, 1e-2, 5e-3, 2.5e-3, 1.25e-3])
println("(1) 튀는 공, 처음 $(BOUNCES)번 튐 시각의 최대 오차 [s]")
for strategy in [:rollback, :late]
    for method in [:euler, :heun, :rk4]
        steps = ball_steps[method]
        errors = [ball_error(method, h, strategy) for h in steps]
        report("$strategy $method", steps, errors)
    end
end

diode_steps = [2e-8, 1e-8, 5e-9, 2.5e-9]
println("(2) 이상 다이오드 RLC, 0.1 µs 표본의 최대 오차 (i는 1 mA, uC는 30 mV로 나눔)")
for strategy in [:rollback, :late]
    for method in [:euler, :heun, :rk4]
        results = [diode_error(method, h, strategy) for h in diode_steps]
        report("$strategy $method i", diode_steps, [r[1] for r in results])
        report("$strategy $method uC", diode_steps, [r[2] for r in results])
        println("    사건 수: ", [r[3] for r in results])
    end
end
