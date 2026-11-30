# 031 기준해: Hard Stop instantaneous impact 시험 모델 I1~I4의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 풀고,
# 모드 전환 순간은 걸음 안에서 이분법으로 찾아 상태를 되맞춘 뒤 남은 걸음을 잇는다 (030 reference.jl과 같은 방법).
# 간격 h, h/2, h/4의 두 단계 Richardson 외삽을 기준해로 쓴다.
# Hard Stop (Simscape hardstop.ssc mode chart, R = 물체 쪽, 흐름 f는 R → C):
#   자유 (모드 0): f = 0. 위 경계에 닿을 때 (x_rel − x_u가 0을 상승 통과) v_rel > v_tol이면 충돌 v_rel⁺ = −e v_rel⁻
#     (자유에 남음), 0 < v_rel ≤ v_tol이면 접촉 (모드 1, v_rel = 0). 아래 경계도 같다 (모드 −1).
#   접촉: v_rel = 0, f는 제약 힘. 위 접촉은 f < −f_tol, 아래 접촉은 f > f_tol에서 떨어진다 (v_rel⁺ = ∓v_tol, 자유).
#   상태 되맞춤은 충격량 P로 한다: 포트 양쪽 관성에 ±P를 준다 (I4: Δv_a = P/m_a, Δv_b = −P/m_b).
# 사용 (저장소 최상위): julia prototypes/031-impact/reference.jl [기록 간격당 걸음 수 (기본 2000)]
using Printf

setprecision(BigFloat, 128)

const STOP = (upper=big"0.1", lower=big"-0.1")

# 모델마다: 상태, 자유 미분식, 상대 위치·속도, 접촉 힘, 충격량 P를 상태에 더하는 함수, 출력.
const MODELS = Dict(
    # I1: 상태 [x, v], 질량 1, 힘 2 cos(πt/8).
    "I1" => (stop_s=6, e=big"0.7", v_tol=big"0.001", f_tol=big"0.001", y0=BigFloat[0, 0],
        rhs=(t, y) -> [y[2], 2 * cospi(t / 8)],
        relative=y -> (y[1], y[2]),
        contact_force=(t, y) -> 2 * cospi(t / 8),
        impulse=(y, P) -> [y[1], y[2] + P],
        outputs=y -> [y[2], y[1]]),
    # I2: 상태 [x_a, v_a, x_b, v_b], m_a 1, m_b 0.5, 스프링 100 (a − b). Hard Stop은 a와 기준 사이.
    "I2" => (stop_s=3, e=big"0.5", v_tol=big"0.001", f_tol=big"0.001", y0=BigFloat[0, 1, 0, 0],
        rhs=(t, y) -> [y[2], -100 * (y[1] - y[3]), y[4], 100 * (y[1] - y[3]) / big"0.5"],
        relative=y -> (y[1], y[2]),
        contact_force=(t, y) -> -100 * (y[1] - y[3]),
        impulse=(y, P) -> [y[1], y[2] + P, y[3], y[4]],
        outputs=y -> [y[2], y[1], y[4]]),
    # I3: 상태 [θ_a, ω_a], 유효 관성 J_a + J_c/ratio² = 0.01 + 0.02/4 (기어 ω_a = 2 ω_c), 토크 −0.01 + 0.005 sin(2πt) (a).
    "I3" => (stop_s=7, e=big"0.5", v_tol=big"0.1", f_tol=big"0.001", y0=BigFloat[0, 2],
        rhs=(t, y) -> [y[2], (big"-0.01" + big"0.005" * sinpi(2 * t)) / big"0.015"],
        relative=y -> (y[1], y[2]),
        contact_force=(t, y) -> big"-0.01" + big"0.005" * sinpi(2 * t),
        impulse=(y, P) -> [y[1], y[2] + P / big"0.015"],
        outputs=y -> [y[2], y[1], y[2] / 2]),
    # I4: 상태 [x_a, v_a, x_b, v_b], m_a 1, m_b 2, 스프링 20 (b − 기준). Hard Stop은 a (R)와 b (C) 사이, 상대 위치 x_a − x_b.
    "I4" => (stop_s=3, e=big"0.6", v_tol=big"0.001", f_tol=big"0.001", y0=BigFloat[0, 1, 0, 0],
        rhs=(t, y) -> [y[2], zero(t), y[4], -20 * y[3] / 2],
        relative=y -> (y[1] - y[3], y[2] - y[4]),
        contact_force=(t, y) -> zero(t),
        impulse=(y, P) -> [y[1], y[2] + P, y[3], y[4] - P / 2],
        outputs=y -> [y[2], y[4], y[1] - y[3]]),
)

# 접촉 중에는 상대 속도 0을 유지한다: I1~I3은 물체가 멈추고, I4는 두 질량이 함께 움직인다 (힘 없음).
function mode_rhs(t, y, mode, p)
    if mode == 0
        return p.rhs(t, y)
    end
    derivative = p.rhs(t, y)
    if length(y) == 2
        return [zero(t), zero(t)]
    end
    # I2: a는 멈추고 b만 스프링으로 움직인다. I4의 접촉 (두 질량이 함께 움직임)은 이 모델에서 생기지 않는다.
    return [zero(t), zero(t), derivative[3], derivative[4]]
end

function guards(t, y, mode, p)
    x_rel, v_rel = p.relative(y)
    if mode == 0
        return (x_rel - STOP.upper, STOP.lower - x_rel)
    end
    force = p.contact_force(t, y)
    if mode == 1
        return (-force - p.f_tol, -one(t))
    end
    return (force - p.f_tol, -one(t))
end

# 상대 속도를 target으로 만드는 충격량을 구해 상태에 더한다 (상대 속도는 P에 대해 일차).
function reset_relative_velocity(y, target, p)
    _, v_before = p.relative(y)
    _, v_unit = p.relative(p.impulse(y, one(target)))
    P = (target - v_before) / (v_unit - v_before)
    return p.impulse(y, P)
end

# 이분법의 끝 시각은 경계를 조금 넘는다. 상대 위치를 경계에 맞춰 같은 사건이 다시 잡히지 않게 한다
# (모든 모델에서 y[1]이 상대 위치에 +1로 들어간다).
function snap_to_bound(y, bound, p)
    x_rel, _ = p.relative(y)
    snapped = copy(y)
    snapped[1] += bound - x_rel
    return snapped
end

function transition(t, y, mode, guard, p, arrivals)
    if mode == 0
        y = snap_to_bound(y, guard == 1 ? STOP.upper : STOP.lower, p)
    end
    x_rel, v_rel = p.relative(y)
    if mode == 0
        push!(arrivals, Float64(abs(v_rel)))
        if guard == 1
            if v_rel > p.v_tol
                return reset_relative_velocity(y, -p.e * v_rel, p), 0
            end
            return reset_relative_velocity(y, zero(t), p), 1
        end
        if v_rel < -p.v_tol
            return reset_relative_velocity(y, -p.e * v_rel, p), 0
        end
        return reset_relative_velocity(y, zero(t), p), -1
    end
    if mode == 1
        return reset_relative_velocity(y, -p.v_tol, p), 0
    end
    return reset_relative_velocity(y, p.v_tol, p), 0
end

function rk4_step(t, y, h, mode, p)
    k1 = mode_rhs(t, y, mode, p)
    k2 = mode_rhs(t + h / 2, y .+ (h / 2) .* k1, mode, p)
    k3 = mode_rhs(t + h / 2, y .+ (h / 2) .* k2, mode, p)
    k4 = mode_rhs(t + h, y .+ h .* k3, mode, p)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

function event_step(t, y, h, mode, p, events, arrivals)
    remaining = h
    while true
        candidate = rk4_step(t, y, remaining, mode, p)
        crossed = findfirst(g -> g > 0, collect(guards(t + remaining, candidate, mode, p)))
        if crossed === nothing
            return candidate, mode
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            index = findfirst(g -> g > 0, collect(guards(t + middle, rk4_step(t, y, middle, mode, p), mode, p)))
            if index === nothing
                low = middle
            else
                high = middle
                first_guard = index
            end
        end
        y = rk4_step(t, y, high, mode, p)
        t += high
        remaining -= high
        y, mode = transition(t, y, mode, first_guard, p, arrivals)
        push!(events, Float64(t))
        if remaining <= 0
            return y, mode
        end
    end
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    mode = 0
    events = Float64[]
    arrivals = Float64[]
    records = [p.outputs(y)]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            y, mode = event_step(t0 + step * h, y, h, mode, p, events, arrivals)
        end
        push!(records, p.outputs(y))
    end
    return records, events, arrivals
end

function main(steps_per_record)
    folder = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for name in ("I1", "I2", "I3", "I4")
        p = MODELS[name]
        coarse, events, arrivals = solve_records(p, steps_per_record)
        middle, events_middle, _ = solve_records(p, 2 * steps_per_record)
        fine, events_fine, _ = solve_records(p, 4 * steps_per_record)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        columns = length(extrapolated[1])
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in 1:columns])
        near = isempty(arrivals) ? Inf : minimum(abs.(arrivals .- Float64(p.v_tol))) / Float64(p.v_tol)
        @printf("%s: 사건 %d개 (h/2 %d, h/4 %d), 외삽 두 단계의 상대 차이 %.2e, 도착 속도와 v_tol의 최소 상대 거리 %.2e\n",
            name, length(events), length(events_middle), length(events_fine), Float64(change), near)
        if name == "I1"
            @printf("   I1 사건 시각 (처음 3개, 마지막 3개): %s ... %s\n", string(events[1:3]), string(events[(end - 2):end]))
        end
        header = Dict("I1" => "t_s,v,x", "I2" => "t_s,v_a,x_a,v_b", "I3" => "t_s,w_a,angle_a,w_c", "I4" => "t_s,v_a,v_b,x_rel")[name]
        open(joinpath(folder, "impact_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
