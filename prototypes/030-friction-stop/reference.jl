# 030 기준해: 마찰·Hard Stop 시험 모델 F1, F2, H1, H2, H3의 손 미분식 (상태 [x, v])을 128비트 BigFloat 고정 간격
# RK4로 푼다. Hard Stop 모드가 바뀌는 순간은 걸음 안에서 이분법으로 찾아 그 시각에서 모드를 바꾸고 남은 걸음을 잇는다
# (모드마다 식이 매끄러워 RK4 차수가 유지된다). 간격 h, h/2, h/4의 Richardson 외삽 (차수 4, 5)을 기준해로 쓴다.
# 식 (Simscape friction.ssc, hardstop.ssc와 같은 뜻, 흐름 f는 R → C, R = 물체 절점, C = 기준):
#   마찰 f(v) = c_v v + s (v/v_s) exp(−(v/v_s)²) + F_C tanh(v/v_C),  s = √(2e)(F_brk − F_C), v_s = √2 v_brk, v_C = v_brk/10
#   Hard Stop F_u = k_u (x − x_u) + D_u v,  F_l = k_l (x − x_l) + D_l v  (full undamped: D_u v [v ≥ 0], D_l v [v ≤ 0])
#     smooth: x ≥ x_u + δ: F_u [F_u ≥ 0];  x_u ≤ x < x_u + δ: b(d) F_u [F_u ≥ 0], b = 3d² − 2d³, d = (x − x_u)/δ;  아래도 같다.
#     full: x ≥ x_u: F_u;  x ≤ x_l: F_l.
#   물체: m dv/dt = 원천 − f − (스프링, 감쇠기),  dx/dt = v.
# 사용 (저장소 최상위): julia prototypes/030-friction-stop/reference.jl [기록 간격당 걸음 수 (기본 1000)]
using Printf

setprecision(BigFloat, 128)

const BIG_E = exp(big"1")

friction(v, p) = p.visc * v + sqrt(2 * BIG_E) * (p.brk - p.col) * (v / (sqrt(big"2") * p.brk_vel)) *
    exp(-(v / (sqrt(big"2") * p.brk_vel))^2) + p.col * tanh(v / (p.brk_vel / 10))

blend(d) = 3 * d^2 - 2 * d^3

# 모드: 0 자유. smooth: 1 위 전이 (힘 있음), 2 위 전이 (힘 0), 3 위 접촉 (힘 있음), 4 위 접촉 (힘 0), 음수는 아래.
# full damped: 1 위, −1 아래. full undamped: 1 위 (v ≥ 0, 감쇠 있음), 2 위 (v < 0), −1 아래 (v ≤ 0), −2 아래 (v > 0).
function stop_force(x, v, mode, s)
    upper = s.k * (x - s.upper) + s.D * v
    lower = s.k * (x - s.lower) + s.D * v
    if mode == 0
        return zero(x)
    end
    if s.model == :smooth
        if mode == 1
            return blend((x - s.upper) / s.transition) * upper
        elseif mode == 3
            return upper
        elseif mode == -1
            return blend((s.lower - x) / s.transition) * lower
        elseif mode == -3
            return lower
        end
        return zero(x)
    elseif s.model == :full_damped
        return mode == 1 ? upper : lower
    end
    if mode == 1
        return upper
    elseif mode == 2
        return s.k * (x - s.upper)
    elseif mode == -1
        return lower
    end
    return s.k * (x - s.lower)
end

# 모드를 떠나는 조건 (상승 방향으로 0을 지나면 다음 모드). 쓰지 않는 자리는 −1.
function stop_guards(x, v, mode, s)
    upper = s.k * (x - s.upper) + s.D * v
    lower = s.k * (x - s.lower) + s.D * v
    if mode == 0
        return (x - s.upper, s.lower - x, -one(x))
    end
    if s.model == :smooth
        top = s.upper + s.transition
        bottom = s.lower - s.transition
        mode == 1 && return (s.upper - x, x - top, -upper)
        mode == 2 && return (s.upper - x, x - top, upper)
        mode == 3 && return (top - x, -one(x), -upper)
        mode == 4 && return (top - x, -one(x), upper)
        mode == -1 && return (x - s.lower, bottom - x, lower)
        mode == -2 && return (x - s.lower, bottom - x, -lower)
        mode == -3 && return (x - bottom, -one(x), lower)
        return (x - bottom, -one(x), -lower)
    elseif s.model == :full_damped
        mode == 1 && return (s.upper - x, -one(x), -one(x))
        return (x - s.lower, -one(x), -one(x))
    end
    mode == 1 && return (s.upper - x, -v, -one(x))
    mode == 2 && return (s.upper - x, v, -one(x))
    mode == -1 && return (x - s.lower, v, -one(x))
    return (x - s.lower, -v, -one(x))
end

function next_stop_mode(mode, guard, s)
    if mode == 0
        return guard == 1 ? 1 : -1
    end
    if s.model == :smooth
        transitions = Dict(
            (1, 1) => 0, (1, 2) => 3, (1, 3) => 2, (2, 1) => 0, (2, 2) => 4, (2, 3) => 1,
            (3, 1) => 1, (3, 3) => 4, (4, 1) => 2, (4, 3) => 3,
            (-1, 1) => 0, (-1, 2) => -3, (-1, 3) => -2, (-2, 1) => 0, (-2, 2) => -4, (-2, 3) => -1,
            (-3, 1) => -1, (-3, 3) => -4, (-4, 1) => -2, (-4, 3) => -3)
        return transitions[(mode, guard)]
    elseif s.model == :full_damped
        return 0
    end
    guard == 1 && return 0
    transitions = Dict(1 => 2, 2 => 1, -1 => -2, -2 => -1)
    return transitions[mode]
end

const MODELS = Dict(
    "F1" => (stop_s=4, mass=big"1", spring=big"20", damper=big"0", source=(t -> 30 * sinpi(t)),
        friction=(brk=big"25", brk_vel=big"0.1", col=big"20", visc=big"100"), hard_stop=nothing, v0=big"0"),
    "F2" => (stop_s=4, mass=big"0.01", spring=big"0.05", damper=big"0", source=(t -> big"0.06" * sinpi(t)),
        friction=(brk=big"0.05", brk_vel=big"0.1", col=big"0.04", visc=big"0.001"), hard_stop=nothing, v0=big"0"),
    "H1" => (stop_s=1, mass=big"1", spring=big"0", damper=big"0", source=(t -> zero(t)), friction=nothing,
        hard_stop=(model=:smooth, upper=big"0.1", lower=big"-0.1", k=big"1e6", D=big"150", transition=big"1e-4"),
        v0=big"1"),
    "H2" => (stop_s=2, mass=big"0.01", spring=big"0", damper=big"0", source=(t -> big"0.02" * sinpi(2 * t)),
        friction=nothing, hard_stop=(model=:full_undamped, upper=big"0.1", lower=big"-0.1", k=big"100", D=big"0.01",
        transition=big"0"), v0=big"2"),
    "H3" => (stop_s=4, mass=big"1", spring=big"0", damper=big"1", source=(t -> 15 * sinpi(t)), friction=nothing,
        hard_stop=(model=:full_damped, upper=big"0.1", lower=big"-0.1", k=big"1e4", D=big"50", transition=big"0"),
        v0=big"0"),
)

function rhs(t, y, mode, p)
    x, v = y
    force = p.source(t) - p.spring * x - p.damper * v
    if p.friction !== nothing
        force -= friction(v, p.friction)
    end
    if p.hard_stop !== nothing
        force -= stop_force(x, v, mode, p.hard_stop)
    end
    return [v, force / p.mass]
end

function rk4_step(t, y, h, mode, p)
    k1 = rhs(t, y, mode, p)
    k2 = rhs(t + h / 2, y .+ (h / 2) .* k1, mode, p)
    k3 = rhs(t + h / 2, y .+ (h / 2) .* k2, mode, p)
    k4 = rhs(t + h, y .+ h .* k3, mode, p)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

guards(y, mode, p) = p.hard_stop === nothing ? () : stop_guards(y[1], y[2], mode, p.hard_stop)

# 한 걸음 h를 모드 전환을 찾으며 간다. 반환: 새 상태, 새 모드, 사건 시각 목록.
function event_step(t, y, h, mode, p, events)
    remaining = h
    while true
        candidate = rk4_step(t, y, remaining, mode, p)
        values = guards(candidate, mode, p)
        crossed = findfirst(g -> g > 0, collect(values))
        if crossed === nothing
            return candidate, mode
        end
        # 가장 먼저 0을 지나는 감시 함수와 그 시각을 이분법으로 찾는다.
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            values_middle = guards(rk4_step(t, y, middle, mode, p), mode, p)
            index = findfirst(g -> g > 0, collect(values_middle))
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
        mode = next_stop_mode(mode, first_guard, p.hard_stop)
        push!(events, Float64(t))
        if remaining <= 0
            return y, mode
        end
    end
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = BigFloat[0, p.v0]
    mode = 0
    events = Float64[]
    records = [copy(y)]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            y, mode = event_step(t0 + step * h, y, h, mode, p, events)
        end
        push!(records, copy(y))
    end
    return records, events
end

function main(steps_per_record)
    folder = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
    for name in ("F1", "F2", "H1", "H2", "H3")
        p = MODELS[name]
        coarse, events = solve_records(p, steps_per_record)
        middle, _ = solve_records(p, 2 * steps_per_record)
        fine, events_fine = solve_records(p, 4 * steps_per_record)
        # 2단계 Richardson: 차수 4를 지운 뒤 차수 5를 지운다.
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        values = reduce(hcat, [[s[2], s[1]] for s in extrapolated])
        check = reduce(hcat, [[s[2], s[1]] for s in first_fine])
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in 1:2])
        @printf("%s: 사건 %d개 (h/4 %d개), 외삽 두 단계의 상대 차이 %.2e\n", name, length(events), length(events_fine),
            Float64(change))
        open(joinpath(folder, "friction_stop_reference_$name.csv"), "w") do io
            println(io, "t_s,v,x")
            for i in 1:101
                @printf(io, "%.17e,%.17e,%.17e\n", p.stop_s * (i - 1) / 100, Float64.(values[:, i])...)
            end
        end
    end
end

main(isempty(ARGS) ? 1000 : parse(Int, ARGS[1]))
