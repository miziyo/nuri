# 034 기준해: Cone Clutch 시험 모델 K1~K4의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (033 reference.jl과 같은 방법: 사건은 걸음 안 이분법, 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# 클러치 핵심은 032와 같다: S = ω_F − ω_B가 0을 지나면 충격량으로 S = 0, 잠긴 토크로 판정.
# 한계: s = (N − N_min) r [N ≥ N_min], tK = μ_k s, tP = μ_s s, tM = −μ_s s, r = (d_o³ − d_i³) / ((d_o² − d_i²) 3 sin θ).
# K1, K2 (PS): N은 입력이다. K1의 N = N_min 교차 시각은 걸음 경계로 나눈다.
# K3, K4 (conserving): 상태에 연결 위치 x [m]와 질량 속도 v [m/s]를 더한다. s = x dir.
#   연결 모드 l: −1 뒤 접촉 (뒤 멈춤이 있고 s < 0), 0 빈 구간, 1 링 접촉 (N < N_min), 2 링 접촉 (N ≥ N_min).
#   F_back = k x + c v (l = −1), F_stroke = k (x − gap dir) + c v (l ≥ 1), f_S = F_back + F_stroke + b_l v,
#   N = F_stroke dir = k (s − gap) + c v dir. 연결 사건 (s = gap, s = 0, N = N_min)은 감시 함수로 찾는다.
# 사용 (저장소 최상위): julia prototypes/034-cone-clutch/reference.jl [기록 간격당 걸음 수 (기본 2000)] [모델 ...]
using Printf

setprecision(BigFloat, 128)

cone_radius(d_o, d_i, theta_deg) = (d_o^3 - d_i^3) / (d_o^2 - d_i^2) / (3 * sin(theta_deg * BigFloat(pi) / 180))

const DEFAULT_RADIUS = cone_radius(big"0.15", big"0.1", 12)
const K2_RADIUS = cone_radius(big"0.2", big"0.12", 20)
# K1의 N = 17 − 17 cos 1.5t = 1인 시각.
const K1_BREAKS = let c = acos(big"16" / 17) / big"1.5", period = 2 * BigFloat(pi) / big"1.5"
    BigFloat[c, period - c, period + c, 2 * period - c]
end

# 연결 (conserving) 매개변수. linkage = nothing이면 PS다.
const K3_LINK = (gap=big"0.003", k=big"1e6", c=big"1e3", b_l=big"100", dir=1, back_stop=true, mass=big"0.5")
const K4_LINK = (gap=big"0.003", k=big"1e6", c=big"1e3", b_l=big"100", dir=-1, back_stop=false, mass=big"0.5")

# 상태 y = [θ_F, ω_B, ω_F] (PS) 또는 [θ_F, ω_B, ω_F, x, v] (conserving).
# rot(t, y, τ): 회전 쪽 미분식 [θ_F′, ω_B′, ω_F′]. normal(t, y): PS의 수직력 입력 N [N].
const MODELS = Dict(
    # K1: J_B 0.3 (10 rad/s, 토크 0.6 sin 2t), J_F 1 + 감쇠 0.5 + 스프링 2, N = 17 − 17 cos 1.5t.
    "K1" => (stop_s=6, y0=BigFloat[0, 10, 0], breaks=K1_BREAKS, linkage=nothing, link0=0,
        radius=DEFAULT_RADIUS, mu_s=big"0.35", mu_k=big"0.3", force_min=big"1",
        rot=(t, y, tau) -> [y[3], (big"0.6" * sin(2 * t) + tau) / big"0.3", -tau - big"0.5" * y[3] - 2 * y[1]],
        normal=(t, y) -> 17 - 17 * cos(big"1.5" * t), force=t -> zero(t)),
    # K2: J_B 0.2 (토크 1 + 1.5 sin πt), J_F 0.5 + 스프링 5, N = 20, 처음 잠김.
    "K2" => (stop_s=5, y0=BigFloat[0, 0, 0], breaks=BigFloat[], linkage=nothing, link0=0,
        radius=K2_RADIUS, mu_s=big"0.4", mu_k=big"0.3", force_min=big"5",
        rot=(t, y, tau) -> [y[3], (1 + big"1.5" * sinpi(t) + tau) / big"0.2", (-tau - 5 * y[1]) / big"0.5"],
        normal=(t, y) -> big"20", force=t -> zero(t)),
    # K3: K1의 회전 쪽, 연결 dir +1 (뒤 멈춤), x0 = 0, 질량 0.5, 힘 5 + 30 sin t.
    "K3" => (stop_s=8, y0=BigFloat[0, 10, 0, 0, 0], breaks=BigFloat[], linkage=K3_LINK, link0=0,
        radius=DEFAULT_RADIUS, mu_s=big"0.35", mu_k=big"0.3", force_min=big"1",
        rot=(t, y, tau) -> [y[3], (big"0.6" * sin(2 * t) + tau) / big"0.3", -tau - big"0.5" * y[3] - 2 * y[1]],
        normal=nothing, force=t -> 5 + 30 * sin(t)),
    # K4: K2의 회전 쪽, 연결 dir −1 (뒤 멈춤 없음), x0 = −0.00302 (예압 20 N), 처음 잠김, 질량 0.5, 힘 −14 − 16 cos 1.3t.
    "K4" => (stop_s=6, y0=BigFloat[0, 0, 0, big"-0.00302", 0], breaks=BigFloat[], linkage=K4_LINK, link0=2,
        radius=DEFAULT_RADIUS, mu_s=big"0.4", mu_k=big"0.3", force_min=big"2",
        rot=(t, y, tau) -> [y[3], (1 + big"1.5" * sinpi(t) + tau) / big"0.2", (-tau - 5 * y[1]) / big"0.5"],
        normal=nothing, force=t -> -14 - 16 * cos(big"1.3" * t)),
)

slip(y) = y[3] - y[2]

# 링 접촉의 수직력 N = k (s − gap) + c v dir.
link_normal(y, L) = L.k * (y[4] * L.dir - L.gap) + L.c * y[5] * L.dir

function normal_force(t, y, link, p)
    if p.linkage === nothing
        return p.normal(t, y)
    end
    if link == 2
        return link_normal(y, p.linkage)
    end
    return zero(t)
end

function limits(t, y, link, p)
    N = normal_force(t, y, link, p)
    if N >= p.force_min
        scale = (N - p.force_min) * p.radius
    else
        scale = zero(t)
    end
    return p.mu_k * scale, p.mu_s * scale, -p.mu_s * scale
end

function rhs(t, y, tau, link, p)
    rotational = p.rot(t, y, tau)
    if p.linkage === nothing
        return rotational
    end
    L = p.linkage
    x = y[4]
    v = y[5]
    force = L.b_l * v
    if link == -1
        force += L.k * x + L.c * v
    elseif link >= 1
        force += L.k * (x - L.gap * L.dir) + L.c * v
    end
    return [rotational; v; (p.force(t) - force) / L.mass]
end

# S′이 τ에 일차이므로 S′(τ_L) = 0을 푼다.
function lock_torque(t, y, link, p)
    free = slip(rhs(t, y, zero(t), link, p))
    unit = slip(rhs(t, y, one(t), link, p))
    return -free / (unit - free)
end

function clutch_torque(t, y, mode, p)
    clutch, link = mode
    if clutch == 0
        return lock_torque(t, y, link, p)
    end
    kinetic, _, _ = limits(t, y, link, p)
    return clutch * kinetic
end

mode_rhs(t, y, mode, p) = rhs(t, y, clutch_torque(t, y, mode, p), mode[2], p)

# 감시 함수: 연결 2개 (PS는 −1), 클러치 2개. 양수가 되면 사건이다.
function guards(t, y, mode, p)
    clutch, link = mode
    if p.linkage === nothing
        link_values = (-one(t), -one(t))
    else
        L = p.linkage
        s = y[4] * L.dir
        if link == 0
            link_values = (s - L.gap, L.back_stop ? -s : -one(t))
        elseif link == -1
            link_values = (s, -one(t))
        elseif link == 1
            link_values = (L.gap - s, link_normal(y, L) - p.force_min)
        else
            link_values = (L.gap - s, p.force_min - link_normal(y, L))
        end
    end
    if clutch == 1
        clutch_values = (-slip(y), -one(t))
    elseif clutch == -1
        clutch_values = (slip(y), -one(t))
    else
        tau = lock_torque(t, y, link, p)
        _, upper, lower = limits(t, y, link, p)
        clutch_values = (tau - upper, lower - tau)
    end
    return [link_values..., clutch_values...]
end

# 잠김 판정: 잠긴 모드의 토크가 한계 안이면 0, 아니면 미끄럼 방향. margins에 한계까지의 거리를 쌓는다.
function lock_decision(t, y, old_clutch, link, p, margins)
    tau = lock_torque(t, y, link, p)
    kinetic, upper, lower = limits(t, y, link, p)
    push!(margins, Float64(min(upper - tau, tau - lower)))
    if tau > upper
        return 1
    elseif tau < lower
        return -1
    elseif kinetic <= 0
        return -old_clutch
    end
    return 0
end

# 충격량 방향 f(τ=1) − f(τ=0)으로 S를 0에 맞춘다 (회전 속도 상태만 바뀐다).
function reset_slip(t, y, link, p)
    direction = rhs(t, y, one(t), link, p) .- rhs(t, y, zero(t), link, p)
    impulse = -slip(y) / slip(direction)
    return y .+ impulse .* direction
end

function initial_mode(p, margins)
    y = p.y0
    link = p.link0
    S = slip(y)
    if S > 0
        return (1, link)
    elseif S < 0
        return (-1, link)
    end
    return (lock_decision(zero(S), y, 1, link, p, margins), link)
end

function rk4_step(t, y, h, mode, p)
    k1 = mode_rhs(t, y, mode, p)
    k2 = mode_rhs(t + h / 2, y .+ (h / 2) .* k1, mode, p)
    k3 = mode_rhs(t + h / 2, y .+ (h / 2) .* k2, mode, p)
    k4 = mode_rhs(t + h, y .+ h .* k3, mode, p)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

function next_link(t, y, link, guard, p)
    if guard == 1
        if link == 0
            return link_normal(y, p.linkage) >= p.force_min ? 2 : 1
        end
        return 0
    end
    if link == 0
        return -1
    elseif link == 1
        return 2
    end
    return 1
end

# 한 걸음 [t, t + h]를 사건으로 나눠 푼다.
function event_step(t, y, h, mode, p, events, margins)
    remaining = h
    while true
        candidate = rk4_step(t, y, remaining, mode, p)
        crossed = findfirst(g -> g > 0, guards(t + remaining, candidate, mode, p))
        if crossed === nothing
            return candidate, mode
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            index = findfirst(g -> g > 0, guards(t + middle, rk4_step(t, y, middle, mode, p), mode, p))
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
        clutch, link = mode
        if first_guard <= 2
            mode = (clutch, next_link(t, y, link, first_guard, p))
        elseif clutch == 0
            mode = (first_guard == 3 ? 1 : -1, link)
        else
            y = reset_slip(t, y, link, p)
            mode = (lock_decision(t, y, clutch, link, p, margins), link)
        end
        push!(events, Float64(t))
        if remaining <= 0
            return y, mode
        end
    end
end

outputs(y, p) = p.linkage === nothing ? [y[2], y[3]] : [y[2], y[3], y[4]]

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    events = Float64[]
    margins = Float64[]
    mode = initial_mode(p, margins)
    records = [outputs(y, p)]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            t_next = t + h
            # 꺾임 시각이 걸음 안에 있으면 그 시각에서 걸음을 나눈다.
            split = findfirst(b -> t < b < t_next, p.breaks)
            if split === nothing
                y, mode = event_step(t, y, h, mode, p, events, margins)
            else
                b = p.breaks[split]
                y, mode = event_step(t, y, b - t, mode, p, events, margins)
                y, mode = event_step(b, y, t_next - b, mode, p, events, margins)
            end
        end
        push!(records, outputs(y, p))
    end
    return records, events, margins
end

function main(steps_per_record)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["K1", "K2", "K3", "K4"])
        p = MODELS[name]
        coarse, events, margins = solve_records(p, steps_per_record)
        middle, events_middle, _ = solve_records(p, 2 * steps_per_record)
        fine, events_fine, _ = solve_records(p, 4 * steps_per_record)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in axes(values, 1)])
        @printf("%s: 사건 %d개 (h/2 %d, h/4 %d), 외삽 두 단계의 상대 차이 %.2e, 잠김 판정 %d번, 한계까지 최소 거리 %.3g\n",
            name, length(events), length(events_middle), length(events_fine), Float64(change), length(margins),
            isempty(margins) ? NaN : minimum(abs, margins))
        @printf("   사건 시각: %s\n", join([@sprintf("%.6f", e) for e in events], " "))
        header = p.linkage === nothing ? "t_s,w_b,w_f" : "t_s,w_b,w_f,x"
        open(joinpath(folder, "cone_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
