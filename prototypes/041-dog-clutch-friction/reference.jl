# 041 기준해: Dog Clutch "Friction clutch approximation" 시험 모델 FC1~FC3의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (040 reference.jl과 같은 방법: 걸음 안 이분법 사건, 걸음 시작의 모드 정리, 계단·꺾임 시각 나누기, h, h/2, h/4의 두 단계 외삽).
# 시제품 부품 코드를 쓰지 않는다. 법칙은 notes.md.
#
# 상태 y = [ω_H, ω_R, u, w] (conserving: u = dir X [m], w = u' [m/s]. PS: u, w는 쓰지 않고 결합 좌표는 입력 z(t)).
# 모드 = (클러치, zone, speed). 클러치: :pos (Δω > 0 미끄러짐, T = tK), :neg (T = −tK), :locked. Δω = ω_H − ω_R, T는 H → R 토크.
# zone: 1 뒤 멈춤 (u < 0), 2 [0, gap] (PS는 (−∞, gap]), 3 (gap, gap + ov), 4 [gap + ov, gap + h], 5 (gap + h, ∞).
# speed (conserving, zone 3, ω_e 유한): :slow, :fast_pos (Δω > ω_e), :fast_neg. 막힘 = zone 3이고 speed가 :slow가 아님.
# 한계: λ = (u − gap − ov)/(h − ov) (zone 4), 1 (zone 5), 0 (그 밖). tK = λ T_max, tP = 1.1 tK.
# 회전: 미끄러짐 J_H ω_H' = τ − d_h ω_H − T, J_R ω_R' = −d_r ω_R + T. 잠김 (J_H + J_R) ω' = τ − (d_h + d_r) ω, T = τ − d_h ω − J_H ω'.
# 링: m w' = dir F − b w − 멈춤 (zone 1: k_t u + c_t w, zone 5: k_t (u − gap − h) + c_t w, 막힘: k_t (u − gap) + c_t w).
# 사용 (저장소 최상위): julia prototypes/041-dog-clutch-friction/reference.jl [모델 ...]
using Printf

setprecision(BigFloat, 128)

const BIG_PI = BigFloat(pi)
const GAP = big"0.003"
const HEIGHT = big"0.01"
const OVERLAP = big"0.003"
const K_T = big"1e6"
const C_T = big"1e3"
const B_L = big"100"
const T_MAX = big"10"
const STATIC_RATIO = big"1.1"

step_sum(t, steps) = sum((t >= time ? delta : zero(BigFloat)) for (time, delta) in steps; init=zero(BigFloat))
ramp(t, start) = t > start ? t - start : zero(BigFloat)

const MODELS = Dict(
    "FC1" => (stop_s=3, ps=true, jh=big"0.05", jr=big"0.1", dh=big"0.05", dr=big"0.1", mass=big"1", direction=1,
        back_stop=false, engagement_speed=BigFloat(Inf), initial_locked=false, y0=BigFloat[20, 0, 0, 0],
        torque=(t, tb) -> step_sum(tb, ((big"1.505", big"12"), (big"1.805", big"-12"))),
        force=(t, tb) -> zero(BigFloat),
        position=t -> big"0.01" * t - big"0.01" * ramp(t, 1) - big"0.01" * ramp(t, 2),
        breaks=BigFloat[1, big"1.505", big"1.805", 2]),
    "FC2" => (stop_s=4, ps=false, jh=big"0.05", jr=big"0.1", dh=big"0.05", dr=big"0.3", mass=big"1", direction=1,
        back_stop=true, engagement_speed=big"5", initial_locked=false, y0=BigFloat[20, 0, 0, 0],
        torque=(t, tb) -> step_sum(tb, ((big"2.5", big"3"),)),
        force=(t, tb) -> step_sum(tb, ((big"0", big"40"), (big"2", big"-100"), (big"3", big"100"))),
        position=nothing,
        breaks=BigFloat[2, big"2.5", 3]),
    "FC3" => (stop_s=1, ps=false, jh=big"0.01", jr=big"0.02", dh=big"0", dr=big"0", mass=big"0.5", direction=-1,
        back_stop=true, engagement_speed=BigFloat(Inf), initial_locked=true, y0=BigFloat[0, 0, big"0.008", 0],
        torque=(t, tb) -> 8 * sin(4 * BIG_PI * t),
        force=(t, tb) -> zero(BigFloat),
        position=nothing,
        breaks=BigFloat[]),
)

mutable struct Mode
    clutch::Symbol
    zone::Int
    speed::Symbol
end
Base.copy(m::Mode) = Mode(m.clutch, m.zone, m.speed)
same(a::Mode, b::Mode) = a.clutch == b.clutch && a.zone == b.zone && a.speed == b.speed

coupling(p, t, y) = p.ps ? p.position(t) : y[3]
tracks_speed(p, zone) = !p.ps && zone == 3 && isfinite(p.engagement_speed)
blocked(m::Mode) = m.zone == 3 && m.speed != :slow

function limits(p, t, y, m::Mode)
    if m.zone == 4
        engagement = (coupling(p, t, y) - GAP - OVERLAP) / (HEIGHT - OVERLAP)
    elseif m.zone == 5
        engagement = one(BigFloat)
    else
        engagement = zero(BigFloat)
    end
    return engagement * T_MAX, STATIC_RATIO * engagement * T_MAX
end

function rotation(p, t, y, m::Mode, tb)
    tau = p.torque(t, tb)
    if m.clutch == :locked
        omega = y[1]
        accel = (tau - (p.dh + p.dr) * omega) / (p.jh + p.jr)
        return accel, accel, tau - p.dh * omega - p.jh * accel
    end
    kinetic, _ = limits(p, t, y, m)
    torque = m.clutch == :pos ? kinetic : -kinetic
    return (tau - p.dh * y[1] - torque) / p.jh, (-p.dr * y[2] + torque) / p.jr, torque
end

function rhs(p, t, y, m::Mode, tb)
    accel_h, accel_r, _ = rotation(p, t, y, m, tb)
    if p.ps
        return [accel_h, accel_r, zero(BigFloat), zero(BigFloat)]
    end
    u = y[3]
    w = y[4]
    force = p.direction * p.force(t, tb) - B_L * w
    if m.zone == 1
        force -= K_T * u + C_T * w
    elseif m.zone == 5
        force -= K_T * (u - GAP - HEIGHT) + C_T * w
    elseif blocked(m)
        force -= K_T * (u - GAP) + C_T * w
    end
    return [accel_h, accel_r, w, force / p.mass]
end

function zone_bounds(p, zone)
    lower = (BigFloat(-Inf), p.back_stop ? zero(BigFloat) : BigFloat(-Inf), GAP, GAP + OVERLAP, GAP + HEIGHT)[zone]
    upper = (zero(BigFloat), GAP, GAP + OVERLAP, GAP + HEIGHT, BigFloat(Inf))[zone]
    return lower, upper
end

function zone_of(p, u)
    if p.back_stop && u < 0
        return 1
    elseif u <= GAP
        return 2
    elseif u < GAP + OVERLAP
        return 3
    elseif u <= GAP + HEIGHT
        return 4
    end
    return 5
end

function speed_of(p, zone, slip)
    if !tracks_speed(p, zone)
        return :slow
    elseif slip > p.engagement_speed
        return :fast_pos
    elseif slip < -p.engagement_speed
        return :fast_neg
    end
    return :slow
end

# 감시 함수 (모두 상승 교차): 1, 2 zone 경계, 3, 4 속도 띠, 5, 6 클러치.
function guards(p, t, y, m::Mode, tb=t)
    g = fill(-one(BigFloat), 6)
    u = coupling(p, t, y)
    slip = y[1] - y[2]
    lower, upper = zone_bounds(p, m.zone)
    if isfinite(lower)
        g[1] = lower - u
    end
    if isfinite(upper)
        g[2] = u - upper
    end
    if tracks_speed(p, m.zone)
        if m.speed == :slow
            g[3] = slip - p.engagement_speed
            g[4] = -slip - p.engagement_speed
        elseif m.speed == :fast_pos
            g[3] = p.engagement_speed - slip
        else
            g[4] = p.engagement_speed + slip
        end
    end
    if m.clutch == :pos
        g[5] = -slip
    elseif m.clutch == :neg
        g[5] = slip
    else
        _, _, torque = rotation(p, t, y, m, tb)
        _, static_limit = limits(p, t, y, m)
        g[5] = torque - static_limit
        g[6] = -static_limit - torque
    end
    return g
end

# 잠근 뒤 잠김 토크가 정지 한계를 넘으면 미끄러짐으로 보낸다.
function locked_or_slip(p, t, y, m::Mode)
    trial = copy(m)
    trial.clutch = :locked
    _, _, torque = rotation(p, t, y, trial, t)
    _, static_limit = limits(p, t, y, trial)
    if torque > static_limit
        trial.clutch = :pos
    elseif torque < -static_limit
        trial.clutch = :neg
    end
    return trial
end

function apply(p, t, y, m::Mode, guard)
    new = copy(m)
    slip = y[1] - y[2]
    if guard == 1 || guard == 2
        new.zone = guard == 1 ? m.zone - 1 : m.zone + 1
        new.speed = speed_of(p, new.zone, slip)
    elseif guard == 3
        new.speed = m.speed == :slow ? :fast_pos : :slow
    elseif guard == 4
        new.speed = m.speed == :slow ? :fast_neg : :slow
    elseif m.clutch == :locked
        new.clutch = guard == 5 ? :pos : :neg
    else
        # 미끄러짐이 0을 지남: 속도를 맞추고 (운동량 보존, 이분법 안에서 이미 같다) 잠김을 확인한다.
        omega = (p.jh * y[1] + p.jr * y[2]) / (p.jh + p.jr)
        y[1] = omega
        y[2] = omega
        new = locked_or_slip(p, t, y, new)
    end
    return new
end

function settle(p, t, y, m::Mode, events)
    for round in 1:20
        g = guards(p, t, y, m)
        index = findfirst(>(0), g)
        if index === nothing
            return m
        end
        before = copy(m)
        m = apply(p, t, y, m, index)
        if same(m, before)
            return m
        end
        push!(events, (Float64(t), index))
    end
    error("모드가 정해지지 않는다 (t = $t)")
end

function rk4_step(p, t, y, h, m)
    t_branch = t + h / 2
    k1 = rhs(p, t, y, m, t_branch)
    k2 = rhs(p, t + h / 2, y .+ (h / 2) .* k1, m, t_branch)
    k3 = rhs(p, t + h / 2, y .+ (h / 2) .* k2, m, t_branch)
    k4 = rhs(p, t + h, y .+ h .* k3, m, t_branch)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

function event_step(p, t, y, h, m, events)
    m = settle(p, t, y, m, events)
    remaining = h
    while true
        branch = t + remaining / 2
        candidate = rk4_step(p, t, y, remaining, m)
        old_guards = guards(p, t, y, m, branch)
        new_guards = guards(p, t + remaining, candidate, m, branch)
        crossed = findfirst(k -> old_guards[k] <= 0 && new_guards[k] > 0, eachindex(new_guards))
        if crossed === nothing
            return candidate, m
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            values = guards(p, t + middle, rk4_step(p, t, y, middle, m), m, branch)
            index = findfirst(k -> old_guards[k] <= 0 && values[k] > 0, eachindex(values))
            if index === nothing
                low = middle
            else
                high = middle
                first_guard = index
            end
        end
        y = rk4_step(p, t, y, high, m)
        t += high
        remaining -= high
        before = copy(m)
        m = apply(p, t, y, m, first_guard)
        if !same(m, before)
            push!(events, (Float64(t), first_guard))
        end
        if remaining <= 0
            return y, m
        end
    end
end

function outputs(p, t, y, m)
    _, _, torque = rotation(p, t, y, m, t)
    position = p.ps ? p.position(t) : p.direction * y[3]
    return [y[1], y[2], torque, position]
end

function start(p, y, events)
    zone = zone_of(p, p.ps ? p.position(zero(BigFloat)) : y[3])
    slip = y[1] - y[2]
    if p.initial_locked || slip == 0
        clutch = :locked
    elseif slip > 0
        clutch = :pos
    else
        clutch = :neg
    end
    return settle(p, zero(BigFloat), y, Mode(clutch, zone, :slow), events)
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    events = Tuple{Float64, Int}[]
    m = start(p, y, events)
    records = [outputs(p, zero(BigFloat), y, m)]
    pending = 1
    while pending <= length(p.breaks) && p.breaks[pending] <= 0
        pending += 1
    end
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            t_next = t + h
            if pending > length(p.breaks) || p.breaks[pending] > t_next + h / 1000
                y, m = event_step(p, t, y, h, m, events)
                continue
            end
            b = max(p.breaks[pending], t)
            pending += 1
            if b > t
                y, m = event_step(p, t, y, b - t, m, events)
            end
            if b < t_next
                y, m = event_step(p, b, y, t_next - b, m, events)
            end
        end
        push!(records, outputs(p, t0 + interval, y, m))
    end
    return records, events
end

const STEPS = Dict("FC1" => 1000, "FC2" => 4000, "FC3" => 1000)

function main(names)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in names
        p = MODELS[name]
        steps = parse(Int, get(ENV, "REFERENCE_STEPS", string(STEPS[name])))
        started = time()
        coarse, events = solve_records(p, steps)
        middle, events_middle = solve_records(p, 2 * steps)
        fine, events_fine = solve_records(p, 4 * steps)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        changes = [maximum(abs.(values[k, :] .- check[k, :])) / max(maximum(abs, values[k, :]), 1e-300) for k in 1:4]
        @printf("%s: 사건 %d개 (h/2 %d, h/4 %d), 외삽 두 단계의 상대 차이 [ω_H %.2e, ω_R %.2e, T %.2e, X %.2e], %.0f s\n",
            name, length(events), length(events_middle), length(events_fine), Float64.(changes)..., time() - started)
        println("   사건 (h/4): ", [(round(e[1], digits=5), e[2]) for e in events_fine])
        open(joinpath(folder, "friction_dog_clutch_reference_$name.csv"), "w") do io
            println(io, "t_s,w_h,w_r,torque,x")
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? ["FC1", "FC2", "FC3"] : ARGS)
