# 040 기준해: Dog Clutch "Dynamic modal" 시험 모델 MD1~MD3의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (039 reference.jl과 같은 방법: 걸음 안 이분법 사건, 걸음 시작의 모드 정리, 계단 시각 나누기, h, h/2, h/4의 두 단계 Richardson 외삽).
# 시제품 부품 코드를 쓰지 않는다. 법칙은 notes.md.
#
# 상태 y = [ω_H, ω_R, u, w] (u = dir X [m], w = u' [m/s]). 모드 = (잠김 여부, 링 상태).
# 링 상태: :free, :back (u = 0 접촉), :front (u = gap + h 접촉), :fast_pos (막힘, Δω > w_t), :slow (막힘, |Δω| ≤ w_t), :fast_neg (막힘, Δω < −w_t).
# 회전: 풂이면 J_H ω_H' = τ − d_h ω_H − d_c Δω, J_R ω_R' = −d_r ω_R + d_c Δω, T = 0.
#       잠김이면 (J_H + J_R) ω' = τ − (d_h + d_r) ω, T = τ − d_h ω − J_H ω'.
# 링 (u 방향, F_u = dir F): 풂 자유 m w' = F_u − b_d w, 잠김 자유 m w' = F_u − b_e w,
#       막힘 m w' = F_u − k_b (u − gap − ov) − c_b w (링 점성 없음), 접촉 w = 0.
# 사건: 결합 (u ≥ gap + ov이고 |Δω| ≤ w_t: 각운동량 보존 충격 ω = (J_H ω_H + J_R ω_R)/(J_H + J_R)), 막힘, 막힘의 속도 띠,
#       풂 (u < gap), 멈춤 충돌 (w = 0, 위치를 경계에), 멈춤에서 떠남 (F_u가 문턱 f_tol을 넘어 밀어냄: w = ±v_tol).
# 사용 (저장소 최상위): julia prototypes/040-dog-clutch-modal/reference.jl [모델 ...]
using Printf

setprecision(BigFloat, 128)

const BIG_PI = BigFloat(pi)
const W_T = 5 * 2 * BIG_PI / 60
const GAP = big"0.003"
const HEIGHT = big"0.01"
const OVERLAP = big"0.003"
const B_E = big"100"
const B_D = big"50"
const V_TOL = big"0.1"
const F_TOL = big"0.001"

step_sum(t, steps) = sum((t >= time ? delta : zero(BigFloat)) for (time, delta) in steps; init=zero(BigFloat))

const MODELS = Dict(
    "MD1" => (stop_s=4, jh=big"0.05", jr=big"0.1", dh=big"0.05", dr=big"0.1", dc=big"2", mass=big"1", direction=1,
        back_stop=true, kb=big"1e7", cb=big"300", y0=BigFloat[20, 0, 0, 0],
        torque=(t, tb) -> step_sum(tb, ((big"0.5", big"2"), (big"2.5", big"-2"))),
        force=(t, tb) -> step_sum(tb, ((big"0", big"40"), (big"1", big"-100"), (big"2", big"120"))),
        breaks=BigFloat[big"0.5", 1, 2, big"2.5"]),
    "MD2" => (stop_s=2, jh=big"0.02", jr=big"0.04", dh=big"0", dr=big"0.3", dc=big"0", mass=big"0.5", direction=-1,
        back_stop=true, kb=big"1e7", cb=big"300", y0=BigFloat[5, 5, big"0.013", 0],
        torque=(t, tb) -> big"1.5" * sin(3 * BIG_PI * t),
        force=(t, tb) -> -30 + step_sum(tb, ((big"0.5", big"45"), (big"0.56", big"-45"), (big"1", big"90"))),
        breaks=BigFloat[big"0.5", big"0.56", 1]),
    "MD3" => (stop_s=1, jh=big"0.01", jr=big"0.01", dh=big"0", dr=big"0", dc=big"0.05", mass=big"0.2", direction=1,
        back_stop=false, kb=big"1e5", cb=big"50", y0=BigFloat[3, 0, big"0.001", 0],
        torque=(t, tb) -> big"0.04",
        force=(t, tb) -> 30 * sin(4 * BIG_PI * t),
        breaks=BigFloat[]),
)

mutable struct Mode
    locked::Bool
    ring::Symbol
end
Base.copy(m::Mode) = Mode(m.locked, m.ring)

blocked(m::Mode) = m.ring in (:fast_pos, :slow, :fast_neg)

function rotation_rates(p, t, y, m::Mode, t_branch)
    tau = p.torque(t, t_branch)
    if m.locked
        omega = y[1]
        accel = (tau - (p.dh + p.dr) * omega) / (p.jh + p.jr)
        return accel, accel
    end
    slip = y[1] - y[2]
    return (tau - p.dh * y[1] - p.dc * slip) / p.jh, (-p.dr * y[2] + p.dc * slip) / p.jr
end

function rhs(p, t, y, m::Mode, t_branch)
    accel_h, accel_r = rotation_rates(p, t, y, m, t_branch)
    if m.ring in (:back, :front)
        return [accel_h, accel_r, zero(BigFloat), zero(BigFloat)]
    end
    push = p.direction * p.force(t, t_branch)
    if blocked(m)
        ring_accel = (push - p.kb * (y[3] - GAP - OVERLAP) - p.cb * y[4]) / p.mass
    else
        viscous = m.locked ? B_E : B_D
        ring_accel = (push - viscous * y[4]) / p.mass
    end
    return [accel_h, accel_r, y[4], ring_accel]
end

function clutch_torque(p, t, y, m::Mode)
    if !m.locked
        return zero(BigFloat)
    end
    accel_h, _ = rotation_rates(p, t, y, m, t)
    return p.torque(t, t) - p.dh * y[1] - p.jh * accel_h
end

# 감시 함수 (모두 상승 교차). 7: 접촉 떠남, 다른 번호는 모드별 뜻 (아래 apply).
# t는 연속 함수 (사인)의 시각, tb는 계단 함수의 구간을 고르는 시각 (걸음 가운데)이다.
function guards(p, t, y, m::Mode, tb=t)
    g = fill(-one(BigFloat), 6)
    u = y[3]
    slip = y[1] - y[2]
    push = p.direction * p.force(t, tb)
    if m.ring == :free && !m.locked
        g[1] = u - GAP - OVERLAP
        if p.back_stop
            g[2] = -u
        end
    elseif m.ring == :free && m.locked
        g[2] = u - GAP - HEIGHT
        g[3] = GAP - u
    elseif m.ring == :back
        g[4] = push - F_TOL
    elseif m.ring == :front
        g[4] = -push - F_TOL
    else
        g[3] = GAP - u
        if m.ring == :fast_pos
            g[5] = W_T - slip
        elseif m.ring == :fast_neg
            g[6] = W_T + slip
        else
            g[1] = u - GAP - OVERLAP
            g[5] = slip - W_T
            g[6] = -slip - W_T
        end
    end
    return g
end

function lock!(p, y)
    omega = (p.jh * y[1] + p.jr * y[2]) / (p.jh + p.jr)
    y[1] = omega
    y[2] = omega
end

# 감시 guard를 넘은 점에서 모드와 상태를 바꾼다 (상태 y를 고칠 수 있다).
function apply(p, t, y, m::Mode, guard)
    new = copy(m)
    slip = y[1] - y[2]
    u = y[3]
    if m.ring == :free && !m.locked
        if guard == 1
            if abs(slip) <= W_T
                lock!(p, y)
                new.locked = true
            else
                new.ring = slip > 0 ? :fast_pos : :fast_neg
            end
        elseif guard == 2 && y[4] < 0
            y[3] = zero(BigFloat)
            y[4] = zero(BigFloat)
            new.ring = :back
        end
    elseif m.ring == :free && m.locked
        if guard == 2 && y[4] > 0
            y[3] = GAP + HEIGHT
            y[4] = zero(BigFloat)
            new.ring = :front
        elseif guard == 3
            new.locked = false
        end
    elseif m.ring == :back && guard == 4
        y[3] = zero(BigFloat)
        y[4] = V_TOL
        new.ring = :free
    elseif m.ring == :front && guard == 4
        y[3] = GAP + HEIGHT
        y[4] = -V_TOL
        new.ring = :free
    elseif blocked(m)
        if guard == 3
            new.ring = :free
        elseif m.ring == :slow && guard == 1
            lock!(p, y)
            new.locked = true
            new.ring = :free
        elseif m.ring == :slow && guard == 5
            new.ring = :fast_pos
        elseif m.ring == :slow && guard == 6
            new.ring = :fast_neg
        elseif guard == 5 || guard == 6
            if u >= GAP + OVERLAP
                lock!(p, y)
                new.locked = true
                new.ring = :free
            else
                new.ring = :slow
            end
        end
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
        if m.locked == before.locked && m.ring == before.ring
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

# 감시 함수의 시각 t는 계단 함수 구간을 고르는 데 쓴다. 걸음 안에서는 걸음 가운데 시각의 구간을 쓴다.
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
        if m.locked != before.locked || m.ring != before.ring
            push!(events, (Float64(t), first_guard))
        end
        if remaining <= 0
            return y, m
        end
    end
end

outputs(p, t, y, m) = [y[1], y[2], clutch_torque(p, t, y, m), p.direction * y[3]]

function initial_mode(p)
    u = p.y0[3]
    if p.back_stop && u <= 0
        return Mode(false, :back)
    end
    return Mode(false, :free)
end

# 시작: 결합 구역이면 잠그고, 앞 멈춤 위치에서 앞으로 밀리면 접촉으로 둔다.
function start(p, y, events)
    m = settle(p, zero(BigFloat), y, initial_mode(p), events)
    if m.locked && m.ring == :free && y[3] >= GAP + HEIGHT && p.direction * p.force(zero(BigFloat), zero(BigFloat)) > 0
        y[3] = GAP + HEIGHT
        y[4] = zero(BigFloat)
        m.ring = :front
    end
    return m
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

const STEPS = Dict("MD1" => 4000, "MD2" => 1000, "MD3" => 1000)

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
        same = length(events) == length(events_fine) ? maximum(abs(a[1] - b[1]) for (a, b) in zip(events, events_fine); init=0.0) : NaN
        @printf("   사건 시각 차이 (h와 h/4): %.2e\n", same)
        open(joinpath(folder, "modal_dog_clutch_reference_$name.csv"), "w") do io
            println(io, "t_s,w_h,w_r,torque,x")
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? ["MD1", "MD2", "MD3"] : ARGS)
