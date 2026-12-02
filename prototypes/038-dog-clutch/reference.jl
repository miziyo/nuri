# 038 기준해: Dog Clutch (Two-mode) 시험 모델 G1~G3의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (037 reference.jl과 같은 방법: 사건은 걸음 안 이분법, 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# 클러치: 풂 (전달 토크 0), 잠김 (Δω = ω_H − ω_R = 0, 강체). 결합 E = (논리 S == 1, PS z ≥ gap + overlap) 이고 |Δω| ≤ w.
# 결합하면 운동량 보존 충격으로 속도를 맞춘다. 풂: 논리 S == 0, PS z < gap.
# 결합 사건: g1 = w − Δω, g2 = w + Δω (PS는 각각 min(·, z − z_e)), 사건에서 E와 |Δω| ≤ w를 확인한다. 풂 사건 (PS): g3 = gap − z.
# 논리 S의 계단 시각은 걸음 경계로 나누고 그 시각에 모드를 맞춘다 (결합이면 충격).
# 사용 (저장소 최상위): julia prototypes/038-dog-clutch/reference.jl [기록 간격당 걸음 수 (기본 2000)] [모델 ...]
using Printf

setprecision(BigFloat, 128)

const W = 5 * 2 * BigFloat(pi) / 60      # 5 rpm [rad/s]
const GAP = big"0.003"
const OVERLAP = big"0.003"
const HEIGHT = big"0.01"

# 상태와 모델: 각 모델은 rhs(t, y, locked), slip(y), lock(y) (충격 뒤 상태), outputs(y, locked, t), z(t) (PS만), steps.
# G1: y = [ω_H, ω_R]. J_H 0.5, J_R 1, 토크 1 (H), 4 (R), 감쇠 0.2 (H), 0.1 (R).
const G1 = (stop_s=5, y0=BigFloat[5, 0], position=false,
    steps=[(big"0.52", 1), (big"3.03", 0), (big"3.12", 1)],
    rhs=(t, y, locked) -> if locked
        a = (1 + 4 - big"0.2" * y[1] - big"0.1" * y[2]) / big"1.5"
        [a, a]
    else
        [(1 - big"0.2" * y[1]) / big"0.5", (4 - big"0.1" * y[2]) / 1]
    end,
    slip=y -> y[1] - y[2],
    lock=y -> begin
        w = (big"0.5" * y[1] + 1 * y[2]) / big"1.5"
        [w, w]
    end,
    outputs=(y, locked, t) -> [y[1], y[2], locked ? one(BigFloat) : zero(BigFloat)])

# G2: y = [θ_j, ω_j, ω_H]. J_H 1, J_j 2, 스프링 4 (j), 기어 ω_r = −3 ω_j, 토크 0.5 sin 3t (H).
# 잠김: (9 J_H + J_j) ω_j' = −3 τ_H − 4 θ_j, ω_H = −3 ω_j. 충격: (9 J_H + J_j) ω_j⁺ = J_j ω_j − 3 J_H ω_H.
const G2 = (stop_s=6, y0=BigFloat[0, 0, big"0.3"], position=false,
    steps=[(big"0.21", 1), (big"2.53", 0), (big"3.47", 1)],
    rhs=(t, y, locked) -> begin
        torque = big"0.5" * sin(3 * t)
        if locked
            a = (-3 * torque - 4 * y[1]) / (9 + 2)
            [y[2], a, -3 * a]
        else
            [y[2], -4 * y[1] / 2, torque / 1]
        end
    end,
    slip=y -> y[3] + 3 * y[2],
    lock=y -> begin
        w = (2 * y[2] - 3 * 1 * y[3]) / (9 + 2)
        [y[1], w, -3 * w]
    end,
    outputs=(y, locked, t) -> [y[3], y[2], locked ? one(BigFloat) : zero(BigFloat)])

# G3: y = [θ_r, ω_r, ω_H]. J_H 0.4, J_R 0.6, 감쇠 0.05, 스프링 0.5 (R), 토크 0.6 sin 2t (H), z = 0.008 + 0.007 sin 1.5t.
const G3 = (stop_s=6, y0=BigFloat[0, big"3.8", 3], position=true, steps=Tuple{BigFloat, Int}[],
    z=t -> big"0.008" + big"0.007" * sin(big"1.5" * t),
    rhs=(t, y, locked) -> begin
        torque = big"0.6" * sin(2 * t)
        if locked
            a = (torque - big"0.05" * y[2] - big"0.5" * y[1]) / 1
            [y[2], a, a]
        else
            [y[2], (-big"0.05" * y[2] - big"0.5" * y[1]) / big"0.6", torque / big"0.4"]
        end
    end,
    slip=y -> y[3] - y[2],
    lock=y -> begin
        w = (big"0.6" * y[2] + big"0.4" * y[3]) / 1
        [y[1], w, w]
    end,
    outputs=(y, locked, t) -> begin
        z = max(big"0.008" + big"0.007" * sin(big"1.5" * t), zero(BigFloat))
        [y[3], y[2], min(z, locked ? GAP + HEIGHT : GAP + OVERLAP)]
    end)

const MODELS = Dict("G1" => G1, "G2" => G2, "G3" => G3)

function signal_value(p, t)
    value = 0
    for (time, level) in p.steps
        if t >= time
            value = level
        end
    end
    return value
end

engage_enabled(p, t) = p.position ? p.z(t) >= GAP + OVERLAP : signal_value(p, t) == 1
can_engage(p, t, y) = engage_enabled(p, t) && abs(p.slip(y)) <= W

function guards(p, t, y, locked)
    if locked
        release = p.position ? GAP - p.z(t) : -one(BigFloat)
        return [-one(BigFloat), -one(BigFloat), release]
    end
    slip = p.slip(y)
    if p.position
        margin = p.z(t) - GAP - OVERLAP
        return [min(W - slip, margin), min(W + slip, margin), -one(BigFloat)]
    end
    if signal_value(p, t) == 1
        return [W - slip, W + slip, -one(BigFloat)]
    end
    return [-one(BigFloat), -one(BigFloat), -one(BigFloat)]
end

function rk4_step(p, t, y, h, locked)
    k1 = p.rhs(t, y, locked)
    k2 = p.rhs(t + h / 2, y .+ (h / 2) .* k1, locked)
    k3 = p.rhs(t + h / 2, y .+ (h / 2) .* k2, locked)
    k4 = p.rhs(t + h, y .+ h .* k3, locked)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

# 사건 뒤 모드: 결합 감시 함수 (1, 2)면 결합 조건을 확인해 충격으로 잠근다. 풂 감시 함수 (3)면 푼다.
function apply_guard(p, t, y, locked, guard)
    if !locked && guard <= 2 && can_engage(p, t, y)
        return p.lock(y), true
    elseif locked && guard == 3
        return y, false
    end
    return y, locked
end

# 계단 시각 (또는 시작)에서 모드를 맞춘다.
function settle(p, t, y, locked)
    if locked
        if !p.position && signal_value(p, t) == 0
            return y, false
        end
        if p.position && p.z(t) < GAP
            return y, false
        end
        return y, true
    end
    if can_engage(p, t, y)
        return p.lock(y), true
    end
    return y, false
end

function event_step(p, t, y, h, locked, events)
    remaining = h
    while true
        candidate = rk4_step(p, t, y, remaining, locked)
        old_guards = guards(p, t, y, locked)
        new_guards = guards(p, t + remaining, candidate, locked)
        crossed = findfirst(k -> old_guards[k] <= 0 && new_guards[k] > 0, eachindex(new_guards))
        if crossed === nothing
            return candidate, locked
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            values = guards(p, t + middle, rk4_step(p, t, y, middle, locked), locked)
            index = findfirst(k -> old_guards[k] <= 0 && values[k] > 0, eachindex(values))
            if index === nothing
                low = middle
            else
                high = middle
                first_guard = index
            end
        end
        y = rk4_step(p, t, y, high, locked)
        t += high
        remaining -= high
        y, new_locked = apply_guard(p, t, y, locked, first_guard)
        if new_locked != locked
            push!(events, Float64(t))
        end
        locked = new_locked
        if remaining <= 0
            return y, locked
        end
    end
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y, locked = settle(p, zero(BigFloat), copy(p.y0), false)
    events = Float64[]
    records = [p.outputs(y, locked, zero(BigFloat))]
    breaks = [time for (time, _) in p.steps]
    # 다음에 처리할 계단 번호. 계단 시각이 걸음 격자와 겹쳐도 반올림으로 놓치지 않게 번호로 따라간다.
    pending = 1
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            t_next = t + h
            if pending > length(breaks) || breaks[pending] > t_next + h / 1000
                y, locked = event_step(p, t, y, h, locked, events)
                continue
            end
            b = max(breaks[pending], t)
            pending += 1
            if b > t
                y, locked = event_step(p, t, y, b - t, locked, events)
            end
            before = locked
            y, locked = settle(p, b, y, locked)
            if before != locked
                push!(events, Float64(b))
            end
            if b < t_next
                y, locked = event_step(p, b, y, t_next - b, locked, events)
            end
        end
        push!(records, p.outputs(y, locked, t0 + interval))
    end
    return records, events
end

function main(steps_per_record)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["G1", "G2", "G3"])
        p = MODELS[name]
        coarse, events = solve_records(p, steps_per_record)
        middle, events_middle = solve_records(p, 2 * steps_per_record)
        fine, events_fine = solve_records(p, 4 * steps_per_record)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        # X (3열)는 모드와 z로 정해지므로 외삽하지 않고 가장 고운 값을 쓴다.
        for i in eachindex(extrapolated)
            extrapolated[i][3] = fine[i][3]
        end
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in 1:2])
        @printf("%s: 모드 바뀜 %d개 (h/2 %d, h/4 %d), 외삽 두 단계의 상대 차이 %.2e\n",
            name, length(events), length(events_middle), length(events_fine), Float64(change))
        @printf("   바뀐 시각: %s\n", join([@sprintf("%.6f", e) for e in events], " "))
        open(joinpath(folder, "dog_clutch_reference_$name.csv"), "w") do io
            println(io, "t_s,w_h,w_r,x")
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
