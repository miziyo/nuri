# 039 기준해: Dog Clutch "Dynamic with backlash" 시험 모델 BK1~BK3의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (038 reference.jl과 같은 방법: 사건은 걸음 안 이분법, 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# 시제품 부품 코드를 쓰지 않는다. 모델과 법칙은 notes.md와 bl_models.jl의 설명을 따른다.
#
# 클러치 법칙 (p = 2π/N, 이빨 n의 데드존 가운데는 φ = n p):
#   결합 구역이고 φ가 이빨 n의 양의 면 (n p + δ/2, n p + p/2]이면 T = k (φ − n p − δ/2) + c Δω,
#   음의 면 [n p − p/2, n p − δ/2)이면 T = k (φ − n p + δ/2) + c Δω, 데드존이면 T = 0.
#   conserving 축 힘 (u = dir X 방향 저항): F_u = b u' + 멈춤 (k_t 깊이 + c_t u') + 결합 면 접촉에서 μ |T| / R tanh(4 u' / 1e-3).
#   멈춤: 뒤 u < 0, 앞 u > gap + h, 막힘 gap < u < gap + overlap이고 (면 접촉 또는 |Δω| > ω_e).
#   링: m v' = F(t) − dir F_u, X' = v.
# 사용 (저장소 최상위): julia prototypes/039-dog-clutch-models/reference.jl [모델 ...]
using Printf

setprecision(BigFloat, 128)

const BIG_PI = BigFloat(pi)
const TOOTH_PERIOD = 2 * BIG_PI / 6
const HALF_BACKLASH = 5 * BIG_PI / 180
const GAP = big"0.003"
const OVERLAP = big"0.003"
const HEIGHT = big"0.01"
const STOP_STIFFNESS = big"1e6"
const STOP_DAMPING = big"1e3"
const LINKAGE_VISCOUS = big"100"
const FRICTION_SPEED = big"1e-3"

# 모드: 구역 (1 뒤 멈춤, 2 물러남, 3 반쯤, 4 결합, 5 앞 멈춤), 영역 (1 음의 면, 2 데드존, 3 양의 면), 이빨 n, 속도 (1 느림, 2 Δω > ω_e, 3 Δω < −ω_e), 부호 (1 T ≥ 0, 2 T < 0).
mutable struct Mode
    zone::Int
    region::Int
    tooth::Int
    speed::Int
    sign::Int
end
Base.copy(m::Mode) = Mode(m.zone, m.region, m.tooth, m.speed, m.sign)
Base.:(==)(a::Mode, b::Mode) = (a.zone, a.region, a.tooth, a.speed, a.sign) == (b.zone, b.region, b.tooth, b.speed, b.sign)

# 모델: conserving, k, c, (질량, 링 힘 F(t), 끝 시각, 계단 시각, 토크 원천과 회전 식).
# 상태 y = [φ, ω_H, ω_R] (PS) 또는 [φ, ω_H, ω_R, X, v] (conserving).
const MODELS = Dict(
    "BK1" => (conserving=false, k=big"200", c=big"0.5", stop_s=3, breaks=BigFloat[], y0=BigFloat[0, 10, 0],
        z=t -> big"0.02" * (t - max(t - big"0.6", 0) - max(t - 2, 0) + max(t - big"2.6", 0)),
        rotation=(t, y, T) -> ((1 - T) / big"0.02", (T - big"0.2" * y[3]) / big"0.05")),
    "BK2" => (conserving=true, k=big"100", c=big"1", stop_s=4, breaks=BigFloat[big"0.1", 3], y0=BigFloat[0, 20, 0, 0, 0],
        direction=1, mass=big"1", speed_limit=big"6.5", friction=big"0.05", radius=big"0.05",
        force=t -> (t >= big"0.1" ? 30 : 0) + (t >= 3 ? -60 : 0),
        rotation=(t, y, T) -> begin
            slip = y[2] - y[3]
            ((2 - big"0.05" * y[2] - big"0.2" * slip - T) / big"0.05", (T + big"0.2" * slip - big"0.1" * y[3]) / big"0.1")
        end),
    "BK3" => (conserving=true, k=big"100", c=big"1", stop_s=1, breaks=BigFloat[], y0=BigFloat[0, 0, 0, big"-0.008", 0],
        direction=-1, mass=big"2", speed_limit=BigFloat(Inf), friction=big"0.01", radius=big"0.1",
        force=t -> big"-20",
        rotation=(t, y, T) -> ((80 * sin(4 * BIG_PI * t) - T) / big"0.01", (T - big"0.5" * y[3]) / big"0.02")),
)

engaged(p, zone) = zone == 4 || zone == 5
tracks_region(p, zone) = p.conserving ? zone >= 3 : zone == 4
tracks_speed(p, zone) = p.conserving && zone == 3 && isfinite(p.speed_limit)
tracks_sign(p, zone, region) = p.conserving && engaged(p, zone) && region != 2

function region_edges(region, tooth)
    center = tooth * TOOTH_PERIOD
    if region == 1
        return center - TOOTH_PERIOD / 2, center - HALF_BACKLASH
    elseif region == 2
        return center - HALF_BACKLASH, center + HALF_BACKLASH
    end
    return center + HALF_BACKLASH, center + TOOTH_PERIOD / 2
end

function clutch_torque(p, y, m::Mode)
    if !engaged(p, m.zone) || m.region == 2
        return zero(BigFloat)
    end
    slip = y[2] - y[3]
    center = m.tooth * TOOTH_PERIOD
    if m.region == 3
        return p.k * (y[1] - center - HALF_BACKLASH) + p.c * slip
    end
    return p.k * (y[1] - center + HALF_BACKLASH) + p.c * slip
end

coordinate(p, t, y) = p.conserving ? p.direction * y[4] : p.z(t)

function zone_edges(p, zone)
    if !p.conserving
        return zone == 2 ? (BigFloat(-Inf), GAP + OVERLAP) : (GAP + OVERLAP, BigFloat(Inf))
    end
    edges = (BigFloat(-Inf), zero(BigFloat), GAP, GAP + OVERLAP, GAP + HEIGHT, BigFloat(Inf))
    return edges[zone], edges[zone + 1]
end

function axial_force(p, y, m::Mode, T)
    u = p.direction * y[4]
    rate = p.direction * y[5]
    force = LINKAGE_VISCOUS * rate
    if m.zone == 1
        force += STOP_STIFFNESS * u + STOP_DAMPING * rate
    elseif m.zone == 3 && (m.region != 2 || m.speed != 1)
        force += STOP_STIFFNESS * (u - GAP) + STOP_DAMPING * rate
    elseif m.zone == 5
        force += STOP_STIFFNESS * (u - GAP - HEIGHT) + STOP_DAMPING * rate
    end
    if tracks_sign(p, m.zone, m.region)
        magnitude = m.sign == 1 ? T : -T
        force += p.friction * magnitude / p.radius * tanh(4 * rate / FRICTION_SPEED)
    end
    return force
end

# t_branch는 계단 함수 F(t)의 구간을 고르는 시각이다 (걸음 가운데). 걸음은 계단 시각을 넘지 않으므로,
# 걸음 끝 단계 (t = 계단 시각)에서도 계단 앞 값을 쓴다.
function rhs(p, t, y, m::Mode, t_branch)
    T = clutch_torque(p, y, m)
    accel_h, accel_r = p.rotation(t, y, T)
    if !p.conserving
        return [y[2] - y[3], accel_h, accel_r]
    end
    force = axial_force(p, y, m, T)
    return [y[2] - y[3], accel_h, accel_r, y[5], (p.force(t_branch) - p.direction * force) / p.mass]
end

# 감시 7개 (모두 상승 교차): 구역 아래, 구역 위, 영역 아래, 영역 위, 속도 둘, 토크 부호.
function guards(p, t, y, m::Mode)
    g = fill(-one(BigFloat), 7)
    u = coordinate(p, t, y)
    lower, upper = zone_edges(p, m.zone)
    if m.zone == 2 && p.conserving
        lower = zero(BigFloat)
    end
    if isfinite(lower)
        g[1] = lower - u
    end
    if isfinite(upper)
        g[2] = u - upper
    end
    if tracks_region(p, m.zone)
        low, high = region_edges(m.region, m.tooth)
        g[3] = low - y[1]
        g[4] = y[1] - high
    end
    if tracks_speed(p, m.zone)
        slip = y[2] - y[3]
        if m.speed == 1
            g[5] = slip - p.speed_limit
            g[6] = -slip - p.speed_limit
        elseif m.speed == 2
            g[5] = p.speed_limit - slip
        else
            g[6] = p.speed_limit + slip
        end
    end
    if tracks_sign(p, m.zone, m.region)
        T = clutch_torque(p, y, m)
        g[7] = m.sign == 1 ? -T : T
    end
    return g
end

function classify_region!(m::Mode, phi)
    m.tooth = Int(round(phi / TOOTH_PERIOD))
    w = phi - m.tooth * TOOTH_PERIOD
    m.region = w > HALF_BACKLASH ? 3 : (w < -HALF_BACKLASH ? 1 : 2)
end

# 감시 guard를 넘은 뒤의 모드. 새로 따라가는 값은 점의 값으로 정하고, 따라가지 않는 값은 기본값으로 둔다.
function transition(p, t, y, m::Mode, guard)
    new = copy(m)
    if guard == 1
        new.zone = p.conserving ? m.zone - 1 : 2
    elseif guard == 2
        new.zone = p.conserving ? m.zone + 1 : 4
    elseif guard == 3
        if m.region == 1
            new.region = 3
            new.tooth -= 1
        else
            new.region -= 1
        end
    elseif guard == 4
        if m.region == 3
            new.region = 1
            new.tooth += 1
        else
            new.region += 1
        end
    elseif guard == 5
        new.speed = m.speed == 1 ? 2 : 1
    elseif guard == 6
        new.speed = m.speed == 1 ? 3 : 1
    else
        new.sign = m.sign == 1 ? 2 : 1
    end
    if !tracks_region(p, new.zone)
        new.region = 2
        new.tooth = 0
    elseif !tracks_region(p, m.zone)
        classify_region!(new, y[1])
    end
    if !tracks_speed(p, new.zone)
        new.speed = 1
    elseif !tracks_speed(p, m.zone)
        slip = y[2] - y[3]
        new.speed = slip > p.speed_limit ? 2 : (slip < -p.speed_limit ? 3 : 1)
    end
    if !tracks_sign(p, new.zone, new.region)
        new.sign = 1
    elseif !tracks_sign(p, m.zone, m.region)
        new.sign = clutch_torque(p, y, new) >= 0 ? 1 : 2
    end
    return new
end

# 양수 감시 함수가 없어질 때까지 모드를 바꾼다 (시작 점과 사건 뒤).
function settle(p, t, y, m::Mode, events)
    for round in 1:20
        g = guards(p, t, y, m)
        index = findfirst(>(0), g)
        if index === nothing
            return m
        end
        m = transition(p, t, y, m, index)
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
    # 걸음 시작 시각의 계산 (t0 + k h)과 앞 걸음 끝 시각 (t + 남은 간격)이 반올림으로 조금 달라
    # 경계에 놓인 감시 함수가 걸음 시작에서 이미 양수일 수 있다. 먼저 모드를 맞춘다.
    m = settle(p, t, y, m, events)
    remaining = h
    while true
        candidate = rk4_step(p, t, y, remaining, m)
        old_guards = guards(p, t, y, m)
        new_guards = guards(p, t + remaining, candidate, m)
        crossed = findfirst(k -> old_guards[k] <= 0 && new_guards[k] > 0, eachindex(new_guards))
        if crossed === nothing
            return candidate, m
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            values = guards(p, t + middle, rk4_step(p, t, y, middle, m), m)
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
        m = transition(p, t, y, m, first_guard)
        push!(events, (Float64(t), first_guard))
        m = settle(p, t, y, m, events)
        if remaining <= 0
            return y, m
        end
    end
end

outputs(p, y, m) = [y[2], y[3], clutch_torque(p, y, m), p.conserving ? y[4] : p.z(zero(BigFloat))]

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    events = Tuple{Float64, Int}[]
    m = settle(p, zero(BigFloat), y, Mode(2, 2, 0, 1, 1), events)
    records = [vcat(outputs(p, y, m)[1:3], p.conserving ? y[4] : p.z(zero(BigFloat)))]
    pending = 1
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
            # 계단 시각에서는 상태가 연속이고 다음 식만 바뀐다. 모드를 다시 맞춘다.
            m = settle(p, b, y, m, events)
            if b < t_next
                y, m = event_step(p, b, y, t_next - b, m, events)
            end
        end
        t_end = t0 + interval
        records_y = outputs(p, y, m)
        if !p.conserving
            records_y[4] = p.z(t_end)
        end
        push!(records, records_y)
    end
    return records, events
end

const STEPS = Dict("BK1" => 1600, "BK2" => 16000, "BK3" => 2000)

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
        kinds = Dict{Int, Int}()
        for (_, index) in events_fine
            kinds[index] = get(kinds, index, 0) + 1
        end
        println("   감시별 사건 수 (h/4): ", sort(collect(kinds)))
        same_times = length(events) == length(events_fine) ? maximum(abs(a[1] - b[1]) for (a, b) in zip(events, events_fine); init=0.0) : NaN
        @printf("   사건 시각 차이 (h와 h/4): %.2e\n", same_times)
        open(joinpath(folder, "backlash_dog_clutch_reference_$name.csv"), "w") do io
            println(io, "t_s,w_h,w_r,torque,x")
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? ["BK1", "BK2", "BK3"] : ARGS)
