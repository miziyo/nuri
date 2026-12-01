# 033 기준해: 브레이크·디스크 클러치 시험 모델 D1~D4의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (032 reference.jl과 같은 방법: 사건은 걸음 안 이분법, 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# D1, D2 (Band Brake, Double-Shoe Brake, 소스 공개): 축 토크 −τ_b, τ_b = F⁺ L tanh(4 ω / ω_thr) + b ω, F⁺ = max(F, 0).
#   모드가 없다 (smooth). F = 0 교차 시각 (꺾임)은 걸음 경계로 나눈다.
# D3, D4 (Disc Friction Clutch): 032 클러치 핵심 (S = ω_F − ω_B가 0을 지나면 충격량으로 S = 0, 잠긴 토크로 판정).
#   s = (P − p_min) [P ≥ p_min] r nS A d_f, tK = μ_k s, tP = μ_s s, tM = −μ_s s. P = p_min 교차는 걸음 경계로 나눈다.
# 사용 (저장소 최상위): julia prototypes/033-brakes/reference.jl [기록 간격당 걸음 수 (기본 2000)] [모델 ...]
using Printf

setprecision(BigFloat, 128)

const BAND_LEVER = (exp(big"0.3" * 3 * BigFloat(pi) / 2) - 1) * big"0.15"

function double_shoe_lever()
    r_drum = big"0.15"
    r_act = big"0.1"
    r_pin = big"0.125"
    theta_pin = 15 * BigFloat(pi) / 180
    theta_0 = 5 * BigFloat(pi) / 180
    theta_shoe = 120 * BigFloat(pi) / 180
    mu = big"0.3"
    theta_max = min(theta_shoe, BigFloat(pi))
    M_N = r_drum * r_pin / sin(theta_max) * ((theta_shoe - theta_0) / 2 - (sin(2 * theta_shoe) - sin(2 * theta_0)) / 4)
    a_T = r_drum^2 * (cos(theta_0) - cos(theta_shoe)) / sin(theta_max)
    cylinder_arm = r_act + r_pin * cos(theta_pin)
    M_F = mu * r_drum / sin(theta_max) * ((cos(theta_0) - cos(theta_shoe)) * r_drum +
        (cos(2 * theta_shoe) - cos(2 * theta_0)) * r_pin / 4)
    return mu * a_T * cylinder_arm * (1 / (M_N - M_F) + 1 / (M_N + M_F))
end
const SHOE_LEVER = double_shoe_lever()

drum_torque(omega, force, lever) = (force > 0 ? force : zero(force)) * lever * tanh(400 * omega) + big"0.01" * omega

const D4_RADIUS = (big"0.15"^3 - big"0.1"^3) / (big"0.15"^2 - big"0.1"^2) / 3
# D1의 F = 3 + 4 sin(1.2 t) = 0인 시각, D3의 P = 10000 (1 − cos 1.5t) = 100 Pa인 시각.
const D1_BREAKS = BigFloat[(BigFloat(pi) + asin(big"0.75")) / big"1.2", (2 * BigFloat(pi) - asin(big"0.75")) / big"1.2"]
const D3_BREAKS = let c = acos(big"0.99") / big"1.5", period = 2 * BigFloat(pi) / big"1.5"
    BigFloat[c, period - c, period + c]
end

disc_scale(P, radius, surfaces, area, derating) = (P >= 100 ? P - 100 : zero(P)) * radius * surfaces * area * derating

# 모델마다: 상태, 미분식 f(t, y, τ, t_in), 미끄럼, 한계 (tK, tP, tM), 출력. smooth = true면 모드와 사건이 없다.
const MODELS = Dict(
    # D1: y = [θ, ω]. J 0.2 (8 rad/s), 토크 1 + 0.8 sin 2t, 밴드 브레이크 F = 3 + 4 sin 1.2t.
    "D1" => (stop_s=6, smooth=true, unidirectional=false, y0=BigFloat[0, 8], breaks=D1_BREAKS,
        rhs=(t, y, tau, tin) -> [y[2], (1 + big"0.8" * sin(2 * t) - drum_torque(y[2], 3 + 4 * sin(big"1.2" * t), BAND_LEVER)) / big"0.2"],
        slip=y -> one(y[1]),
        limits=(t, y, tin) -> (zero(t), zero(t), zero(t)),
        outputs=y -> [y[2], y[1]]),
    # D2: y = [φ = θ_a − θ_b, ω_a, ω_b]. J_a 0.5, J_b 0.3 (둘 다 6 rad/s), 스프링 3, 토크 0.5 sin 3t (a), 더블 슈 (b) F = 20 + 15 sin 0.8t.
    "D2" => (stop_s=6, smooth=true, unidirectional=false, y0=BigFloat[0, 6, 6], breaks=BigFloat[],
        rhs=(t, y, tau, tin) -> [y[2] - y[3], (big"0.5" * sin(3 * t) - 3 * y[1]) / big"0.5",
            (3 * y[1] - drum_torque(y[3], 20 + 15 * sin(big"0.8" * t), SHOE_LEVER)) / big"0.3"],
        slip=y -> one(y[1]),
        limits=(t, y, tin) -> (zero(t), zero(t), zero(t)),
        outputs=y -> [y[2], y[3]]),
    # D3: y = [θ_F, ω_B, ω_F]. J_B 0.3 (10 rad/s, 토크 0.6 sin 2t), J_F 1 + 감쇠 0.5 + 스프링 2, P = 10000 (1 − cos 1.5t).
    "D3" => (stop_s=6, smooth=false, unidirectional=false, y0=BigFloat[0, 10, 0], breaks=D3_BREAKS,
        rhs=(t, y, tau, tin) -> [y[3], (big"0.6" * sin(2 * t) + tau) / big"0.3", -tau - big"0.5" * y[3] - 2 * y[1]],
        slip=y -> y[3] - y[2],
        limits=(t, y, tin) -> begin
            scale = disc_scale(10000 - 10000 * cos(big"1.5" * t), big"0.13", 4, big"0.001", 1)
            (big"0.3" * scale, big"0.35" * scale, -big"0.35" * scale)
        end,
        outputs=y -> [y[2], y[3]]),
    # D4: y = [θ_F, ω_B, ω_F]. J_B 0.2 (토크 1 + 1.5 sin πt), J_F 0.5 + 스프링 5, 점성 0.01 (B − F), P = 25000.
    "D4" => (stop_s=5, smooth=false, unidirectional=false, y0=BigFloat[0, 0, 0], breaks=BigFloat[],
        rhs=(t, y, tau, tin) -> [y[3], (1 + big"1.5" * sinpi(t) + tau - big"0.01" * (y[2] - y[3])) / big"0.2",
            (-tau + big"0.01" * (y[2] - y[3]) - 5 * y[1]) / big"0.5"],
        slip=y -> y[3] - y[2],
        limits=(t, y, tin) -> begin
            scale = disc_scale(big"25000", D4_RADIUS, 2, big"0.002", big"0.9")
            (big"0.3" * scale, big"0.4" * scale, -big"0.4" * scale)
        end,
        outputs=y -> [y[2], y[3]]),
)

# S′이 τ에 일차이므로 S′(τ_L) = 0을 푼다.
function lock_torque(t, y, tin, p)
    free = p.slip(p.rhs(t, y, zero(t), tin))
    unit = p.slip(p.rhs(t, y, one(t), tin))
    return -free / (unit - free)
end

function clutch_torque(t, y, mode, tin, p)
    if mode == 0
        return lock_torque(t, y, tin, p)
    end
    kinetic, _, _ = p.limits(t, y, tin)
    return mode * kinetic
end

function mode_rhs(t, y, mode, tin, p)
    if p.smooth
        return p.rhs(t, y, zero(t), tin)
    end
    return p.rhs(t, y, clutch_torque(t, y, mode, tin, p), tin)
end

function guards(t, y, mode, tin, p)
    if p.smooth
        return (-one(t), -one(t))
    elseif mode == 1
        return (-p.slip(y), -one(t))
    elseif mode == -1
        return (p.slip(y), -one(t))
    end
    tau = lock_torque(t, y, tin, p)
    _, upper, lower = p.limits(t, y, tin)
    return (tau - upper, p.unidirectional ? -one(t) : lower - tau)
end

# 잠김 판정: 잠긴 모드의 토크가 한계 안이면 0, 아니면 미끄럼 방향. margins에 한계까지의 거리를 쌓는다.
function lock_decision(t, y, old_mode, tin, p, margins)
    tau = lock_torque(t, y, tin, p)
    kinetic, upper, lower = p.limits(t, y, tin)
    push!(margins, Float64(p.unidirectional ? upper - tau : min(upper - tau, tau - lower)))
    if tau > upper
        return 1
    elseif p.unidirectional
        return 0
    elseif tau < lower
        return -1
    elseif kinetic <= 0
        return -old_mode
    end
    return 0
end

# 충격량 방향 f(τ=1) − f(τ=0)으로 S를 0에 맞춘다 (속도 상태만 바뀐다).
function reset_slip(t, y, tin, p)
    direction = p.rhs(t, y, one(t), tin) .- p.rhs(t, y, zero(t), tin)
    impulse = -p.slip(y) / p.slip(direction)
    return y .+ impulse .* direction
end

function initial_mode(y, p, margins)
    if p.smooth
        return 2
    end
    S = p.slip(y)
    if S > 0
        return 1
    elseif S < 0
        return -1
    end
    return lock_decision(zero(S), y, 1, zero(S), p, margins)
end

function rk4_step(t, y, h, mode, tin, p)
    k1 = mode_rhs(t, y, mode, tin, p)
    k2 = mode_rhs(t + h / 2, y .+ (h / 2) .* k1, mode, tin, p)
    k3 = mode_rhs(t + h / 2, y .+ (h / 2) .* k2, mode, tin, p)
    k4 = mode_rhs(t + h, y .+ h .* k3, mode, tin, p)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

# 한 걸음 [t, t + h]를 사건으로 나눠 푼다. 불연속 입력은 걸음 가운데 시각 tin으로 계산한다.
function event_step(t, y, h, mode, p, events, margins)
    tin = t + h / 2
    remaining = h
    while true
        candidate = rk4_step(t, y, remaining, mode, tin, p)
        crossed = findfirst(g -> g > 0, collect(guards(t + remaining, candidate, mode, tin, p)))
        if crossed === nothing
            return candidate, mode
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            index = findfirst(g -> g > 0, collect(guards(t + middle, rk4_step(t, y, middle, mode, tin, p), mode, tin, p)))
            if index === nothing
                low = middle
            else
                high = middle
                first_guard = index
            end
        end
        y = rk4_step(t, y, high, mode, tin, p)
        t += high
        remaining -= high
        if mode == 0
            mode = first_guard == 1 ? 1 : -1
        else
            y = reset_slip(t, y, tin, p)
            mode = lock_decision(t, y, mode, tin, p, margins)
        end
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
    events = Float64[]
    margins = Float64[]
    mode = initial_mode(y, p, margins)
    records = [p.outputs(y)]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            t = t0 + step * h
            t_next = t + h
            # 꺾임이나 계단 시각이 걸음 안에 있으면 그 시각에서 걸음을 나눈다.
            split = findfirst(b -> t < b < t_next, p.breaks)
            if split === nothing
                y, mode = event_step(t, y, h, mode, p, events, margins)
            else
                b = p.breaks[split]
                y, mode = event_step(t, y, b - t, mode, p, events, margins)
                y, mode = event_step(b, y, t_next - b, mode, p, events, margins)
            end
        end
        push!(records, p.outputs(y))
    end
    return records, events, margins
end

function main(steps_per_record)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["D1", "D2", "D3", "D4"])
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
        header = Dict("D1" => "t_s,w,angle", "D2" => "t_s,w_a,w_b", "D3" => "t_s,w_b,w_f", "D4" => "t_s,w_b,w_f")[name]
        open(joinpath(folder, "brake_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
