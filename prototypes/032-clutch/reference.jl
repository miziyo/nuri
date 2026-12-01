# 032 기준해: 클러치 시험 모델 C1~C5의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 풀고, 모드 전환 순간은
# 걸음 안에서 이분법으로 찾는다 (031 reference.jl과 같은 방법). 간격 h, h/2, h/4의 두 단계 Richardson 외삽을 쓴다.
# 클러치 (Simscape Fundamental Friction Clutch를 검은 상자 시험으로 확인한 모드):
#   τ = 클러치가 B에 주는 토크 (F에는 −τ), 미끄럼 S = ω_F − ω_B.
#   미끄럼 모드 ±1: τ = ±tK. S가 0을 지나면 S = 0이 되도록 충격량을 B, F에 나누고 (Δy = P (f(τ=1) − f(τ=0))),
#   S′ = 0을 만드는 잠김 토크 τ_L이 [tM, tP] 안이고 tK > 0이면 잠긴다. τ_L > tP이면 정방향, τ_L < tM이면 역방향,
#   tK = 0이면 반대 방향으로 미끄러진다. 한 방향 클러치는 τ_L ≤ tP이면 잠긴다 (아래 한계 없음, tK 조건 없음).
#   잠김 모드 0: τ = τ_L. τ_L이 tP를 넘으면 정방향, tM 아래로 내려가면 역방향으로 풀린다.
# 입력의 불연속 (C2의 E 계단)과 꺾임 (C5의 N = 1 문턱)은 걸음 경계로 나눠 넣고, 불연속 입력은 걸음 가운데 시각으로 계산한다.
# 사용 (저장소 최상위): julia prototypes/032-clutch/reference.jl [기록 간격당 걸음 수 (기본 2000)]
using Printf

setprecision(BigFloat, 128)

const C5_RADIUS = (big"0.15"^3 - big"0.1"^3) / (big"0.15"^2 - big"0.1"^2) / 3
const C5_KINK = 2 / BigFloat(pi) * acos(big"0.98")

loaded_scale(N) = N >= 1 ? N - 1 : zero(N)

# 모델마다: 상태, 미분식 f(t, y, τ, t_in) (t_in은 불연속 입력을 계산하는 시각), 미끄럼, 한계 (tK, tP, tM), 출력.
const MODELS = Dict(
    # C1: y = [θ_F, ω_B, ω_F]. J_B 0.5, J_F 1, 스프링 4, 감쇠 1, 토크 0.5 + 2.5 sin(πt), tK 1, tS 1.5.
    "C1" => (stop_s=8, unidirectional=false, y0=BigFloat[0, 0, 0], breaks=BigFloat[],
        rhs=(t, y, tau, tin) -> [y[3], (big"0.5" + big"2.5" * sinpi(t) + tau) / big"0.5", -tau - 4 * y[1] - y[3]],
        slip=y -> y[3] - y[2],
        limits=(t, y, tin) -> (one(t), big"1.5", -big"1.5"),
        outputs=y -> [y[2], y[3]]),
    # C2: y = [ω_B, ω_F, e]. J_B 0.3, J_F 1, 감쇠 0.4, 토크 0.5 sin 3t, e′ = (E − e)/0.1, E = 1 (0.5 ≤ t < 3), tK 2e, tS 3e.
    "C2" => (stop_s=5, unidirectional=false, y0=BigFloat[10, 0, 0], breaks=BigFloat[big"0.5", 3],
        rhs=(t, y, tau, tin) -> [(big"0.5" * sin(3 * t) + tau) / big"0.3", -tau - big"0.4" * y[2],
            ((big"0.5" <= tin < 3 ? one(t) : zero(t)) - y[3]) / big"0.1"],
        slip=y -> y[2] - y[1],
        limits=(t, y, tin) -> (2 * y[3], 3 * y[3], -3 * y[3]),
        outputs=y -> [y[1], y[2]]),
    # C3: y = [ω_H, ω_R]. J_H 0.2, J_R 1, 감쇠 0.5, 토크 0.5 + 1.5 sin 2πt, 한 방향 (tK = tP = tM = 0).
    "C3" => (stop_s=4, unidirectional=true, y0=BigFloat[0, 0], breaks=BigFloat[],
        rhs=(t, y, tau, tin) -> [(big"0.5" + big"1.5" * sinpi(2 * t) + tau) / big"0.2", -tau - big"0.5" * y[2]],
        slip=y -> y[2] - y[1],
        limits=(t, y, tin) -> (zero(t), zero(t), zero(t)),
        outputs=y -> [y[1], y[2]]),
    # C4: y = [x_a, v_a, v_b]. m_a 1 + 스프링 20, m_b 2 (힘 6 sin 1.5t), 점성 0.1 (a − b), N = 10 + 5 sin 3t, μs 0.3, μk 0.2.
    "C4" => (stop_s=8, unidirectional=false, y0=BigFloat[0, 0, 0], breaks=BigFloat[],
        rhs=(t, y, tau, tin) -> [y[2], -20 * y[1] + tau - big"0.1" * (y[2] - y[3]),
            (6 * sin(big"1.5" * t) - tau + big"0.1" * (y[2] - y[3])) / 2],
        slip=y -> y[3] - y[2],
        limits=(t, y, tin) -> begin
            scale = loaded_scale(10 + 5 * sin(3 * t))
            (big"0.2" * scale, big"0.3" * scale, -big"0.3" * scale)
        end,
        outputs=y -> [y[2], y[3]]),
    # C5: y = [θ_C, ω_A, ω_C]. J_A 0.5 (3 rad/s, 토크 1.2 sin 2t), J_C 1 + 스프링 10, 감쇠 0.5, N = 50 − 50 cos(πt/2).
    "C5" => (stop_s=8, unidirectional=false, y0=BigFloat[0, 3, 0],
        breaks=BigFloat[C5_KINK, 4 - C5_KINK, 4 + C5_KINK, 8 - C5_KINK],
        rhs=(t, y, tau, tin) -> [y[3], (big"1.2" * sin(2 * t) + tau) / big"0.5", -tau - 10 * y[1] - big"0.5" * y[3]],
        slip=y -> y[3] - y[2],
        limits=(t, y, tin) -> begin
            scale = loaded_scale(50 - 50 * cospi(t / 2)) * C5_RADIUS
            (big"0.3" * scale, big"0.35" * scale, -big"0.35" * scale)
        end,
        outputs=y -> [y[2], y[3]]),
    # C6: y = [θ_A, ω_A]. C5의 브레이크를 기준에 직접 잇는다 (S = −ω_A). Simscape는 잠기는 순간 멈춰서 기준해만 쓴다.
    "C6" => (stop_s=8, unidirectional=false, y0=BigFloat[0, 3],
        breaks=BigFloat[C5_KINK, 4 - C5_KINK, 4 + C5_KINK, 8 - C5_KINK],
        rhs=(t, y, tau, tin) -> [y[2], (big"1.2" * sin(2 * t) + tau) / big"0.5"],
        slip=y -> -y[2],
        limits=(t, y, tin) -> begin
            scale = loaded_scale(50 - 50 * cospi(t / 2)) * C5_RADIUS
            (big"0.3" * scale, big"0.35" * scale, -big"0.35" * scale)
        end,
        outputs=y -> [y[2], y[1]]),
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

mode_rhs(t, y, mode, tin, p) = p.rhs(t, y, clutch_torque(t, y, mode, tin, p), tin)

function guards(t, y, mode, tin, p)
    if mode == 1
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
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["C1", "C2", "C3", "C4", "C5", "C6"])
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
        header = Dict("C1" => "t_s,w_b,w_f", "C2" => "t_s,w_b,w_f", "C3" => "t_s,w_h,w_r", "C4" => "t_s,v_a,v_b",
            "C5" => "t_s,w_a,w_c", "C6" => "t_s,w,angle")[name]
        open(joinpath(folder, "clutch_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
