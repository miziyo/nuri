# 037 기준해: Detent 시험 모델 N1~N3의 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다
# (034 reference.jl과 같은 방법: 사건은 걸음 안 이분법, 간격 h, h/2, h/4의 두 단계 Richardson 외삽).
# Detent 토크·힘 (R → C): q = q_d(φ) + μ_visc v + r_f q_peak tanh(4 v/v_thr). 몸체에는 −q.
# q_d: 점마다 감은 표 하나 (notes.md). X = wrap(c_k + x_j)를 정렬, 보간 (linear, makima), 범위 밖 끝 값.
# 꺾임 (표 점, 회전은 ±π)은 표 구간 모드의 감시 함수로 찾는다: 구간 [P_s, P_{s+1}]를 벗어나면 이웃 구간으로 바꾼다.
# 사용 (저장소 최상위): julia prototypes/037-detents/reference.jl [기록 간격당 걸음 수 (기본 2000)] [모델 ...]
using Printf

setprecision(BigFloat, 128)

const BIG_PI = BigFloat(pi)
degrees(x) = BigFloat(x) * BIG_PI / 180
wrap_angle(a) = mod(a + BIG_PI, 2 * BIG_PI) - BIG_PI

const KNOT_X = BigFloat[-1, -5 // 6, -2 // 3, -1 // 2, -1 // 3, -1 // 6, 0, 1 // 6, 1 // 3, 1 // 2, 2 // 3, 5 // 6, 1]
const KNOT_Y = BigFloat[0, -1 // 4, -3 // 4, -1, -3 // 4, -1 // 4, 0, 1 // 4, 3 // 4, 1, 3 // 4, 1 // 4, 0]

function makima_slopes(x, y)
    n = length(x)
    delta = [(y[i + 1] - y[i]) / (x[i + 1] - x[i]) for i in 1:(n - 1)]
    d = vcat(3 * delta[1] - 2 * delta[2], 2 * delta[1] - delta[2], delta, 2 * delta[end] - delta[end - 1],
        3 * delta[end] - 2 * delta[end - 1])
    s = zeros(BigFloat, n)
    for i in 1:n
        dm2, dm1, d0, dp1 = d[i], d[i + 1], d[i + 2], d[i + 3]
        w1 = abs(dp1 - d0) + abs(dp1 + d0) / 2
        w2 = abs(dm1 - dm2) + abs(dm1 + dm2) / 2
        s[i] = w1 + w2 == 0 ? zero(BigFloat) : (w1 * dm1 + w2 * d0) / (w1 + w2)
    end
    return s
end

# 합친 표와 구간 경계를 만든다.
function detent_table(; xs, ys, centers, wrap, makima, viscous, ratio, threshold)
    X = BigFloat[]
    Y = BigFloat[]
    for c in centers
        append!(X, wrap ? wrap_angle.(c .+ xs) : c .+ xs)
        append!(Y, ys)
    end
    order = sortperm(X)
    X = X[order]
    Y = Y[order]
    inner = unique(wrap ? filter(x -> -BIG_PI < x < BIG_PI, X) : X)
    bounds = wrap ? vcat(-BIG_PI, inner, BIG_PI) : vcat(BigFloat(-Inf), inner, BigFloat(Inf))
    intervals = Int[]
    for s in 1:(length(bounds) - 1)
        lower = bounds[s]
        upper = bounds[s + 1]
        probe = isfinite(lower) ? (isfinite(upper) ? (lower + upper) / 2 : lower + 1) : upper - 1
        push!(intervals, searchsortedlast(X, probe))
    end
    slopes = makima ? makima_slopes(X, Y) : BigFloat[]
    return (X=X, Y=Y, slopes=slopes, wrap=wrap, bounds=bounds, intervals=intervals,
        viscous=viscous, kinetic=ratio * maximum(abs, ys), threshold=threshold)
end

function segment_position(d, phi, s)
    if !d.wrap
        return phi
    end
    middle = (d.bounds[s] + d.bounds[s + 1]) / 2
    return phi - round((phi - middle) / (2 * BIG_PI)) * 2 * BIG_PI
end

function segment_force(d, phi, s)
    x = segment_position(d, phi, s)
    i = d.intervals[s]
    if i <= 0
        return d.Y[1]
    elseif i >= length(d.X)
        return d.Y[end]
    end
    h = d.X[i + 1] - d.X[i]
    t = (x - d.X[i]) / h
    if isempty(d.slopes)
        return d.Y[i] + t * (d.Y[i + 1] - d.Y[i])
    end
    h00 = 2t^3 - 3t^2 + 1
    h10 = t^3 - 2t^2 + t
    h01 = -2t^3 + 3t^2
    h11 = t^3 - t^2
    return h00 * d.Y[i] + h10 * h * d.slopes[i] + h01 * d.Y[i + 1] + h11 * h * d.slopes[i + 1]
end

detent_total(d, phi, v, s) = segment_force(d, phi, s) + d.viscous * v + d.kinetic * tanh(4 * v / d.threshold)

function guards(d, phi, s)
    x = segment_position(d, phi, s)
    lower = d.bounds[s]
    upper = d.bounds[s + 1]
    return [isfinite(lower) ? lower - x : -one(x), isfinite(upper) ? x - upper : -one(x)]
end

const RPM = 2 * BIG_PI / 60

const N1_DETENT = detent_table(; xs=KNOT_X .* (degrees(20) / 2), ys=KNOT_Y .* big"0.05",
    centers=[zero(BigFloat), 2 * BIG_PI / 3, 4 * BIG_PI / 3], wrap=true, makima=false,
    viscous=big"0.0005", ratio=big"0.05", threshold=10 * RPM)
const N2_DETENT = detent_table(; xs=degrees.([-5, -4, -3, -1, 1, 3, 4, 5]), ys=BigFloat[0, 0, -1 // 4, -1 // 10, 1 // 10, 1 // 4, 0, 0],
    centers=degrees.([-40, 0, 30, 85]), wrap=true, makima=true, viscous=big"0.01", ratio=big"0.02", threshold=10 * RPM)
const N3_DETENT = detent_table(; xs=KNOT_X .* big"0.015", ys=KNOT_Y .* 10, centers=[zero(BigFloat)], wrap=false, makima=false,
    viscous=big"0.1", ratio=big"0.01", threshold=big"0.05")

# 상태 y = [위치, 속도]. 위치는 센서 변위 (N1, N2는 φ, N3은 x − x0), Detent 위치 = x0 + 위치.
const MODELS = Dict(
    # N1: 관성 0.001 (3 rad/s), Detent (노치 3개).
    "N1" => (stop_s=5, y0=BigFloat[0, 3], x0=zero(BigFloat), detent=N1_DETENT,
        accel=(t, y, s) -> -detent_total(N1_DETENT, y[1], y[2], s) / big"0.001"),
    # N2: 관성 0.002, 스프링 0.3, 토크 0.4 sin 2t, Detent (표 makima, 각 벡터).
    "N2" => (stop_s=5, y0=BigFloat[0, 0], x0=zero(BigFloat), detent=N2_DETENT,
        accel=(t, y, s) -> (big"0.4" * sin(2 * t) - big"0.3" * y[1] - detent_total(N2_DETENT, y[1], y[2], s)) / big"0.002"),
    # N3: 질량 0.2, 스프링 100 (센서 변위), 힘 12 sin 2t, Detent (x0 −20 mm).
    "N3" => (stop_s=5, y0=BigFloat[0, 0], x0=big"-0.02", detent=N3_DETENT,
        accel=(t, y, s) -> (12 * sin(2 * t) - 100 * y[1] - detent_total(N3_DETENT, big"-0.02" + y[1], y[2], s)) / big"0.2"),
)

mode_rhs(t, y, s, p) = [y[2], p.accel(t, y, s)]
model_guards(t, y, s, p) = guards(p.detent, p.x0 + y[1], s)

function rk4_step(t, y, h, s, p)
    k1 = mode_rhs(t, y, s, p)
    k2 = mode_rhs(t + h / 2, y .+ (h / 2) .* k1, s, p)
    k3 = mode_rhs(t + h / 2, y .+ (h / 2) .* k2, s, p)
    k4 = mode_rhs(t + h, y .+ h .* k3, s, p)
    return y .+ (h / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
end

function next_segment(d, s, guard)
    count = length(d.bounds) - 1
    if guard == 1
        return s == 1 ? count : s - 1
    end
    return s == count ? 1 : s + 1
end

# 한 걸음 [t, t + h]를 사건으로 나눠 푼다.
function event_step(t, y, h, s, p, events)
    remaining = h
    while true
        candidate = rk4_step(t, y, remaining, s, p)
        crossed = findfirst(g -> g > 0, model_guards(t + remaining, candidate, s, p))
        if crossed === nothing
            return candidate, s
        end
        low = zero(h)
        high = remaining
        first_guard = crossed
        for iteration in 1:120
            middle = (low + high) / 2
            index = findfirst(g -> g > 0, model_guards(t + middle, rk4_step(t, y, middle, s, p), s, p))
            if index === nothing
                low = middle
            else
                high = middle
                first_guard = index
            end
        end
        y = rk4_step(t, y, high, s, p)
        t += high
        remaining -= high
        s = next_segment(p.detent, s, first_guard)
        push!(events, Float64(t))
        if remaining <= 0
            return y, s
        end
    end
end

function initial_segment(p)
    d = p.detent
    x = d.wrap ? wrap_angle(p.x0 + p.y0[1]) : p.x0 + p.y0[1]
    s = clamp(searchsortedlast(d.bounds, x), 1, length(d.bounds) - 1)
    # 경계 위에서 시작하면 처음 속도 방향의 구간을 고른다.
    if x == d.bounds[s] && p.y0[2] < 0
        s = s == 1 ? length(d.bounds) - 1 : s - 1
    end
    return s
end

function solve_records(p, steps_per_record)
    interval = BigFloat(p.stop_s) / 100
    h = interval / steps_per_record
    y = copy(p.y0)
    events = Float64[]
    s = initial_segment(p)
    records = [[y[2], y[1]]]
    for record in 1:100
        t0 = (record - 1) * interval
        for step in 0:(steps_per_record - 1)
            y, s = event_step(t0 + step * h, y, h, s, p, events)
        end
        push!(records, [y[2], y[1]])
    end
    return records, events
end

function main(steps_per_record)
    folder = get(ENV, "REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
    for name in (length(ARGS) >= 2 ? ARGS[2:end] : ["N1", "N2", "N3"])
        p = MODELS[name]
        coarse, events = solve_records(p, steps_per_record)
        middle, events_middle = solve_records(p, 2 * steps_per_record)
        fine, events_fine = solve_records(p, 4 * steps_per_record)
        first_middle = [(16 .* middle[i] .- coarse[i]) ./ 15 for i in eachindex(fine)]
        first_fine = [(16 .* fine[i] .- middle[i]) ./ 15 for i in eachindex(fine)]
        extrapolated = [(32 .* first_fine[i] .- first_middle[i]) ./ 31 for i in eachindex(fine)]
        values = reduce(hcat, extrapolated)
        check = reduce(hcat, first_fine)
        change = maximum([maximum(abs.(values[k, :] .- check[k, :])) / maximum(abs, values[k, :]) for k in axes(values, 1)])
        @printf("%s: 사건 %d개 (h/2 %d, h/4 %d), 외삽 두 단계의 상대 차이 %.2e\n",
            name, length(events), length(events_middle), length(events_fine), Float64(change))
        header = name == "N3" ? "t_s,v,x" : "t_s,w,angle"
        open(joinpath(folder, "detent_reference_$name.csv"), "w") do io
            println(io, header)
            for i in 1:101
                println(io, join([@sprintf("%.17e", p.stop_s * (i - 1) / 100); [@sprintf("%.17e", Float64(v)) for v in values[:, i]]], ","))
            end
        end
    end
end

main(isempty(ARGS) ? 2000 : parse(Int, ARGS[1]))
