# 시험 비교: 지금 규칙 (scd 정렬 보간) 대 포락선 규칙 (scd 이상에 도달한 가장 빠른 시간, 포락선 위 log 보간).
using Printf
source = read(raw"C:\Users\USER\Desktop\julia\benchmarks\compare\alternating_timing.jl", String)
source = replace(source, r"\nmain\(ARGS\)\s*$" => "\n")
include_string(Main, source, "at.jl")
# 포락선: 시간 순으로 정렬하고 scd가 지금까지의 최대보다 큰 점만 남긴다 (더 빠르고 더 정확한 점이 있으면 뺀다).
function envelope(points_by_scd)
    by_time = sort(points_by_scd; by=last)
    kept = Tuple{Float64, Float64}[]
    best = -Inf
    for (scd, time) in by_time
        if scd > best
            push!(kept, (scd, time))
            best = scd
        end
    end
    return kept
end
nuri = read_rows(ARGS[1]); matlab = read_rows(ARGS[2])
for (ns, ms) in (("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s"))
    for problem in sort(unique([r["problem"] for r in matlab]))
        points = problem_points(nuri, problem, ns, "time_s")
        env = envelope(points)
        old = Float64[]; new = Float64[]
        for row in matlab
            if row["problem"] != problem || row["solver"] != ms
                continue
            end
            scd = parse(Float64, row["scd"]); t = parse(Float64, row["time_s"])
            if !isfinite(scd)
                continue
            end
            a = value_at_accuracy(points, scd); b = value_at_accuracy(env, scd)
            if isfinite(a); push!(old, a / t); end
            if isfinite(b); push!(new, b / t); end
        end
        @printf("%s %s/%s old n=%d max %.3f | envelope n=%d max %.3f\n", problem, ns, ms, length(old), isempty(old) ? NaN : maximum(old), length(new), isempty(new) ? NaN : maximum(new))
    end
end
