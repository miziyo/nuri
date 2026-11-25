# 같은 정확도로 맞춘 점의 수와 시간 비를 쌍(풀이기)마다 센다. judge()와 같은 보간을 쓴다.
# 사용: julia overlap.jl <nuri.csv> <matlab.csv>

using Printf

function read_rows(path)
    lines = readlines(path)
    header = split(lines[1], ",")
    return [Dict(zip(header, split(line, ","))) for line in lines[2:end]]
end

function points(rows, problem, solver, column)
    selected = [(parse(Float64, r["scd"]), parse(Float64, r[column])) for r in rows
        if r["problem"] == problem && r["solver"] == solver && isfinite(parse(Float64, r["scd"]))]
    return sort!(selected; by=first)
end

function value_at(points, scd)
    if isempty(points) || scd < first(points)[1] || scd > last(points)[1]
        return NaN
    end
    right = searchsortedfirst(first.(points), scd)
    if points[right][1] == scd
        return points[right][2]
    end
    left = right - 1
    fraction = (scd - points[left][1]) / (points[right][1] - points[left][1])
    return exp(log(points[left][2]) + fraction * (log(points[right][2]) - log(points[left][2])))
end

nuri = read_rows(ARGS[1])
other = read_rows(ARGS[2])
pairs = [("dopri5", "ode45"), ("bdf", "ode15s"), ("ndf", "ode15s"),
    ("dopri5", "simulink_ode45"), ("bdf", "simulink_ode15s"), ("ndf", "simulink_ode15s")]
@printf("%-12s %-7s %-16s %8s %8s %8s %10s\n", "problem", "nuri", "other", "matched", "median", "max", "nuri scd")
for problem in ("bounce_drag", "contact")
    for (nuri_solver, other_solver) in pairs
        nuri_points = points(nuri, problem, nuri_solver, "time_s")
        other_rows = [r for r in other if r["problem"] == problem && r["solver"] == other_solver]
        ratios = Float64[]
        for r in other_rows
            scd = parse(Float64, r["scd"])
            if !isfinite(scd)
                continue
            end
            value = value_at(nuri_points, scd)
            if !isnan(value)
                push!(ratios, value / parse(Float64, r["time_s"]))
            end
        end
        sorted = sort(ratios)
        median_ratio = isempty(sorted) ? NaN : sorted[(length(sorted) + 1) ÷ 2]
        @printf("%-12s %-7s %-16s %8d %8.3f %8.3f   %.2f..%.2f\n", problem, nuri_solver, other_solver, length(ratios),
            median_ratio, isempty(sorted) ? NaN : maximum(sorted), first(nuri_points)[1], last(nuri_points)[1])
    end
end
