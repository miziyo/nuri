# 켬/끔 Nuri CSV를 MATLAB 한 번 측정과 비교해 dopri5/ode45 쌍의 점별 비 최대값을 보인다.
using Printf
source = read(joinpath(pwd(), "benchmarks", "compare", "alternating_timing.jl"), String)
source = replace(source, r"\nmain\(ARGS\)\s*$" => "\n")
source = replace(source, r"const ROOT = .*" => "const ROOT = pwd()")
include_string(Main, source)
onoff = ARGS[1]
mat = ARGS[2]
@printf("%-22s %-10s %6s %8s %8s %8s %8s\n", "group", "problem", "points", "off_med", "off_max", "on_med", "on_max")
for name in sort(collect(keys(MEASUREMENTS)))
    entry = MEASUREMENTS[name]
    any(p -> p[1] == "dopri5", entry.pairs) || continue
    mcsv = joinpath(mat, "$(name).csv")
    isfile(mcsv) || continue
    matlab_rows = read_rows(mcsv)
    pairs = [p for p in entry.pairs if p[1] == "dopri5"]
    off = cycle_ratios(read_rows(joinpath(onoff, "$(name)_0.csv")), matlab_rows, "time_s", pairs)
    on = cycle_ratios(read_rows(joinpath(onoff, "$(name)_1.csv")), matlab_rows, "time_s", pairs)
    for problem in sort(unique([k[1] for k in union(keys(off), keys(on))]))
        offv = [v for (k, v) in off if k[1] == problem]
        onv = [v for (k, v) in on if k[1] == problem]
        ro = (problem, "dopri5", pairs[1][2]) in entry.report_only ? " (보고만)" : ""
        flag = (!isempty(onv) && maximum(onv) > 1.0) ? " <<" : ""
        @printf("%-22s %-10s %3d/%-3d %8.3f %8.3f %8.3f %8.3f%s%s\n", name, problem, length(offv), length(onv),
            isempty(offv) ? NaN : median_value(offv), isempty(offv) ? NaN : maximum(offv),
            isempty(onv) ? NaN : median_value(onv), isempty(onv) ? NaN : maximum(onv), flag, ro)
    end
end
