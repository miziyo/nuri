# 각 묶음의 MATLAB 측정을 한 번 실행한다 (켬/끔 Nuri CSV와 비교용).
source = read(joinpath(pwd(), "benchmarks", "compare", "alternating_timing.jl"), String)
source = replace(source, r"\nmain\(ARGS\)\s*$" => "\n")
source = replace(source, r"const ROOT = .*" => "const ROOT = pwd()")
include_string(Main, source)
out = ARGS[1]
for name in sort(collect(keys(MEASUREMENTS)))
    entry = MEASUREMENTS[name]
    any(p -> p[1] == "dopri5", entry.pairs) || continue
    csv = joinpath(out, "$(name).csv")
    isfile(csv) && continue
    try
        run_matlab(entry, csv)
    catch
        println(name, " failed")
    end
    println("done ", name); flush(stdout)
end
