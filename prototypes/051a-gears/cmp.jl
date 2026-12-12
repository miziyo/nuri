# 기준해 CSV와 다른 CSV의 상대 차이 (열마다 최대 |차이| / max(1, 열 최대 크기), 그중 최대). 051 cmp.jl과 같은 정의.
using DelimitedFiles
function rel(a, b)
    worst = 0.0
    for j in 2:size(a, 2)
        scale = max(1.0, maximum(abs, a[:, j]))
        worst = max(worst, maximum(abs, a[:, j] .- b[:, j]) / scale)
    end
    return worst
end
load(path) = readdlm(path, ',', Float64; skipstart=1)
if abspath(PROGRAM_FILE) == @__FILE__
    for name in ARGS
        a = load(joinpath(@__DIR__, "ref", "gears_load_reference_$name.csv"))
        b = load(joinpath(@__DIR__, "simscape", "simscape_gears_load_$name.csv"))
        println(name, " ref vs simscape ", rel(a, b))
    end
end
