# 기준해 CSV와 Simscape CSV의 상대 차이 (열마다 최대 |차이| / max(1, 열 최대 크기), 그중 최대).
# 실행: julia cmp.jl <폴더 a> <폴더 b> <모델 이름...>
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
csv_name(dir, name) = joinpath(dir, (contains(dir, "simscape") ? "simscape_planetary_" : "planetary_reference_") * name * ".csv")

function compare_all(dir_a, dir_b, names)
    for name in names
        println(name, " ", rel(load(csv_name(dir_a, name)), load(csv_name(dir_b, name))))
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    compare_all(ARGS[1], ARGS[2], ARGS[3:end])
end
