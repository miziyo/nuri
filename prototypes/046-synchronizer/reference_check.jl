# 046 기준해 후보 확인: DOPRI5 rtol 1e-12와 1e-13, NDF rtol 1e-12의 서로 차이와 Simscape 차이 (출력별 max|차| / max|값|의 최대).
# 실행: julia --project=<저장소> reference_check.jl <simscape csv 폴더> [이름들]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "sy_nuri.jl"))
include(joinpath(@__DIR__, "ds_nuri.jl"))
folder = ARGS[1]
names = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3"]
sy_models = Dict("SY1" => "clutch", "SY2" => "backlash", "SY3" => "dynamicmodal", "SY4" => "clutch", "SY5" => "clutch", "SY6" => "clutch")
ds_models = Dict("DS1" => "clutch", "DS2" => "backlash", "DS3" => "dynamicmodal")
function outputs_of(name, method)
    if startswith(name, "DS")
        y = simulate(ds_system(ds_models[name]), method; t_end=3.0, n_steps=3000).outputs["net"]
        return hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[8, :])
    end
    y = simulate(sy_system(name, sy_models[name]), method; t_end=3.0, n_steps=3000).outputs["net"]
    return hcat(y[1, :], y[3, :], y[5, :], y[6, :])
end
function worst(a, b)
    return maximum(maximum(abs.(a[:, i] .- b[:, i])) / maximum(abs.(b[:, i])) for i in axes(b, 2))
end
for name in names
    d12 = outputs_of(name, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    d13 = outputs_of(name, DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16))
    n12 = outputs_of(name, NDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15))
    file = startswith(name, "DS") ? "ds_$name.csv" : "sy_$name.csv"
    simscape = sy_read_csv(joinpath(folder, file))[:, 2:(size(d13, 2) + 1)]
    @printf("%s: DOPRI5 12 vs 13 %.2e, NDF 12 vs DOPRI5 13 %.2e, Simscape vs DOPRI5 13 %.2e\n", name, worst(d12, d13), worst(n12, d13), worst(simscape, d13))
end
