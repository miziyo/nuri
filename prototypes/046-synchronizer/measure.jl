# 045 측정: SY1~SY6, DS1~DS3 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). Simscape 대비 출력별 max|차| / max|Simscape|의
# 최댓값, 사건 수, 실행 시간 (두 번째 실행). 실행: julia --project=<시험 고침 저장소> measure.jl <simscape csv 폴더> [이름들]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "sy_nuri.jl"))
include(joinpath(@__DIR__, "ds_nuri.jl"))
folder = ARGS[1]
names = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3"]
sy_models = Dict("SY1" => "clutch", "SY2" => "backlash", "SY3" => "dynamicmodal", "SY4" => "clutch", "SY5" => "clutch", "SY6" => "clutch")
ds_models = Dict("DS1" => "clutch", "DS2" => "backlash", "DS3" => "dynamicmodal")
for name in names
    double = startswith(name, "DS")
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        for rtol in (1e-6, 1e-8, 1e-10)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            build() = double ? ds_system(ds_models[name]) : sy_system(name, sy_models[name])
            try
                result = simulate(build(), method; t_end=3.0, n_steps=3000)
                elapsed = @elapsed simulate(build(), method; t_end=3.0, n_steps=3000)
                y = result.outputs["net"]
                if double
                    nuri = hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[9, :])
                    simscape = sy_read_csv(joinpath(folder, "ds_$name.csv"))[:, 2:6]
                else
                    nuri = hcat(y[1, :], y[3, :], y[5, :], y[6, :])
                    simscape = sy_read_csv(joinpath(folder, "sy_$name.csv"))[:, 2:5]
                end
                worst = 0.0
                for i in axes(nuri, 2)
                    worst = max(worst, maximum(abs.(nuri[:, i] .- simscape[:, i])) / maximum(abs.(simscape[:, i])))
                end
                @printf("%s %s rtol=%.0e simscape=%.3e events=%d time=%.3f\n", name, label, rtol, worst, length(result.events), elapsed)
            catch error
                @printf("%s %s rtol=%.0e 실패: %s\n", name, label, rtol, first(sprint(showerror, error), 150))
            end
        end
    end
end
