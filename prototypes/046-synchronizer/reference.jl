# 046 기준해: 손 조립 회로망 (sy_nuri.jl, ds_nuri.jl)을 DOPRI5 rtol 1e-13 (atol 1e-16)으로 풀고 기록 301개 (0.01 s 간격)를 CSV로 쓴다.
# 같은 모델의 DOPRI5 rtol 1e-12와 NDF rtol 1e-12가 이 해와 맞는지 (reference_check.jl) 함께 확인한다.
# 열: t_s, ω_H (또는 ω_HA), ω_R, [ω_HB], X1, X2. 실행: julia --project=<저장소> reference.jl <출력 폴더>
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "sy_nuri.jl"))
include(joinpath(@__DIR__, "ds_nuri.jl"))
const SY_MODELS = Dict("SY1" => "clutch", "SY2" => "backlash", "SY3" => "dynamicmodal", "SY4" => "clutch", "SY5" => "clutch", "SY6" => "clutch")
const DS_MODELS = Dict("DS1" => "clutch", "DS2" => "backlash", "DS3" => "dynamicmodal")
reference_method() = DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16)
function sy_columns(name, method, n_steps)
    if startswith(name, "DS")
        result = simulate(ds_system(DS_MODELS[name]), method; t_end=3.0, n_steps)
        y = result.outputs["net"]
        return result, hcat(y[1, :], y[3, :], y[5, :], y[7, :], y[8, :])
    end
    result = simulate(sy_system(name, SY_MODELS[name]), method; t_end=3.0, n_steps)
    y = result.outputs["net"]
    return result, hcat(y[1, :], y[3, :], y[5, :], y[6, :])
end
if abspath(PROGRAM_FILE) == @__FILE__
    folder = ARGS[1]
    for name in ["SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3"]
        result, columns = sy_columns(name, reference_method(), 300)
        open(joinpath(folder, "synchronizer_reference_$name.csv"), "w") do io
            if startswith(name, "DS")
                println(io, "t_s,w_ha,w_r,w_hb,x1,x2")
            else
                println(io, "t_s,w_h,w_r,x1,x2")
            end
            for k in eachindex(result.t)
                println(io, join([@sprintf("%.17g", v) for v in vcat(result.t[k], columns[k, :])], ","))
            end
        end
        println(name, " 사건 ", length(result.events))
    end
end
