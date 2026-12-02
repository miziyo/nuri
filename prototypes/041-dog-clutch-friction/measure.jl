# 041 시제품 측정: 벤치마크 B1~B4의 한계를 정할 숫자. 사용 (저장소 최상위):
#   FC_DATA=<기준·Simscape·시험 CSV 폴더> julia --project=. prototypes/041-dog-clutch-friction/measure.jl [B4만이면 probes]
include(joinpath(@__DIR__, "fc_models.jl"))
using NuriODE: NDF
read_table(path) = reduce(hcat, [parse.(Float64, split(line, ",")) for line in readlines(path)[2:end]])

function md_values(result)
    y = result.outputs["net"]
    return vcat(y[1:1, :], y[3:3, :], y[5:5, :], y[6:6, :])
end
function md_error(values, reference)
    worst = 0.0
    for k in 1:4
        scale = maximum(abs, reference[k, :])
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs.(values[k, :] .- reference[k, :])) / scale)
    end
    return worst
end

data = ENV["FC_DATA"]
if isempty(ARGS)
    println("== B1, B2, B3 ==")
    for name in ("FC1", "FC2", "FC3")
        reference = read_table(joinpath(data, "friction_dog_clutch_reference_$name.csv"))[2:5, :]
        simscape = read_table(joinpath(data, "simscape_friction_dog_clutch_$name.csv"))[2:5, :]
        @printf("%s Simscape 대 기준해 %.2e\n", name, md_error(simscape, reference))
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            line = @sprintf("  %-6s", label)
            for rtol in (1e-6, 1e-8, 1e-10)
                result = simulate(build_fc_system(name), method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol); t_end=FC_END[name], n_steps=100)
                values = md_values(result)
                line *= @sprintf("  rtol %.0e: 기준 %.2e Simscape %.2e 사건 %d", rtol, md_error(values, reference), md_error(values, simscape), length(result.events))
            end
            println(line)
        end
    end
end

