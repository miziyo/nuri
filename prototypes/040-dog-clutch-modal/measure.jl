# 040 시제품 측정: 벤치마크 B1~B4의 한계를 정할 숫자. 사용 (저장소 최상위):
#   MD_DATA=<기준·Simscape·시험 CSV 폴더> julia --project=. prototypes/040-dog-clutch-modal/measure.jl [B4만이면 probes]
include(joinpath(@__DIR__, "dm_models.jl"))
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

data = ENV["MD_DATA"]
if isempty(ARGS)
    println("== B1, B2, B3 ==")
    for name in ("MD1", "MD2", "MD3")
        reference = read_table(joinpath(data, "modal_dog_clutch_reference_$name.csv"))[2:5, :]
        simscape = read_table(joinpath(data, "simscape_modal_dog_clutch_$name.csv"))[2:5, :]
        @printf("%s Simscape 대 기준해 %.2e\n", name, md_error(simscape, reference))
        for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
            line = @sprintf("  %-6s", label)
            for rtol in (1e-6, 1e-8, 1e-10)
                result = simulate(build_md_system(name), md_method(name, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)); t_end=MD_END[name], n_steps=100)
                values = md_values(result)
                line *= @sprintf("  rtol %.0e: 기준 %.2e Simscape %.2e 사건 %d", rtol, md_error(values, reference), md_error(values, simscape), length(result.events))
            end
            println(line)
        end
    end
end

# B4: 검은 상자 시험 (dm_prototype.jl의 MODAL_CASES와 같은 모델). 사건 시각과 1e-9 s 안의 기록은 뺀다.
println("== B4 ==")
for name in ("N3", "N6", "Q1", "Q4", "Q6", "S2", "S4", "S6")
    table = read_table(joinpath(data, "modal_probe_$name.csv"))
    probe, extra, t_end = MODAL_CASES[name]
    line = name
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF))
        result = simulate(modal_probe(DogModalP(; extra...); probe...), method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end, n_steps=1000)
        y = result.outputs["net"]
        times = [e.time_s for e in result.events]
        keep = [all(abs(t - e) > 1e-9 for e in times) for t in table[1, :]]
        torque = maximum(abs.(table[2, keep] .- y[1, keep]))
        position = maximum(abs.(table[3, keep] .- y[2, keep]))
        speed = max(maximum(abs.(table[4, keep] .- y[3, keep])), maximum(abs.(table[5, keep] .- y[5, keep])))
        line *= @sprintf("  %s 토크 %.2e X %.2e ω %.2e (뺀 점 %d, 사건 %d)", label, torque, position, speed, count(!, keep), length(result.events))
    end
    println(line)
end
